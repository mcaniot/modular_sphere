"""Graph world model of the swarm (optional extra ``torch``), trained on ``data.swarm`` episodes.

``SwarmWorldModel``: interaction network over the spheres (Battaglia et al., 2016; GNS,
Sanchez-Gonzalez et al., 2020). Nodes carry pos, vel, ang_vel, the clipped distances to the
walls and the step (GNS boundary features; without them the model lets spheres drive through
the step) and the sphere action; directed edges carry the relative position and velocity,
the distance, the link flag and both endpoint actions. A message
MLP summed per receiver feeds a node MLP that predicts the normalized change of the sphere
state; an edge MLP predicts the next link logits. Trained on unrolled multi-step windows (as
GNS training noise, it limits compounding error). The reward is not learned: it is computed
from the predicted state with the task definition (deviation from Dreamer's reward head).
"""

from __future__ import annotations

import numpy as np
import torch
from numpy.typing import NDArray
from torch import nn

from modular_sphere.data.swarm import SwarmDataset
from modular_sphere.envs.swarm import ACT_DIM, STEP_H, STEP_X
from modular_sphere.nn import EPS, Learner, fit_epochs, mlp

Array = NDArray[np.float64]
SPHERE_DIM = 9  # pos, vel, ang_vel
ARENA_HALF = 2.0  # inner faces of the arena walls (sphere_arena.xml) [m]
BOUNDARY_RANGE = 0.3  # boundary distances are clipped to this range [m] (GNS)
BOUNDARY_DIM = 6


def _boundary(pos: torch.Tensor) -> torch.Tensor:
    """Clipped distances to the static geometry, as GNS node features: the four arena walls, the
    step face and the step top (signed: negative once past them), in units of the clip range."""
    x, y, z = pos.unbind(-1)
    d = torch.stack(
        [ARENA_HALF - x, x + ARENA_HALF, ARENA_HALF - y, y + ARENA_HALF, STEP_X - x, z - STEP_H],
        dim=-1,
    )
    return d.clamp(-BOUNDARY_RANGE, BOUNDARY_RANGE) / BOUNDARY_RANGE


class _InteractionNet(nn.Module):
    def __init__(self, hidden: int) -> None:
        super().__init__()
        node_in, edge_in = SPHERE_DIM + BOUNDARY_DIM + ACT_DIM, 3 + 1 + 3 + 1 + ACT_DIM + ACT_DIM
        self.message = mlp(edge_in, hidden, hidden)
        self.node = mlp(node_in + hidden, SPHERE_DIM, hidden)
        self.link = mlp(edge_in, 1, hidden)

    def forward(
        self,
        x: torch.Tensor,
        links: torch.Tensor,
        act: torch.Tensor,
        stats: dict[str, torch.Tensor],
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """``x`` (B, N, 9) raw sphere state, ``links`` (B, N, N) in [0, 1], ``act`` (B, N, 4).

        Returns the normalized state change (B, N, 9) and the next link logits (B, N, N)."""
        n = x.shape[1]
        pos, vel = x[..., :3], x[..., 3:6]
        rel_p = pos[:, None, :, :] - pos[:, :, None, :]  # [b, i, j] = p_j - p_i
        rel_v = vel[:, None, :, :] - vel[:, :, None, :]
        dist = rel_p.norm(dim=-1, keepdim=True)
        a_i = act[:, :, None, :].expand(-1, n, n, -1)
        a_j = act[:, None, :, :].expand(-1, n, n, -1)
        edge = torch.cat(
            [rel_p / 0.2, dist / 0.2, rel_v, links[..., None], a_i, a_j], dim=-1
        )  # distances in sphere diameters
        mask = 1.0 - torch.eye(n, device=x.device)
        messages = (self.message(edge) * mask[None, :, :, None]).sum(dim=2)
        node = torch.cat([(x - stats["x_mean"]) / stats["x_std"], _boundary(pos), act], dim=-1)
        delta = self.node(torch.cat([node, messages], dim=-1))
        logits = self.link(edge).squeeze(-1)
        logits = 0.5 * (logits + logits.transpose(1, 2))  # links are symmetric
        return delta, logits.masked_fill(mask == 0, -20.0)


class SwarmWorldModel(Learner):
    """Learned swarm dynamics: ``rollout(spheres0, links0, actions) -> (spheres, links)``."""

    def __init__(self, hidden: int = 128, epochs: int = 30, window: int = 8,
                 batch_size: int = 512, lr: float = 1e-3, seed: int = 0,
                 device: str | None = None) -> None:  # fmt: skip
        super().__init__(lambda: _InteractionNet(hidden), hidden, epochs, batch_size, lr, seed,
                         device)  # fmt: skip
        self.window = window

    def step(
        self, x: torch.Tensor, links: torch.Tensor, act: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """One differentiable step: next raw state and next link probabilities."""
        delta, logits = self.net(x, links, act, self.stats)
        return x + delta * self.stats["d_std"] + self.stats["d_mean"], torch.sigmoid(logits)

    def fit(self, data: SwarmDataset) -> None:
        """Train on ``data``; a second call continues training with the first normalization."""
        torch.manual_seed(self.seed)
        sph, links, act = self._t(data.spheres), self._t(data.links), self._t(data.actions)
        valid = torch.as_tensor(data.valid, device=self.device)
        x_flat, d_flat = sph[:, :-1][valid], (sph[:, 1:] - sph[:, :-1])[valid]
        if not self.stats:
            self.stats = {
                "x_mean": x_flat.mean((0, 1)),
                "x_std": x_flat.std((0, 1)) + EPS,
                "d_mean": d_flat.mean((0, 1)),
                "d_std": d_flat.std((0, 1)) + EPS,
            }
        h = self.window
        e_idx, t_idx = torch.nonzero(valid[:, : max(valid.shape[1] - h + 1, 0)], as_tuple=True)
        steps = torch.arange(h + 1, device=self.device)

        def window_loss(batch: torch.Tensor) -> torch.Tensor:
            e, t = e_idx[batch, None], t_idx[batch, None] + steps
            xs, ls, acts = sph[e, t], links[e, t], act[e, t[:, :-1]]
            w = valid[e, t[:, :-1]].float()  # padded steps after the end do not count
            x, lk, loss = xs[:, 0], ls[:, 0], torch.zeros((), device=self.device)
            for k in range(h):
                delta, logits = self.net(x, lk, acts[:, k], self.stats)
                target = (xs[:, k + 1] - x - self.stats["d_mean"]) / self.stats["d_std"]
                mse = ((delta - target) ** 2).mean((1, 2))
                bce = nn.functional.binary_cross_entropy_with_logits(
                    logits, ls[:, k + 1], reduction="none"
                ).mean((1, 2))
                loss = loss + ((mse + bce) * w[:, k]).sum() / w[:, k].sum().clamp(min=1)
                x = x + delta * self.stats["d_std"] + self.stats["d_mean"]
                lk = torch.sigmoid(logits)
            return loss / h

        self.train_losses = fit_epochs(self.net.parameters(), e_idx.numel(), window_loss,
                                        self.epochs, self.lr, self.batch_size, self.seed,
                                        self.device, clip=10.0)  # fmt: skip

    @torch.no_grad()
    def rollout(
        self, spheres0: Array, links0: NDArray[np.bool_], actions: Array
    ) -> tuple[Array, Array]:
        """``spheres0`` (B, N, 9), ``links0`` (B, N, N), ``actions`` (B, H, N, 4) ->
        predicted spheres (B, H, N, 9) and link probabilities (B, H, N, N)."""
        x, lk, acts = self._t(spheres0), self._t(links0), self._t(actions)
        xs, ls = [], []
        for k in range(acts.shape[1]):
            x, lk = self.step(x, lk, acts[:, k])
            xs.append(x)
            ls.append(lk)
        return torch.stack(xs, 1).double().cpu().numpy(), torch.stack(ls, 1).double().cpu().numpy()


def evaluate_world_model(
    model: SwarmWorldModel, data: SwarmDataset, horizons: list[int], stride: int = 20
) -> dict[int, dict[str, float]]:
    """Open-loop RMSE per horizon (pos [m], vel [m/s], ang_vel [rad/s]) and link accuracy, on
    fully valid windows; ``const_vel_pos`` is the constant-velocity baseline position RMSE."""
    h = max(horizons)
    dt = 0.05
    windows = [
        (e, t)
        for e in range(data.valid.shape[0])
        for t in range(0, data.valid.shape[1] - h + 1, stride)
        if data.valid[e, t : t + h].all()
    ]
    e, t = np.array(windows).T
    steps = t[:, None] + np.arange(1, h + 1)
    pred, links = model.rollout(
        data.spheres[e, t], data.links[e, t], data.actions[e[:, None], t[:, None] + np.arange(h)]
    )
    target, target_links = data.spheres[e[:, None], steps], data.links[e[:, None], steps]
    x0 = data.spheres[e, t]
    off = ~np.eye(data.links.shape[-1], dtype=bool)  # the diagonal is never a link
    out = {}
    for k in sorted(horizons):
        err = pred[:, k - 1] - target[:, k - 1]
        cv = x0[..., :3] + k * dt * x0[..., 3:6] - target[:, k - 1, ..., :3]
        out[k] = {
            "pos": float(np.sqrt((err[..., :3] ** 2).mean())),
            "vel": float(np.sqrt((err[..., 3:6] ** 2).mean())),
            "ang_vel": float(np.sqrt((err[..., 6:] ** 2).mean())),
            "link_acc": float(((links[:, k - 1] > 0.5) == target_links[:, k - 1])[..., off].mean()),
            "const_vel_pos": float(np.sqrt((cv**2).mean())),
        }
    return out
