"""Shared decentralised swarm policy learned by imitation (optional extra ``torch``).

``SwarmPolicy``: one network shared by all agents on their local observation (decentralised
execution): the other spheres form a set encoded by a shared MLP and mean/max pooled
(Deep Sets, Zaheer et al., 2017). Trained by behaviour cloning of the expert labels, iterated
with DAgger (``data.swarm.collect(policy=...)``).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Self

import numpy as np
import torch
from numpy.typing import NDArray
from torch import nn

from modular_sphere.data.swarm import SwarmDataset, run_episodes, stack_obs
from modular_sphere.envs.swarm import ACT_DIM, obs_slices
from modular_sphere.nn import EPS, Learner, fit_epochs, mlp

Array = NDArray[np.float64]


def squash(out: torch.Tensor) -> torch.Tensor:
    """Raw outputs (..., 4) -> tanh(fx, fy, lift) and the unchanged attach logit."""
    return torch.cat([torch.tanh(out[..., :3]), out[..., 3:]], dim=-1)


def imitation_loss(out: torch.Tensor, expert: torch.Tensor) -> torch.Tensor:
    """Per-sample imitation loss (...,): MSE on fx, fy, lift plus BCE of the attach logit."""
    mse = ((out[..., :3] - expert[..., :3]) ** 2).mean(-1)
    bce = nn.functional.binary_cross_entropy_with_logits(
        out[..., 3], (expert[..., 3] > 0).float(), reduction="none"
    )
    return mse + bce


class PolicyNet(nn.Module):
    def __init__(self, n_spheres: int, hidden: int) -> None:
        super().__init__()
        self.sl = obs_slices(n_spheres)
        self.n = n_spheres
        self.other = mlp(12 + 7, hidden, hidden)
        self.head = mlp(12 + 2 * hidden, ACT_DIM, hidden)

    def forward(self, obs: torch.Tensor, stats: dict[str, torch.Tensor]) -> torch.Tensor:
        """``obs`` (..., obs_dim) -> (..., 4): tanh(fx, fy, lift) and the attach logit."""
        obs = (obs - stats["mean"]) / stats["std"]
        own = obs[..., :12]
        others = obs[..., self.sl["others"]].unflatten(-1, (self.n - 1, 7))
        tokens = torch.cat([own[..., None, :].expand(*others.shape[:-1], 12), others], dim=-1)
        enc = self.other(tokens)
        return squash(self.head(torch.cat([own, enc.mean(-2), enc.amax(-2)], dim=-1)))


class SwarmPolicy(Learner):
    """Shared decentralised policy: callable ``obs dict -> action dict`` (attach in {-1, 1})."""

    def __init__(self, n_spheres: int, hidden: int = 256, epochs: int = 20,
                 batch_size: int = 2048, lr: float = 1e-3, seed: int = 0,
                 device: str | None = None) -> None:  # fmt: skip
        super().__init__(lambda: PolicyNet(n_spheres, hidden), hidden, epochs, batch_size, lr,
                         seed, device)  # fmt: skip
        self.n = n_spheres

    def _config(self) -> dict[str, int]:
        return {"n": self.n, "hidden": self.hidden}

    @classmethod
    def _from_config(cls, cfg: dict[str, Any], device: str | None) -> Self:
        return cls(cfg["n"], hidden=cfg["hidden"], device=device)

    def loss(self, obs: torch.Tensor, expert: torch.Tensor) -> torch.Tensor:
        return imitation_loss(self.net(obs, self.stats), expert)

    def fit(self, data: SwarmDataset) -> None:
        """Behaviour cloning on every valid (local obs, expert label) pair."""
        torch.manual_seed(self.seed)
        valid = data.valid
        obs = self._t(data.obs[:, :-1][valid].reshape(-1, data.obs.shape[-1]))
        expert = self._t(data.expert[valid].reshape(-1, ACT_DIM))
        self.stats = {"mean": obs.mean(0), "std": obs.std(0) + EPS}
        self.train_losses = fit_epochs(
            self.net.parameters(),
            obs.shape[0],
            lambda idx: self.loss(obs[idx], expert[idx]).mean(),
            self.epochs,
            self.lr,
            self.batch_size,
            self.seed,
            self.device,
        )

    @torch.no_grad()
    def act(self, obs: Array) -> Array:
        """Deterministic actions (..., 4) from stacked local observations (..., D)."""
        out = self.net(self._t(obs), self.stats).cpu().numpy().astype(np.float64)
        out[..., 3] = np.where(out[..., 3] > 0, 1.0, -1.0)
        return out

    def __call__(self, obs: dict[str, Array]) -> dict[str, Array]:
        agents = list(obs)
        return dict(zip(agents, self.act(stack_obs(obs, agents)), strict=True))


@dataclass
class PolicyEval:
    success: NDArray[np.bool_]  # per seed
    steps: NDArray[np.int64]  # episode length per seed
    n_arrived: NDArray[np.int64]


def evaluate_policy(policy: SwarmPolicy, n_spheres: int, seeds: list[int]) -> PolicyEval:
    """Closed-loop evaluation in MuJoCo (ground truth), one episode per seed."""
    return PolicyEval(*run_episodes(policy, n_spheres, seeds))
