"""Small per-skill world models against one large world model of the whole swarm.

Every model predicts the next state of all spheres from their states, the executed actions and
the links (action-conditioned, actions and links given at every step). Kinds (``KINDS``):

- ``world``: one set transformer over sphere tokens and one token per step face of the course,
  world frame (the large monolithic model);
- ``id``: ``world`` plus the skill and role of each sphere (SkiMo / TD-MPC2-style conditioning);
- ``frame``: one shared transformer, each sphere in the frame of the skill call it executes
  (``call_ref``; idle spheres in their own frame), with skill, role and the call's step rise;
- ``modular``: the inputs of ``frame``, but one small transformer per skill (idle, roll, climb,
  pull), each attending only to the spheres of the same call; a sphere's prediction comes from
  the expert of its skill. ``frame`` against ``modular`` isolates modularity from framing.

Trained on ``skills.episodes`` (scheduler episodes with the active call of every sphere).
"""

from __future__ import annotations

import numpy as np
import torch
from numpy.typing import NDArray
from torch import nn

from modular_sphere.nn import fit_epochs
from modular_sphere.skills.core import STD_FLOOR
from modular_sphere.skills.episodes import N_CATS, SKILL_IDS, STEP_KEYS, Episodes

KINDS = ("world", "id", "frame", "modular")
DELTA_FLOOR = 1e-3  # floor of the state-change std [m, m/s, rad/s per step]


class _Block(nn.Module):
    def __init__(self, width: int, heads: int) -> None:
        super().__init__()
        self.ln1, self.ln2 = nn.LayerNorm(width), nn.LayerNorm(width)
        self.attn = nn.MultiheadAttention(width, heads, batch_first=True)
        self.mlp = nn.Sequential(
            nn.Linear(width, 4 * width), nn.GELU(), nn.Linear(4 * width, width)
        )

    def forward(self, h: torch.Tensor, bias: torch.Tensor) -> torch.Tensor:
        z = self.ln1(h)
        h = h + self.attn(z, z, z, attn_mask=bias, need_weights=False)[0]
        return h + self.mlp(self.ln2(h))


class SetNet(nn.Module):
    """Pre-LN transformer over sphere tokens (and optional face tokens) predicting a normalised
    state change per sphere. Links bias the attention (one learned weight per layer and head);
    ``group`` (B, N) restricts the attention to spheres of the same group."""

    def __init__(self, width: int, layers: int, heads: int, d_in: int, cats: bool,
                 faces: bool) -> None:  # fmt: skip
        super().__init__()
        self.heads = heads
        self.sphere = nn.Linear(d_in, width)
        self.cat = nn.Embedding(N_CATS, width) if cats else None
        self.face = nn.Linear(3, width) if faces else None
        self.blocks = nn.ModuleList(_Block(width, heads) for _ in range(layers))
        self.link_w = nn.Parameter(torch.zeros(layers, heads))
        self.out = nn.Linear(width, 9)

    def forward(self, tok: torch.Tensor, cat: torch.Tensor, links: torch.Tensor,
                group: torch.Tensor | None, faces: torch.Tensor | None
                ) -> torch.Tensor:  # fmt: skip
        h = self.sphere(tok)
        if self.cat is not None:
            h = h + self.cat(cat)
        b, n = h.shape[:2]
        if group is None:
            allow = torch.ones(b, n, n, dtype=torch.bool, device=h.device)
        else:
            allow = group[:, :, None] == group[:, None, :]
        lk = links.float()
        if self.face is not None and faces is not None:
            pad = torch.isnan(faces[..., 0])
            h = torch.cat([h, self.face(torch.nan_to_num(faces))], 1)
            m = faces.shape[1]
            lk = nn.functional.pad(lk, (0, m, 0, m))
            allow = nn.functional.pad(allow, (0, m, 0, m), value=True)
            allow[:, :, n:] &= ~pad[:, None]
        neg = torch.zeros(allow.shape, dtype=h.dtype, device=h.device).masked_fill(~allow, -1e9)
        for k, blk in enumerate(self.blocks):
            bias = self.link_w[k][None, :, None, None] * lk[:, None] + neg[:, None]
            h = blk(h, bias.flatten(0, 1))
        return self.out(h[:, :n])


class SwarmWM(nn.Module):
    """World model of one ``kind`` (``KINDS``). ``step(x, act, ctx)`` maps raw states (B, N, 9)
    and actions (B, N, 4) to the next raw states; ``ctx`` holds ``links`` (B, N, N), ``cat``,
    ``ref``, ``rise``, ``group`` per sphere at that step and the course ``faces``."""

    stats: torch.Tensor

    def __init__(self, kind: str, width: int = 64, layers: int = 2, heads: int = 4) -> None:
        super().__init__()
        if kind not in KINDS:
            raise ValueError(f"unknown kind {kind!r}, expected one of {KINDS}")
        self.kind, self.cfg = kind, {"width": width, "layers": layers, "heads": heads}
        self.framed = kind in ("frame", "modular")
        n_nets = len(SKILL_IDS) if kind == "modular" else 1
        self.nets = nn.ModuleList(
            SetNet(width, layers, heads, 13 + self.framed, kind != "world", not self.framed)
            for _ in range(n_nets)
        )
        self.register_buffer("stats", torch.ones(4, 9))  # x mean, x std, delta mean, delta std

    def _rel(self, x: torch.Tensor, ctx: dict[str, torch.Tensor]) -> torch.Tensor:
        if not self.framed:
            return x
        ref = ctx["ref"]
        origin = torch.where(torch.isnan(ref), x[..., :3], ref)
        return torch.cat([x[..., :3] - origin, x[..., 3:]], -1)

    def step(self, x: torch.Tensor, act: torch.Tensor, ctx: dict[str, torch.Tensor]
             ) -> torch.Tensor:  # fmt: skip
        z = (self._rel(x, ctx) - self.stats[0]) / self.stats[1]
        tok = torch.cat([z, act, ctx["rise"][..., None]] if self.framed else [z, act], -1)
        cat, links = ctx["cat"], ctx["links"]
        if self.kind != "modular":
            d = self.nets[0](tok, cat, links, None, None if self.framed else ctx["faces"])
        else:
            d, skill = torch.zeros_like(x), cat // 2
            for s, net in enumerate(self.nets):
                own = skill == s
                if own.any():
                    d = torch.where(own[..., None], net(tok, cat, links, ctx["group"], None), d)
        return x + d * self.stats[3] + self.stats[2]

    def fit_stats(self, x: torch.Tensor, nxt: torch.Tensor, ctx: dict[str, torch.Tensor],
                  mask: torch.Tensor) -> None:  # fmt: skip
        """Normalisation from transitions (M, N, 9) -> (M, N, 9), valid where ``mask`` (M,)."""
        rel, d = self._rel(x, ctx)[mask].flatten(0, 1), (nxt - x)[mask].flatten(0, 1)
        self.stats.copy_(torch.stack([rel.mean(0), rel.std(0).clamp_min(STD_FLOOR),
                                      d.mean(0), d.std(0).clamp_min(DELTA_FLOOR)]))  # fmt: skip

    def n_params(self) -> int:
        return sum(p.numel() for p in self.parameters())


def windows(ep: Episodes, w: int, stride: int, device: torch.device | str = "cpu"
            ) -> dict[str, torch.Tensor]:  # fmt: skip
    """Windows of ``w`` steps starting every ``stride`` valid steps: ``x`` (M, w+1, N, 9),
    ``act`` (M, w, N, 4), the ``STEP_KEYS`` (M, w, N, ...), ``mask`` (M, w), ``faces``."""
    e_idx, t_idx = np.nonzero(ep.valid)
    keep = t_idx % stride == 0
    e_idx, t_idx = e_idx[keep], t_idx[keep]
    steps = t_idx[:, None] + np.arange(w + 1)
    big = ep.valid.shape[1]
    st = np.minimum(steps[:, :w], big - 1)
    out = {
        "x": ep.spheres[e_idx[:, None], np.minimum(steps, big)],
        "act": ep.actions[e_idx[:, None], st],
        "mask": ep.valid[e_idx[:, None], st] & (steps[:, :w] < big),
        "faces": ep.faces[e_idx],
        "episode": e_idx,
        "t": t_idx,
    }
    for k in STEP_KEYS:
        out[k] = getattr(ep, k)[e_idx[:, None], st]
    floats = {"x", "act", "faces", "ref", "rise"}
    return {k: torch.as_tensor(v, dtype=torch.float32 if k in floats else None, device=device)
            for k, v in out.items()}  # fmt: skip


def _ctx(b: dict[str, torch.Tensor], t: int) -> dict[str, torch.Tensor]:
    return {**{k: b[k][:, t] for k in STEP_KEYS}, "faces": b["faces"]}


def rollout(model: SwarmWM, b: dict[str, torch.Tensor], h: int | None = None) -> torch.Tensor:
    """Open-loop prediction (M, h, N, 9) of a window batch from its first state."""
    xh, out = b["x"][:, 0], []
    for t in range(b["act"].shape[1] if h is None else h):
        xh = model.step(xh, b["act"][:, t], _ctx(b, t))
        out.append(xh)
    return torch.stack(out, 1)


def unroll_loss(model: SwarmWM, b: dict[str, torch.Tensor]) -> torch.Tensor:
    """Mean squared normalised state-change error of the open-loop unroll over valid steps."""
    err = ((rollout(model, b) - b["x"][:, 1:]) / model.stats[3]) ** 2
    m = b["mask"].float()
    return (err.mean((-1, -2)) * m).sum() / m.sum().clamp_min(1)


def fit(model: SwarmWM, data: dict[str, torch.Tensor], epochs: int, lr: float = 3e-4,
        batch_size: int = 256, seed: int = 0, params: list[nn.Parameter] | None = None
        ) -> list[float]:  # fmt: skip
    """Normalisation from the windows' first transitions, then AdamW with cosine decay on the
    unroll loss; returns the loss per epoch. With ``params`` (continual learning), trains only
    those parameters and keeps the normalisation."""
    torch.manual_seed(seed)
    if params is None:
        params = list(model.parameters())
        with torch.no_grad():
            model.fit_stats(data["x"][:, 0], data["x"][:, 1], _ctx(data, 0), data["mask"][:, 0])
    return fit_epochs(params, len(data["x"]),
                      lambda idx: unroll_loss(model, {k: v[idx] for k, v in data.items()}),
                      epochs, lr, batch_size, seed, data["x"].device, clip=1.0)  # fmt: skip


@torch.no_grad()
def position_errors(model: SwarmWM, data: dict[str, torch.Tensor], batch_size: int = 256
                    ) -> NDArray[np.float64]:  # fmt: skip
    """Open-loop position error norms (M, w, N) [m], nan on invalid steps."""
    out = []
    for i in range(0, len(data["x"]), batch_size):
        b = {k: v[i : i + batch_size] for k, v in data.items()}
        e = (rollout(model, b)[..., :3] - b["x"][:, 1:, :, :3]).norm(dim=-1)
        out.append(torch.where(b["mask"][..., None], e, torch.nan).cpu().numpy())
    return np.concatenate(out).astype(np.float64)


def load_wm(path: str, device: torch.device | str = "cpu") -> SwarmWM:
    """A world model saved by ``docs/paper/experiments/modular_e1.py``, in eval mode."""
    ck = torch.load(path, map_location=device, weights_only=True)
    model = SwarmWM(ck["kind"], **ck["cfg"]).to(device)
    model.load_state_dict(ck["state"])
    return model.eval()
