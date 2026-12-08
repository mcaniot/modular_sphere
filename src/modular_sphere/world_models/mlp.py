"""PyTorch MLP world model (optional extra ``modular-sphere[torch]``).

Deterministic one-step dynamics model as in the model-based RL literature (PETS, Chua et al. 2018;
MBPO, Janner et al. 2019): an MLP predicts the normalized change ``obs[t+1] - obs[t]`` from the
normalized ``(obs[t], action[t])`` and is rolled out autoregressively. Deviation from those
references: a single deterministic network instead of a probabilistic ensemble.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import torch
from numpy.typing import NDArray
from torch import nn

from modular_sphere.data.trajectories import TrajectoryDataset
from modular_sphere.nn import EPS, fit_epochs, mlp, resolve_device

Array = NDArray[np.float64]


class MLPWorldModel:
    """Implements ``WorldModel`` (``rollout``) and ``fit``; numpy in, numpy out."""

    def __init__(self, hidden: int = 256, layers: int = 3, epochs: int = 50,
                 batch_size: int = 1024, lr: float = 1e-3, weight_decay: float = 1e-5,
                 seed: int = 0, device: str | None = None) -> None:  # fmt: skip
        self.hidden, self.layers = hidden, layers
        self.epochs, self.batch_size, self.lr, self.weight_decay = (
            epochs,
            batch_size,
            lr,
            weight_decay,
        )
        self.seed = seed
        self.device = resolve_device(device)
        self.net: nn.Sequential | None = None
        self.stats: dict[str, torch.Tensor] = {}
        self.train_losses: list[float] = []

    def _build(self, obs_dim: int, act_dim: int) -> nn.Sequential:
        return mlp(obs_dim + act_dim, obs_dim, self.hidden, self.layers).to(self.device)

    def _tensor(self, x: Array) -> torch.Tensor:
        return torch.as_tensor(x, dtype=torch.float32, device=self.device)

    def fit(self, dataset: TrajectoryDataset) -> None:
        torch.manual_seed(self.seed)
        obs = self._tensor(dataset.obs[:, :-1].reshape(-1, dataset.obs.shape[-1]))
        act = self._tensor(dataset.actions.reshape(-1, dataset.actions.shape[-1]))
        delta = self._tensor(np.diff(dataset.obs, axis=1).reshape(-1, dataset.obs.shape[-1]))
        self.stats = {"obs_mean": obs.mean(0), "obs_std": obs.std(0) + EPS,
                      "delta_mean": delta.mean(0), "delta_std": delta.std(0) + EPS}  # fmt: skip
        x = torch.cat([(obs - self.stats["obs_mean"]) / self.stats["obs_std"], act], dim=-1)
        y = (delta - self.stats["delta_mean"]) / self.stats["delta_std"]
        self.net = net = self._build(obs.shape[-1], act.shape[-1])
        self.train_losses = fit_epochs(net.parameters(), x.shape[0],
                                       lambda idx: nn.functional.mse_loss(net(x[idx]), y[idx]),
                                       self.epochs, self.lr, self.batch_size, self.seed,
                                       self.device, self.weight_decay)  # fmt: skip

    @torch.no_grad()
    def rollout(self, obs0: Array, actions: Array) -> Array:
        net = self.net
        if net is None:
            raise RuntimeError("MLPWorldModel.fit (or load) must be called before rollout")
        net.eval()
        s = self.stats
        obs = self._tensor(obs0)
        acts = self._tensor(actions)
        preds = torch.empty((*acts.shape[:2], obs.shape[-1]), device=self.device)
        for k in range(acts.shape[1]):
            x = torch.cat([(obs - s["obs_mean"]) / s["obs_std"], acts[:, k]], dim=-1)
            obs = obs + net(x) * s["delta_std"] + s["delta_mean"]
            preds[:, k] = obs
        return preds.double().cpu().numpy()

    def save(self, path: str | Path) -> None:
        net = self.net
        if net is None:
            raise RuntimeError("nothing to save: call fit first")
        dims = (net[0].in_features, net[-1].out_features)
        torch.save({"hidden": self.hidden, "layers": self.layers, "state": net.state_dict(),
                    "stats": self.stats, "dims": dims}, path)  # fmt: skip

    @classmethod
    def load(cls, path: str | Path, device: str | None = None) -> MLPWorldModel:
        model = cls(device=device)
        ckpt = torch.load(path, map_location=model.device, weights_only=True)
        model.hidden, model.layers = ckpt["hidden"], ckpt["layers"]
        in_dim, obs_dim = ckpt["dims"]
        model.net = net = model._build(obs_dim, in_dim - obs_dim)
        net.load_state_dict(ckpt["state"])
        model.stats = {k: v.to(model.device) for k, v in ckpt["stats"].items()}
        return model
