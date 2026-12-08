"""Shared PyTorch building blocks: MLPs, device choice, the training loop and the learner shell
(optional extra ``torch``)."""

from __future__ import annotations

import itertools
import logging
from collections.abc import Callable, Iterable
from typing import Any, Self

import numpy as np
import torch
from numpy.typing import NDArray
from torch import nn

Array = NDArray[np.float64]
EPS = 1e-6  # prevents division by zero in normalisations
logger = logging.getLogger(__name__)


def mlp(d_in: int, d_out: int, hidden: int, layers: int = 2) -> nn.Sequential:
    """``layers`` hidden SiLU layers of width ``hidden``, then a linear output."""
    dims = [d_in] + [hidden] * layers
    blocks: list[nn.Module] = []
    for a, b in itertools.pairwise(dims):
        blocks += [nn.Linear(a, b), nn.SiLU()]
    return nn.Sequential(*blocks, nn.Linear(hidden, d_out))


def resolve_device(device: str | None = None) -> torch.device:
    """``device``, or CUDA when available; an unknown device or an unavailable CUDA falls back to
    the default with a warning."""
    default = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if device is None:
        return default
    try:
        dev = torch.device(device)
    except RuntimeError:
        logger.warning("unknown device %r, falling back to %s", device, default)
        return default
    if dev.type == "cuda" and not torch.cuda.is_available():
        logger.warning("CUDA requested but not available, falling back to CPU")
        return torch.device("cpu")
    return dev


def fit_epochs(params: Iterable[nn.Parameter], n: int,
                batch_loss: Callable[[torch.Tensor], torch.Tensor], epochs: int, lr: float,
                batch_size: int, seed: int, device: torch.device, weight_decay: float = 1e-5,
                clip: float | None = None) -> list[float]:  # fmt: skip
    """AdamW with cosine decay over ``epochs`` seeded shuffles of ``n`` samples;
    ``batch_loss(idx)`` is the mean loss of a batch. Returns the mean loss of each epoch."""
    if n == 0:
        raise ValueError("no training samples")
    params = list(params)
    optim = torch.optim.AdamW(params, lr=lr, weight_decay=weight_decay)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(optim, T_max=epochs)
    gen = torch.Generator(device="cpu").manual_seed(seed)
    losses = []
    for _ in range(epochs):
        total = 0.0
        for idx in torch.randperm(n, generator=gen).to(device).split(batch_size):
            loss = batch_loss(idx)
            optim.zero_grad(set_to_none=True)
            loss.backward()
            if clip is not None:
                nn.utils.clip_grad_norm_(params, clip)
            optim.step()
            total += loss.item() * idx.numel()
        sched.step()
        losses.append(total / n)
    return losses


class Learner:
    """Shared shell of the learned swarm models: training hyper-parameters, a network whose
    initial weights ``seed`` sets, normalisation ``stats`` and checkpoints of both."""

    def __init__(self, net: Callable[[], nn.Module], hidden: int, epochs: int, batch_size: int,
                 lr: float, seed: int, device: str | None) -> None:  # fmt: skip
        self.hidden, self.epochs = hidden, epochs
        self.batch_size, self.lr, self.seed = batch_size, lr, seed
        self.device = resolve_device(device)
        with torch.random.fork_rng(devices=[]):
            torch.manual_seed(seed)
            self.net = net().to(self.device)
        self.stats: dict[str, torch.Tensor] = {}
        self.train_losses: list[float] = []

    def _t(self, x: Array | NDArray[np.bool_]) -> torch.Tensor:
        return torch.as_tensor(np.asarray(x, dtype=np.float32), device=self.device)

    def _config(self) -> dict[str, int]:
        """Architecture stored in the checkpoint, read back by ``_from_config``."""
        return {"hidden": self.hidden}

    @classmethod
    def _from_config(cls, cfg: dict[str, Any], device: str | None) -> Self:
        return cls(hidden=cfg["hidden"], device=device)  # type: ignore[call-arg]

    def save(self, path: str) -> None:
        torch.save({**self._config(), "state": self.net.state_dict(), "stats": self.stats}, path)

    @classmethod
    def load(cls, path: str, device: str | None = None) -> Self:
        ckpt = torch.load(path, map_location=resolve_device(device), weights_only=True)
        model = cls._from_config(ckpt, device)
        model.net.load_state_dict(ckpt["state"])
        model.stats = {k: v.to(model.device) for k, v in ckpt["stats"].items()}
        return model
