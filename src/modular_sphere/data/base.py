"""Dataclasses of numpy arrays saved as one compressed ``.npz`` entry per field."""

from __future__ import annotations

from dataclasses import fields
from pathlib import Path
from typing import Any, Self

import numpy as np


class ArrayDataset:
    """Base of ``@dataclass`` datasets whose fields are arrays with the episode axis first."""

    def save(self, path: str | Path) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, **{f.name: getattr(self, f.name) for f in fields(self)})  # type: ignore[arg-type]

    @classmethod
    def load(cls, path: str | Path) -> Self:
        with np.load(path) as data:
            return cls(**{f.name: data[f.name] for f in fields(cls)})  # type: ignore[arg-type]

    @classmethod
    def concat(cls, parts: list[Self]) -> Self:
        names = [f.name for f in fields(cls)]  # type: ignore[arg-type]
        return cls(**{k: np.concatenate([getattr(p, k) for p in parts]) for k in names})

    def subset(self, idx: Any) -> Self:
        """The episodes selected by ``idx`` (index, slice or mask over the first axis)."""
        return type(self)(**{f.name: getattr(self, f.name)[idx] for f in fields(self)})  # type: ignore[arg-type]
