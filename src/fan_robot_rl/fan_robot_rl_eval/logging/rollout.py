from __future__ import annotations

from pathlib import Path

import numpy as np


def save_rollout_npz(path: str | Path, records: dict[str, list[np.ndarray | float | int]]) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    arrays = {name: np.asarray(values) for name, values in records.items()}
    np.savez(path, **arrays)
