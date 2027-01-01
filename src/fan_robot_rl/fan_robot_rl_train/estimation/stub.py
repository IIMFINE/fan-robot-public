from __future__ import annotations

import numpy as np


class SimulationEstimator:
    """Estimator-shaped adapter for simulated state.

    The real estimator should keep this output contract:
    p_hat, v_hat, P_cov, valid.
    """

    def update(self, frame: object, t: float) -> dict[str, np.ndarray | bool]:
        del t
        if not isinstance(frame, dict) or "p" not in frame or "v" not in frame:
            return {
                "p_hat": np.zeros(3, dtype=np.float32),
                "v_hat": np.zeros(3, dtype=np.float32),
                "P_cov": np.eye(6, dtype=np.float32),
                "valid": False,
            }
        return {
            "p_hat": np.asarray(frame["p"], dtype=np.float32),
            "v_hat": np.asarray(frame["v"], dtype=np.float32),
            "P_cov": np.eye(6, dtype=np.float32) * 1e-4,
            "valid": True,
        }
