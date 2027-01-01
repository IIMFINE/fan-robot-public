from __future__ import annotations

import matplotlib
import numpy as np
import pytest

matplotlib.use("Agg")

from fan_robot_rl_eval.visualization import replay

pytestmark = pytest.mark.skipif(
    replay.AXES3D_IMPORT_ERROR is not None,
    reason=f"Matplotlib 3D projection unavailable: {replay.AXES3D_IMPORT_ERROR}",
)


def _write_rollout(path) -> None:
    positions = np.array(
        [
            [0.0, 0.0, 0.18],
            [0.01, 0.0, 0.19],
            [0.02, 0.01, 0.2],
        ],
        dtype=np.float32,
    )
    targets = np.zeros_like(positions)
    targets[:, 2] = 0.18
    np.savez(
        path,
        p=positions,
        p_target=targets,
        F_aero_total=np.ones_like(positions) * np.array([0.0, 0.0, 0.02], dtype=np.float32),
        fan_throttle=np.ones((positions.shape[0], 3), dtype=np.float32) * 0.5,
        reward=np.linspace(0.0, 1.0, positions.shape[0], dtype=np.float32),
        done=np.array([False, False, True]),
        done_reason=np.array([0, 0, 5], dtype=np.int32),
    )


def test_plot_rollout_writes_image(tmp_path) -> None:
    rollout = tmp_path / "rollout.npz"
    output = tmp_path / "replay.png"
    _write_rollout(rollout)

    result = replay.plot_rollout(rollout, output)

    assert result == output
    assert output.stat().st_size > 0


def test_plot_rollout_final_only_writes_image(tmp_path) -> None:
    rollout = tmp_path / "rollout.npz"
    output = tmp_path / "final_landing.png"
    _write_rollout(rollout)

    result = replay.plot_rollout(rollout, output, final_only=True, elev=25, azim=-55)

    assert result == output
    assert output.stat().st_size > 0


def test_animate_rollout_writes_gif(tmp_path) -> None:
    rollout = tmp_path / "rollout.npz"
    output = tmp_path / "replay.gif"
    _write_rollout(rollout)

    result = replay.animate_rollout(rollout, output, fps=2)

    assert result == output
    assert output.stat().st_size > 0


def _write_multi_episode_rollout(path) -> None:
    # 两段 episode：长度分别 3 和 2
    positions = np.array(
        [
            [0.00, 0.00, 0.18],
            [0.01, 0.00, 0.19],
            [0.02, 0.01, 0.20],
            [0.05, 0.05, 0.22],
            [0.06, 0.06, 0.23],
        ],
        dtype=np.float32,
    )
    targets = np.zeros_like(positions)
    targets[:, 2] = 0.18
    np.savez(
        path,
        p=positions,
        p_target=targets,
        F_aero_total=np.ones_like(positions) * np.array([0.0, 0.0, 0.02], dtype=np.float32),
        fan_throttle=np.ones((positions.shape[0], 3), dtype=np.float32) * 0.5,
        reward=np.linspace(0.0, 1.0, positions.shape[0], dtype=np.float32),
        done=np.array([False, False, True, False, True]),
        done_reason=np.array([0, 0, 5, 0, 5], dtype=np.int32),
        episode_lengths=np.array([3, 2], dtype=np.int64),
    )


def test_animate_rollout_handles_multiple_episodes(tmp_path) -> None:
    rollout = tmp_path / "multi_rollout.npz"
    output = tmp_path / "multi_replay.gif"
    _write_multi_episode_rollout(rollout)

    result = replay.animate_rollout(rollout, output, fps=2)

    assert result == output
    assert output.stat().st_size > 0


def test_plot_rollout_handles_multiple_episodes(tmp_path) -> None:
    rollout = tmp_path / "multi_rollout.npz"
    output = tmp_path / "multi_replay.png"
    _write_multi_episode_rollout(rollout)

    result = replay.plot_rollout(rollout, output)

    assert result == output
    assert output.stat().st_size > 0


def test_episode_final_indices_prefers_done_then_episode_end(tmp_path) -> None:
    rollout = tmp_path / "multi_rollout.npz"
    _write_multi_episode_rollout(rollout)
    data = replay._load_rollout(rollout)
    boundaries = replay._episode_boundaries(data, data["p"].shape[0])

    result = replay._episode_final_indices(data, data["p"].shape[0], boundaries)

    assert result.tolist() == [2, 4]
