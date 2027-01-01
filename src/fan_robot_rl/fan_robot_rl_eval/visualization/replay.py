from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np

try:
    from mpl_toolkits.mplot3d import Axes3D as _Axes3D  # noqa: F401
except Exception as exc:  # pragma: no cover - depends on local matplotlib install
    AXES3D_IMPORT_ERROR: Exception | None = exc
else:
    AXES3D_IMPORT_ERROR = None


XY_LIMIT = 0.24
Z_LIMIT = (0.0, 0.38)
WORKSPACE_XY_LIMIT = 0.22
WORKSPACE_Z_LIMIT = (0.04, 0.36)
DEFAULT_ELEV = 25.0
DEFAULT_AZIM = -60.0


def _load_rollout(rollout_path: str | Path) -> dict[str, np.ndarray]:
    with np.load(rollout_path) as data:
        return {name: np.asarray(data[name]) for name in data.files}


def _episode_boundaries(data: dict[str, np.ndarray], total_frames: int) -> np.ndarray:
    """Return cumulative end indices per episode, e.g. [120, 230, 350].

    Falls back to a single-episode rollout when ``episode_lengths`` is missing,
    which keeps backward compatibility with older rollout files.
    """
    if "episode_lengths" in data:
        lengths = np.asarray(data["episode_lengths"], dtype=np.int64)
        if lengths.sum() != total_frames:
            raise ValueError(
                f"episode_lengths sum {int(lengths.sum())} does not match frame count {total_frames}"
            )
        return np.cumsum(lengths)
    return np.array([total_frames], dtype=np.int64)


def _episode_index(boundaries: np.ndarray, frame_index: int) -> int:
    return int(np.searchsorted(boundaries, frame_index, side="right"))


def _episode_start(boundaries: np.ndarray, episode_index: int) -> int:
    return 0 if episode_index == 0 else int(boundaries[episode_index - 1])


def _episode_final_indices(
    data: dict[str, np.ndarray],
    total_frames: int,
    boundaries: np.ndarray,
) -> np.ndarray:
    done = np.asarray(data.get("done", np.zeros((total_frames,), dtype=bool)), dtype=bool)
    if done.shape[0] != total_frames:
        raise ValueError(f"done length {done.shape[0]} does not match frame count {total_frames}")

    final_indices: list[int] = []
    for ep in range(boundaries.size):
        start = _episode_start(boundaries, ep)
        end = int(boundaries[ep])
        done_offsets = np.flatnonzero(done[start:end])
        if done_offsets.size > 0:
            final_indices.append(start + int(done_offsets[0]))
        else:
            final_indices.append(end - 1)
    return np.asarray(final_indices, dtype=np.int64)


def _format_point(point: np.ndarray) -> str:
    return "x={x:+.3f} m\n y={y:+.3f} m\n z={z:+.3f} m".format(
        x=float(point[0]),
        y=float(point[1]),
        z=float(point[2]),
    )


def _apply_initial_view(ax, elev: float | None, azim: float | None) -> None:
    ax.view_init(
        elev=DEFAULT_ELEV if elev is None else elev,
        azim=DEFAULT_AZIM if azim is None else azim,
    )


def _draw_workspace(ax) -> None:
    x0, x1 = -WORKSPACE_XY_LIMIT, WORKSPACE_XY_LIMIT
    y0, y1 = -WORKSPACE_XY_LIMIT, WORKSPACE_XY_LIMIT
    z0, z1 = WORKSPACE_Z_LIMIT
    corners = np.array(
        [
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ]
    )
    edges = (
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    )
    for start, end in edges:
        segment = corners[[start, end]]
        ax.plot(segment[:, 0], segment[:, 1], segment[:, 2], color="0.78", linewidth=0.8)


def _configure_axes(ax) -> None:
    ax.set_xlim(-XY_LIMIT, XY_LIMIT)
    ax.set_ylim(-XY_LIMIT, XY_LIMIT)
    ax.set_zlim(*Z_LIMIT)
    # 显式恢复正向 z 轴（小值在底、大值在顶），防止 mpl3d 在某些视角下默认翻转
    if ax.zaxis_inverted():
        ax.invert_zaxis()
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_box_aspect((1.0, 1.0, 0.8))
    ax.mouse_init()
    _draw_workspace(ax)


def _add_3d_axes(fig):
    if AXES3D_IMPORT_ERROR is not None:
        raise RuntimeError(
            "Matplotlib 3D projection is unavailable. Reinstall matplotlib in a clean environment."
        ) from AXES3D_IMPORT_ERROR
    return fig.add_subplot(111, projection="3d")


def plot_rollout(
    rollout_path: str | Path,
    output_path: str | Path | None = None,
    *,
    final_only: bool = False,
    elev: float | None = None,
    azim: float | None = None,
) -> Path | None:
    data = _load_rollout(rollout_path)
    positions = data["p"]
    targets = data["p_target"]
    done_reason = data.get("done_reason", np.zeros((positions.shape[0],), dtype=np.int32))
    boundaries = _episode_boundaries(data, positions.shape[0])
    final_indices = _episode_final_indices(data, positions.shape[0], boundaries)

    fig = plt.figure(figsize=(8, 7))
    ax = _add_3d_axes(fig)
    _configure_axes(ax)
    _apply_initial_view(ax, elev, azim)
    if not final_only:
        # 多 episode 时按段绘制，避免 episode 切换处出现穿越连线
        for ep in range(boundaries.size):
            start = _episode_start(boundaries, ep)
            end = int(boundaries[ep])
            ax.plot(
                positions[start:end, 0],
                positions[start:end, 1],
                positions[start:end, 2],
                label="ball" if ep == 0 else None,
            )
            ax.plot(
                targets[start:end, 0],
                targets[start:end, 1],
                targets[start:end, 2],
                "--",
                label="target" if ep == 0 else None,
            )
    ax.scatter(targets[0, 0], targets[0, 1], targets[0, 2], marker="x", s=80, label="target start")

    summary_lines = ["final landing points:"]
    for ep, index in enumerate(final_indices):
        point = positions[index]
        ax.scatter(
            point[0],
            point[1],
            point[2],
            c="red",
            edgecolors="black",
            s=90,
            label="final landing" if ep == 0 else None,
        )
        ax.text(
            point[0],
            point[1],
            point[2],
            f"ep {ep + 1}\n{_format_point(point)}",
            fontsize=8,
            color="darkred",
        )
        summary_lines.append(
            "ep {ep}: [{x:+.3f}, {y:+.3f}, {z:+.3f}] m  reason={reason}".format(
                ep=ep + 1,
                x=float(point[0]),
                y=float(point[1]),
                z=float(point[2]),
                reason=int(done_reason[index]),
            )
        )
    ax.text2D(0.03, 0.03, "\n".join(summary_lines), transform=ax.transAxes, fontsize=8)

    ax.legend(loc="upper right")
    ax.set_title("fan-robot final landing view" if final_only else "fan-robot rollout")
    fig.tight_layout()

    if output_path is None:
        plt.show()
        return None
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)
    return output


def animate_rollout(
    rollout_path: str | Path,
    output_path: str | Path | None = None,
    *,
    fps: int = 30,
    stride: int = 1,
    force_scale: float = 1.5,
    elev: float | None = None,
    azim: float | None = None,
) -> Path | None:
    data = _load_rollout(rollout_path)
    positions = data["p"]
    targets = data["p_target"]
    forces = data.get("F_aero_total", np.zeros_like(positions))
    rewards = data.get("reward", np.zeros((positions.shape[0],), dtype=np.float32))
    throttles = data.get("fan_throttle", np.zeros((positions.shape[0], 3), dtype=np.float32))
    done = data.get("done", np.zeros((positions.shape[0],), dtype=bool))
    done_reason = data.get("done_reason", np.zeros((positions.shape[0],), dtype=np.int32))
    boundaries = _episode_boundaries(data, positions.shape[0])

    frame_indices = np.arange(0, positions.shape[0], max(1, stride))
    if frame_indices.size == 0:
        raise ValueError(f"No rollout frames found in {rollout_path}")

    fig = plt.figure(figsize=(8, 7))
    ax = _add_3d_axes(fig)
    _configure_axes(ax)
    _apply_initial_view(ax, elev, azim)
    # 把每个 episode 的目标轨迹分段画虚线，避免 episode 切换时出现连接线
    for ep in range(boundaries.size):
        start = _episode_start(boundaries, ep)
        end = int(boundaries[ep])
        ax.plot(
            targets[start:end, 0],
            targets[start:end, 1],
            targets[start:end, 2],
            "--",
            color="0.35",
            label="target" if ep == 0 else None,
        )
    (trail_line,) = ax.plot([], [], [], color="tab:blue", linewidth=1.8, label="trail")
    (ball_marker,) = ax.plot([], [], [], "o", color="tab:orange", markersize=9, label="ball")
    (target_marker,) = ax.plot([], [], [], "x", color="black", markersize=9, label="target now")
    status_text = ax.text2D(0.03, 0.96, "", transform=ax.transAxes)
    force_artist = {"artist": None}

    if np.any(done):
        for done_index in np.flatnonzero(done):
            ax.scatter(
                positions[done_index, 0],
                positions[done_index, 1],
                positions[done_index, 2],
                c="red",
                s=80,
            )

    def update(frame_index: int):
        point = positions[frame_index]
        target = targets[frame_index]
        force = forces[frame_index]
        episode_idx = _episode_index(boundaries, frame_index)
        episode_start = _episode_start(boundaries, episode_idx)
        # trail 只显示当前 episode 内的轨迹，episode 切换时自动从头画
        trail = positions[episode_start : frame_index + 1]

        trail_line.set_data(trail[:, 0], trail[:, 1])
        trail_line.set_3d_properties(trail[:, 2])
        ball_marker.set_data([point[0]], [point[1]])
        ball_marker.set_3d_properties([point[2]])
        target_marker.set_data([target[0]], [target[1]])
        target_marker.set_3d_properties([target[2]])

        if force_artist["artist"] is not None:
            force_artist["artist"].remove()
        force_artist["artist"] = ax.quiver(
            point[0],
            point[1],
            point[2],
            force[0],
            force[1],
            force[2],
            length=force_scale,
            normalize=False,
            color="tab:red",
            linewidth=1.5,
        )

        status_text.set_text(
            "episode={ep}/{total}  frame={frame}  reward={reward:.3f}\n"
            "throttle=[{t0:.2f}, {t1:.2f}, {t2:.2f}]  done={done} reason={reason}".format(
                ep=episode_idx + 1,
                total=boundaries.size,
                frame=frame_index,
                reward=float(rewards[frame_index]),
                t0=float(throttles[frame_index, 0]),
                t1=float(throttles[frame_index, 1]),
                t2=float(throttles[frame_index, 2]),
                done=bool(done[frame_index]),
                reason=int(done_reason[frame_index]),
            )
        )
        return trail_line, ball_marker, target_marker, status_text, force_artist["artist"]

    animation = FuncAnimation(
        fig,
        update,
        frames=frame_indices,
        interval=1000.0 / max(1, fps),
        blit=False,
    )
    ax.legend(loc="upper right")
    ax.set_title("fan-robot rollout animation")
    fig.tight_layout()

    if output_path is None:
        plt.show()
        return None

    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        if output.suffix.lower() == ".gif":
            animation.save(output, writer=PillowWriter(fps=fps), dpi=120)
        else:
            animation.save(output, fps=fps, dpi=120)
    finally:
        plt.close(fig)
    return output
