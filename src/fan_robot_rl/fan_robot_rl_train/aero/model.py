from __future__ import annotations

import math
from dataclasses import dataclass

import jax
import jax.numpy as jnp


@dataclass(frozen=True)
class AeroConfig:
    mass_kg: float = 0.0027
    gravity: float = 9.81
    ball_diameter_m: float = 0.04
    ball_drag_coeff: float = 0.47
    air_density_kg_m3: float = 1.2
    # 三个风扇构成等边三角形的内切圆半径（米）。
    # 等边三角形里 R(外接) = 2 r(内切)，所以 r = 0.06 m 对应外接圆半径 ≈ 0.12 m。
    fan_triangle_inradius_m: float = 0.06
    base_up_angle_rad: float = 0.82
    # jet 在喷口处的初始半宽（高斯 σ）。EDF 110mm 喷口物理半径 ≈ 0.055 m，
    # 这里用更紧的 0.04 让物理表现更接近"窄 jet"。
    jet_width_m: float = 0.04
    # jet 沿轴向扩散系数：jet 在距风扇 d 米处的局部半宽 = jet_width_m * (1 + spread*d)。
    # 0.6 对应每米扩散 60%，10 cm 后半宽变 0.046 m，符合典型 EDF 远场表现。
    jet_spread_factor: float = 0.6
    # jet 在轴向的有效作用距离（m）：超过这个距离喷流速度衰减到接近 0；
    # 没有这一项时模型把 jet 当成无限长射流，球离风扇再远也有力。
    # 默认 0.5 m 让 jet 在工作空间(直径 ~0.45 m)内基本不衰减，仅在远场失效。
    jet_decay_length_m: float = 0.5
    ball_air_speed_min_mps: float = 0.0
    ball_air_speed_max_mps: float = 20.0
    throttle_exponent: float = 1.0
    force_scale: float = 1.0
    velocity_damping: float = 0.0012
    workspace_center_z: float = 0.18
    # 是否启用工作空间中心的虚构软弹簧。开启后小球会被一个无形的力拉向中心，
    # 早期训练更容易收敛但物理不真实，会让"风扇没对着球时球也不掉"。
    enable_weak_centering: bool = False
    weak_centering_strength: float = 0.0025


def triangle_inradius_to_circumradius(inradius_m: float) -> float:
    """等边三角形内切圆半径 r 与外接圆半径 R 的关系：R = 2 r。"""
    return 2.0 * float(inradius_m)


def triangle_side_to_radius(side_m: float) -> float:
    """等边三角形边长 a 与外接圆半径 R 的关系：R = a / √3。"""
    return float(side_m) / math.sqrt(3.0)


def fan_positions(radius_m: float) -> jax.Array:
    # 约定：以等边三角形中心为原点，X 指向 f0，Z 垂直平面向上。
    # 所以三个风扇沿 ψ = 0° / 120° / 240° 均匀分布（CCW 从 +X 起算）。
    psi = jnp.deg2rad(jnp.array([0.0, 120.0, 240.0]))
    return jnp.stack(
        [
            radius_m * jnp.cos(psi),
            radius_m * jnp.sin(psi),
            jnp.zeros_like(psi),
        ],
        axis=-1,
    )


def fan_positions_from_side(side_m: float) -> jax.Array:
    """按等边三角形边长生成三个风扇坐标（与 ``fan_positions`` 等价）。"""
    return fan_positions(triangle_side_to_radius(side_m))


def fan_positions_from_inradius(inradius_m: float) -> jax.Array:
    """按等边三角形内切圆半径生成三个风扇坐标。"""
    return fan_positions(triangle_inradius_to_circumradius(inradius_m))


def _base_direction(psi: jax.Array, base_up_angle_rad: float) -> jax.Array:
    return jnp.array(
        [
            -jnp.cos(base_up_angle_rad) * jnp.cos(psi),
            -jnp.cos(base_up_angle_rad) * jnp.sin(psi),
            jnp.sin(base_up_angle_rad),
        ]
    )


def fan_vectors(cfg: AeroConfig) -> jax.Array:
    """Return the fixed unit jet vectors for the MVP three-EDF layout."""
    psi = jnp.deg2rad(jnp.array([0.0, 120.0, 240.0]))
    directions = jax.vmap(lambda fan_psi: _base_direction(fan_psi, cfg.base_up_angle_rad))(psi)
    return directions / (jnp.linalg.norm(directions, axis=-1, keepdims=True) + 1e-8)


def fan_local_axes(cfg: AeroConfig) -> tuple[jax.Array, jax.Array, jax.Array]:
    """每个风扇局部坐标系的 (base_dir, e_tan, e_perp) 单位向量，形状均为 (3, 3)。

    ``e_tan``  位于水平面内，沿 ψ 方向的切向；``e_perp`` 与 ``base_dir``、``e_tan``
    都正交，约等于"侧面抬起"方向。三轴正交，可用于绕局部轴的旋转参数化。
    """
    psi = jnp.deg2rad(jnp.array([0.0, 120.0, 240.0]))
    base = jax.vmap(lambda fan_psi: _base_direction(fan_psi, cfg.base_up_angle_rad))(psi)
    base = base / (jnp.linalg.norm(base, axis=-1, keepdims=True) + 1e-8)
    e_tan = jnp.stack([-jnp.sin(psi), jnp.cos(psi), jnp.zeros_like(psi)], axis=-1)
    e_perp = jnp.cross(base, e_tan)
    e_perp = e_perp / (jnp.linalg.norm(e_perp, axis=-1, keepdims=True) + 1e-8)
    # 用 e_perp 与 base 重建 e_tan，保证三轴严格正交
    e_tan_orth = jnp.cross(e_perp, base)
    return base, e_tan_orth, e_perp


def fan_dynamic_directions(gimbal_angles: jax.Array, cfg: AeroConfig) -> jax.Array:
    """根据每个风扇的两个万向节角度，返回当前指向的单位向量 (3, 3)。

    ``gimbal_angles`` 形状 ``(3, 2)``：第 0 列是绕 ``e_perp`` 的旋转角 ``α``（让指向
    在 base-e_tan 平面内偏移），第 1 列是绕 ``e_tan`` 的旋转角 ``β``（让指向再朝
    ``e_perp`` 方向偏移）。使用球面 sin/cos 复合，结果保持单位向量且对角度可微。
    """
    base, e_tan, e_perp = fan_local_axes(cfg)
    alpha = gimbal_angles[:, 0:1]
    beta = gimbal_angles[:, 1:2]
    direction = (
        jnp.cos(alpha) * jnp.cos(beta) * base
        + jnp.sin(alpha) * jnp.cos(beta) * e_tan
        + jnp.sin(beta) * e_perp
    )
    return direction / (jnp.linalg.norm(direction, axis=-1, keepdims=True) + 1e-8)


def throttle_to_ball_air_speed(throttle: jax.Array, cfg: AeroConfig) -> jax.Array:
    """Map EDF throttle to measured/estimated air speed at the ball workspace."""
    throttle = jnp.clip(throttle, 0.0, 1.0)
    shaped = throttle**cfg.throttle_exponent
    return cfg.ball_air_speed_min_mps + shaped * (
        cfg.ball_air_speed_max_mps - cfg.ball_air_speed_min_mps
    )


def compute_aero_force(
    position: jax.Array,
    velocity: jax.Array,
    throttle: jax.Array,
    cfg: AeroConfig,
    gimbal_angles: jax.Array | None = None,
) -> tuple[jax.Array, jax.Array, jax.Array]:
    """Placeholder three-EDF force model for the MVP framework.

    The model treats each EDF command as a continuous throttle that maps to the
    air speed measured at the ball workspace. The ball force is a simple drag
    estimate for a standard 40 mm, 2.7 g ping-pong ball. Bench measurements
    should replace the speed map and envelope before sim-to-real claims.

    若提供 ``gimbal_angles``（形状 ``(3, 2)``），每个风扇的喷射方向会按局部万向节
    角度旋转；不提供则退化为固定 base 方向。
    """
    positions = fan_positions_from_inradius(cfg.fan_triangle_inradius_m)
    if gimbal_angles is None:
        directions = fan_vectors(cfg)
    else:
        directions = fan_dynamic_directions(gimbal_angles, cfg)
    ball_air_speeds = throttle_to_ball_air_speed(throttle, cfg)
    ball_area = jnp.pi * (0.5 * cfg.ball_diameter_m) ** 2

    target_center = jnp.array([0.0, 0.0, cfg.workspace_center_z])
    rel_to_center = position - target_center

    def one_fan(fan_pos: jax.Array, direction: jax.Array, jet_speed: jax.Array) -> jax.Array:
        rel = position - fan_pos
        axial_distance = jnp.maximum(jnp.dot(rel, direction), 0.0)
        nearest = fan_pos + axial_distance * direction
        radial_distance = jnp.linalg.norm(position - nearest)
        # 圆锥扩散：jet 局部半宽随轴向距离线性增大；同时核心速度按 σ0/σ(d) 衰减
        # （质量守恒近似）。在喷口附近 jet 又窄又强，远离风扇时迅速变宽变弱，
        # 这样三股窄 jet 只在等边三角形上方相交，外侧自然没有支撑力。
        local_sigma = cfg.jet_width_m * (1.0 + cfg.jet_spread_factor * axial_distance)
        radial_envelope = jnp.exp(-0.5 * (radial_distance / jnp.maximum(local_sigma, 1e-6)) ** 2)
        # 远场附加指数衰减，避免数学上的"无限远还有微弱支撑"
        axial_envelope = jnp.exp(-axial_distance / jnp.maximum(cfg.jet_decay_length_m, 1e-6))
        envelope = radial_envelope * axial_envelope
        # jet 局部速度：扩散后核心被稀释，速度 ~ σ0 / σ(d)
        speed_attenuation = cfg.jet_width_m / jnp.maximum(local_sigma, 1e-6) * axial_envelope
        jet_velocity = direction * jet_speed * speed_attenuation
        rel_air = jet_velocity - velocity
        dynamic_drag = (
            0.5
            * cfg.air_density_kg_m3
            * cfg.ball_drag_coeff
            * ball_area
            * envelope
            * jnp.linalg.norm(rel_air)
            * rel_air
        )
        return cfg.force_scale * dynamic_drag

    fan_forces = jax.vmap(one_fan)(positions, directions, ball_air_speeds)
    damping = -cfg.velocity_damping * velocity
    if cfg.enable_weak_centering:
        # 训练捷径：拉向工作空间中心的软弹簧；默认关闭，防止"风扇没对着球也不掉"
        centering = -cfg.weak_centering_strength * rel_to_center
    else:
        centering = jnp.zeros_like(velocity)
    total = jnp.sum(fan_forces, axis=0) + damping + centering
    return total, fan_forces, ball_air_speeds
