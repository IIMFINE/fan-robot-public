from __future__ import annotations

from dataclasses import dataclass

import jax
import jax.numpy as jnp


# 9 维 action 的布局：前 3 维是三风扇的归一化油门，后 6 维是三风扇各 2 个万向节角度。
NUM_FANS = 3
GIMBAL_PER_FAN = 2
THROTTLE_DIM = NUM_FANS  # 3
GIMBAL_DIM = NUM_FANS * GIMBAL_PER_FAN  # 6
ACTION_DIM_TOTAL = THROTTLE_DIM + GIMBAL_DIM  # 9


@dataclass(frozen=True)
class ActionLimits:
    throttle_min: float = 0.0
    throttle_neutral: float = 0.3
    throttle_max: float = 1.0
    # 万向节角度限幅（弧度）：α 让指向沿 e_tan 偏转，β 让指向沿 e_perp 抬起 / 压下；
    # 0.45 rad ≈ 26°，覆盖典型云台机械极限并给安全留余量。
    gimbal_alpha_max_rad: float = 0.45
    gimbal_beta_max_rad: float = 0.45


@dataclass(frozen=True)
class SafetyConfig:
    lowpass_alpha: float = 0.35
    max_throttle_delta: float = 0.06
    # 单步万向节角度变化上限（弧度），抑制硬切换造成的物理不连续。
    max_gimbal_delta_rad: float = 0.08


def _split_action(action: jax.Array) -> tuple[jax.Array, jax.Array]:
    """把扁平 action 切成 (throttle_part, gimbal_part)。允许 9 或 3 维输入。"""
    flat = action.reshape(-1)
    throttle = flat[:THROTTLE_DIM]
    if flat.shape[0] >= ACTION_DIM_TOTAL:
        gimbal = flat[THROTTLE_DIM:ACTION_DIM_TOTAL]
    else:
        gimbal = jnp.zeros((GIMBAL_DIM,), dtype=flat.dtype)
    return throttle, gimbal


def _scale_throttle(raw: jax.Array, limits: ActionLimits) -> jax.Array:
    action = jnp.clip(raw, -1.0, 1.0)
    neutral = jnp.clip(
        jnp.asarray(limits.throttle_neutral),
        limits.throttle_min,
        limits.throttle_max,
    )
    lower_span = jnp.maximum(neutral - limits.throttle_min, 1e-8)
    upper_span = jnp.maximum(limits.throttle_max - neutral, 1e-8)
    return jnp.where(
        action < 0.0,
        neutral + action * lower_span,
        neutral + action * upper_span,
    )


def _unscale_throttle(throttle: jax.Array, limits: ActionLimits) -> jax.Array:
    neutral = jnp.clip(
        jnp.asarray(limits.throttle_neutral),
        limits.throttle_min,
        limits.throttle_max,
    )
    throttle = jnp.clip(throttle, limits.throttle_min, limits.throttle_max)
    lower_span = jnp.maximum(neutral - limits.throttle_min, 1e-8)
    upper_span = jnp.maximum(limits.throttle_max - neutral, 1e-8)
    return jnp.where(
        throttle < neutral,
        (throttle - neutral) / lower_span,
        (throttle - neutral) / upper_span,
    )


def _scale_gimbal(raw: jax.Array, limits: ActionLimits) -> jax.Array:
    """把 6 维归一化 gimbal action 映射到弧度，第 0/1 列分别是 α/β。"""
    raw = jnp.clip(raw.reshape(NUM_FANS, GIMBAL_PER_FAN), -1.0, 1.0)
    max_vec = jnp.array(
        [limits.gimbal_alpha_max_rad, limits.gimbal_beta_max_rad],
        dtype=raw.dtype,
    )
    return raw * max_vec  # (3, 2) 弧度


def _unscale_gimbal(gimbal_rad: jax.Array, limits: ActionLimits) -> jax.Array:
    max_vec = jnp.array(
        [limits.gimbal_alpha_max_rad, limits.gimbal_beta_max_rad],
        dtype=gimbal_rad.dtype,
    )
    safe_max = jnp.maximum(max_vec, 1e-8)
    return jnp.clip(gimbal_rad / safe_max, -1.0, 1.0).reshape(GIMBAL_DIM)


# 兼容老调用：仅返回 throttle 标量映射
def _scale_action(raw_action: jax.Array, limits: ActionLimits) -> jax.Array:
    throttle_raw, _ = _split_action(raw_action)
    return _scale_throttle(throttle_raw, limits)


def _unscale_action(throttle: jax.Array, limits: ActionLimits) -> jax.Array:
    return _unscale_throttle(throttle, limits)


def apply_action_safety(
    raw_action: jax.Array,
    previous_filtered_action: jax.Array,
    limits: ActionLimits,
    cfg: SafetyConfig,
) -> tuple[jax.Array, jax.Array, jax.Array, jax.Array]:
    """把 9 维归一化 action 映射成连续的 EDF 油门和万向节角度。

    返回 ``(filtered_norm, throttle, gimbal_rad, safety_state)``：

    - ``filtered_norm`` 维度 9，与输入同维度，写回 ``previous_action``；
    - ``throttle`` 维度 3，物理油门 [0, 1]；
    - ``gimbal_rad`` 形状 ``(3, 2)``，每个风扇 (α, β) 弧度；
    - ``safety_state`` 维度 3，[raw_clip, rate_clip, saturation]。
    """
    throttle_raw, gimbal_raw = _split_action(raw_action)
    prev_throttle_norm, prev_gimbal_norm = _split_action(previous_filtered_action)

    # ---- throttle: 低通 + 速率限幅 ----
    throttle = _scale_throttle(throttle_raw, limits)
    prev_throttle = _scale_throttle(prev_throttle_norm, limits)
    filtered_throttle = cfg.lowpass_alpha * throttle + (1.0 - cfg.lowpass_alpha) * prev_throttle
    throttle_delta = jnp.clip(
        filtered_throttle - prev_throttle,
        -cfg.max_throttle_delta,
        cfg.max_throttle_delta,
    )
    safe_throttle = jnp.clip(
        prev_throttle + throttle_delta,
        limits.throttle_min,
        limits.throttle_max,
    )
    filtered_throttle_norm = _unscale_throttle(safe_throttle, limits)

    # ---- gimbal: 同样低通 + 速率限幅，单位是弧度 ----
    gimbal = _scale_gimbal(gimbal_raw, limits)  # (3, 2)
    prev_gimbal = _scale_gimbal(prev_gimbal_norm, limits)
    filtered_gimbal = cfg.lowpass_alpha * gimbal + (1.0 - cfg.lowpass_alpha) * prev_gimbal
    gimbal_delta = jnp.clip(
        filtered_gimbal - prev_gimbal,
        -cfg.max_gimbal_delta_rad,
        cfg.max_gimbal_delta_rad,
    )
    max_vec = jnp.array(
        [limits.gimbal_alpha_max_rad, limits.gimbal_beta_max_rad],
        dtype=gimbal.dtype,
    )
    safe_gimbal = jnp.clip(prev_gimbal + gimbal_delta, -max_vec, max_vec)
    filtered_gimbal_norm = _unscale_gimbal(safe_gimbal, limits)

    filtered_norm = jnp.concatenate([filtered_throttle_norm, filtered_gimbal_norm])

    raw_clip = jnp.any(jnp.abs(raw_action.reshape(-1)) > 1.0)
    rate_clip = jnp.any(jnp.abs(throttle_delta) >= cfg.max_throttle_delta - 1e-9) | jnp.any(
        jnp.abs(gimbal_delta) >= cfg.max_gimbal_delta_rad - 1e-9
    )
    saturation = jnp.any(jnp.abs(filtered_norm) > 0.98)
    safety_state = jnp.array([raw_clip, rate_clip, saturation], dtype=jnp.float32)
    return filtered_norm, safe_throttle, safe_gimbal, safety_state
