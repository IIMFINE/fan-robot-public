from __future__ import annotations

from dataclasses import fields, is_dataclass
from typing import Any, TypeVar

from fan_robot_rl_train.aero.model import AeroConfig
from fan_robot_rl_train.envs.jax_env import EnvConfig, EnvParams, RewardConfig
from fan_robot_rl_train.policies.ppo import PPOConfig
from fan_robot_rl_train.safety.action import ActionLimits, SafetyConfig

T = TypeVar("T")


def dataclass_from_dict(cls: type[T], data: dict[str, Any]) -> T:
    kwargs: dict[str, Any] = {}
    for field in fields(cls):
        if field.name not in data:
            continue
        value = data[field.name]
        field_type = field.type
        current_default = getattr(cls(), field.name)
        if is_dataclass(current_default) and isinstance(value, dict):
            kwargs[field.name] = dataclass_from_dict(type(current_default), value)
        elif isinstance(current_default, tuple) and isinstance(value, list):
            kwargs[field.name] = tuple(value)
        else:
            kwargs[field.name] = value
    return cls(**kwargs)


def env_params_from_config(config: dict[str, Any]) -> EnvParams:
    env_data = dict(config.get("env", {}))
    if "reward" in env_data:
        env_data["reward"] = dataclass_from_dict(RewardConfig, env_data["reward"])
    return EnvParams(
        env=dataclass_from_dict(EnvConfig, env_data),
        aero=dataclass_from_dict(AeroConfig, config.get("aero", {})),
        limits=dataclass_from_dict(ActionLimits, config.get("limits", {})),
        safety=dataclass_from_dict(SafetyConfig, config.get("safety", {})),
    )


def ppo_config_from_config(config: dict[str, Any]) -> PPOConfig:
    return dataclass_from_dict(PPOConfig, config.get("ppo", {}))
