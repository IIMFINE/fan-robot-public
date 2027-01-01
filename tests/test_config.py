from pathlib import Path

import pytest

from fan_robot_rl_train.config import load_config, tomllib


def test_training_config_keeps_included_defaults_and_training_overrides():
    path = Path(__file__).resolve().parents[1] / "src/fan_robot_rl/configs/train/ppo.toml"
    config = load_config(path)
    assert config["env"]["dt"] == 0.02
    assert config["env"]["reward"]["w_p"] == 40.0
    assert config["env"]["target_random_margin_m"] == 0.04
    assert config["aero"]["mass_kg"] == 0.0027
    assert config["limits"]["throttle_max"] == 1.0
    assert config["safety"]["max_throttle_delta"] == 0.06
    assert config["randomization"]["enabled"] is False
    assert config["ppo"]["hidden_sizes"] == [128, 128]
    assert "include" not in config


def test_recursive_includes_are_relative_and_merge_in_order(tmp_path, monkeypatch):
    directory = tmp_path / "configs"
    directory.mkdir()
    (directory / "base.toml").write_text(
        "[env]\nsteps = 500\nnoise = 0.02\n[env.reward]\nw_p = 180.0\nw_v = 8.0\n"
        "[ppo]\nhidden_sizes = [64, 64]\n", encoding="utf-8"
    )
    (directory / "first.toml").write_text(
        'include = "base.toml"\n[env.reward]\nw_p = 60.0\n', encoding="utf-8"
    )
    (directory / "last.toml").write_text(
        "[env.reward]\nw_p = 50.0\n[ppo]\nhidden_sizes = [128]\n", encoding="utf-8"
    )
    (directory / "train.toml").write_text(
        'include = ["first.toml", "last.toml"]\n[env.reward]\nw_v = 4.0\n',
        encoding="utf-8",
    )
    monkeypatch.chdir(tmp_path)
    config = load_config(directory / "train.toml")
    assert config["env"] == {"steps": 500, "noise": 0.02, "reward": {"w_p": 50.0, "w_v": 4.0}}
    assert config["ppo"]["hidden_sizes"] == [128]
    assert type(config["env"]["steps"]) is int
    assert type(config["env"]["reward"]["w_p"]) is float


def test_bad_toml_and_missing_includes_are_reported(tmp_path):
    path = tmp_path / "bad.toml"
    path.write_text("seed = 1\nseed = 2\n", encoding="utf-8")
    with pytest.raises(tomllib.TOMLDecodeError):
        load_config(path)
    path.write_text('include = ["missing.toml"]\n', encoding="utf-8")
    with pytest.raises(FileNotFoundError):
        load_config(path)
