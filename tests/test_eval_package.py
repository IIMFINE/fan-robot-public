from __future__ import annotations

from importlib import util
from importlib.metadata import entry_points
from pathlib import Path

import fan_robot_rl_train
from fan_robot_rl_eval.visualization.live_eval import _load_index_html


def test_eval_entry_points_use_eval_package() -> None:
    expected = {
        "fan-robot-eval": "fan_robot_rl_eval.cli.eval_policy:main",
        "fan-robot-eval-sim": "fan_robot_rl_eval.cli.eval_sim:main",
        "fan-robot-replay": "fan_robot_rl_eval.cli.replay_rollout:main",
    }
    installed = {entry.name: entry.value for entry in entry_points(group="console_scripts")}

    assert {name: installed[name] for name in expected} == expected


def test_eval_sources_are_not_exposed_from_core_package() -> None:
    assert util.find_spec("fan_robot_rl") is None
    assert util.find_spec("fan_robot_rl_train.cli.eval_policy") is None
    assert util.find_spec("fan_robot_rl_train.cli.eval_sim") is None
    assert util.find_spec("fan_robot_rl_train.cli.replay_rollout") is None

    core_package = Path(fan_robot_rl_train.__file__).parent
    assert not list((core_package / "logging").glob("*.py"))
    assert not list((core_package / "visualization").rglob("*.py"))


def test_live_eval_template_loads_from_eval_package() -> None:
    html = _load_index_html()

    assert b"fan-robot live eval" in html
