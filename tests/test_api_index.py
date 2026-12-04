"""The generated API index must stay in sync with the package source.

``API_INDEX.generated.md`` is produced by ``scripts/gen_api_index.py`` from the
AST, so these checks make signature/default drift a test failure instead of a
hand-maintained documentation task.
"""

from __future__ import annotations

from pathlib import Path

from ros2_robot_interface import api_index

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_generated_index_is_current():
    ok, message = api_index.check_api_index(PACKAGE_ROOT)
    assert ok, message


def test_generated_index_is_deterministic():
    first = api_index.render_api_index(PACKAGE_ROOT)
    second = api_index.render_api_index(PACKAGE_ROOT)
    assert first == second
    # Core surface must be present; guards against a silently empty render.
    assert "send_fsm_command" in first
    assert "ROS2RobotInterfaceConfig" in first
    assert "`discovery_timeout`" in first


def test_cli_check_mode_exits_zero():
    assert api_index.check_api_index(PACKAGE_ROOT)[0] is True
    assert api_index.main(["--check"]) == 0
