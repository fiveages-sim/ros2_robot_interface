"""Executable contract for ``API_REFERENCE.md`` / ``README.md`` claims.

The hand-written reference is only useful while it stays true to the code. These
tests fail when a documented public method, FSM code, or example path stops
existing, so the prose cannot silently rot (and does not need human re-audits).

They import the package, so they need a sourced ROS workspace. Without one the
module skips instead of failing, matching the other integration-ish tests.
"""

from __future__ import annotations

import ast
import inspect
import re
from pathlib import Path

import pytest

pytest.importorskip(
    "arms_ros2_control_msgs.msg", reason="needs a sourced ROS 2 workspace"
)

from ros2_robot_interface import (  # noqa: E402
    FSM_COMPLIANCE,
    FSM_HOLD,
    FSM_HOME,
    FSM_MOVEJ,
    FSM_OCS2,
    ROS2RobotInterface,
    ROS2RobotInterfaceConfig,
)
from ros2_robot_interface.handler import (  # noqa: E402
    ArmHandler,
    GripperHandler,
    HandTactileHandler,
)

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
API_REFERENCE = PACKAGE_ROOT / "API_REFERENCE.md"
README = PACKAGE_ROOT / "README.md"
README_CN = PACKAGE_ROOT / "README_CN.md"


def _read(path: Path) -> str:
    assert path.is_file(), f"documented file missing: {path.name}"
    return path.read_text(encoding="utf-8", errors="replace")


def _api_reference() -> str:
    return re.sub(r"(left|right)\((?:right|left)\)", r"\1", _read(API_REFERENCE))


def _interface():
    return ROS2RobotInterface(ROS2RobotInterfaceConfig())


def _documented_names() -> set[str]:
    text = _api_reference()
    names: set[str] = set()
    for match in re.finditer(r"^#### `([^`]+)`", text, re.M):
        heading = match.group(1)
        name = heading.split(".")[-1].split("(")[0].strip() if "_handler." in heading else heading.split("(")[0].strip()
        if name and "(" not in name:
            names.add(name)
    for match in re.finditer(r"\binterface\.([A-Za-z_][A-Za-z0-9_]*)", text):
        names.add(match.group(1))
    return names


def test_every_documented_method_exists():
    """Every `#### `name(...)`` heading and `interface.name` resolves in code."""
    candidates = [_interface(), ArmHandler, GripperHandler, HandTactileHandler]
    unknown = [
        name
        for name in sorted(_documented_names())
        if not any(hasattr(candidate, name) for candidate in candidates)
    ]
    assert not unknown, (
        "API_REFERENCE.md documents members that no longer exist: "
        f"{unknown}. Update the code or regenerate/trim the reference."
    )


def test_documented_fsm_codes_match_constants():
    """The FSM table in API_REFERENCE must match constants.py."""
    text = _read(API_REFERENCE)
    section = text.split("#### `get_fsm_state()", 1)
    assert len(section) == 2, "API_REFERENCE lost its get_fsm_state() section"
    codes = dict(re.findall(r"^- `(\d+)`: (\w+)$", section[1].split("---", 1)[0], re.M))
    assert codes == {
        "1": "HOME",
        "2": "HOLD",
        "3": "OCS2",
        "4": "MOVEJ",
        "5": "COMPLIANCE",
    }
    assert (FSM_HOME, FSM_HOLD, FSM_OCS2, FSM_MOVEJ, FSM_COMPLIANCE) == (1, 2, 3, 4, 5)


@pytest.mark.parametrize("path", [_read(API_REFERENCE), _read(README), _read(README_CN)])
def test_documented_examples_exist(path: str):
    """Backticked `examples/...` paths in the docs must exist on disk."""
    referenced = set(re.findall(r"`(examples/[^`]+\.py)`", path))
    missing = [rel for rel in sorted(referenced) if not (PACKAGE_ROOT / rel).is_file()]
    assert not missing, f"docs reference missing example scripts: {missing}"


def test_documented_config_knobs_exist():
    """`config.<field>` mentions in API_REFERENCE resolve on the config dataclass."""
    text = _read(API_REFERENCE)
    fields = set(re.findall(r"config\.([a-z_][a-z0-9_]*)", text))
    config = ROS2RobotInterfaceConfig()
    unknown = [field for field in sorted(fields) if not hasattr(config, field)]
    assert not unknown, f"API_REFERENCE documents unknown config fields: {unknown}"


def _split_params(text: str) -> list[str]:
    """Split a Python parameter list on top-level commas."""
    parts: list[str] = []
    depth = 0
    current = ""
    for char in text:
        if char in "([{":
            depth += 1
        elif char in ")]}":
            depth -= 1
        if char == "," and depth == 0:
            parts.append(current.strip())
            current = ""
        else:
            current += char
    if current.strip():
        parts.append(current.strip())
    return parts


_LITERAL_DEFAULTS = re.compile(r"^(?:\*{1,2})?([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.+)$")


def _documented_defaults() -> list[tuple[str, str, str]]:
    """(callable name, parameter, literal default text) from `#### `name(...)`` headings."""
    rows: list[tuple[str, str, str]] = []
    for match in re.finditer(r"^#### `([^`]+)`", _api_reference(), re.M):
        heading = match.group(1)
        if "..." in heading or "(" not in heading:
            continue
        name = heading.split("(")[0].strip()
        if "_handler." in name:
            name = name.split(".")[-1]
        params = heading[heading.index("(") + 1 : heading.rindex(")")]
        if "..." in params:
            continue
        for part in _split_params(params):
            default_match = _LITERAL_DEFAULTS.match(part)
            if not default_match:
                continue
            rows.append((name, default_match.group(1), default_match.group(2).strip()))
    return rows


def _callable_for(name: str):
    candidates = [_interface(), ArmHandler, GripperHandler, HandTactileHandler]
    for candidate in candidates:
        member = getattr(candidate, name, None)
        if callable(member):
            try:
                return inspect.unwrap(member)
            except Exception:  # pragma: no cover - exotic descriptors
                return member
    return None


def test_documented_signature_defaults_match_code():
    """`#### `method(k=literal)`` headings must match the real default value."""
    mismatches = []
    for name, param, literal in _documented_defaults():
        target = _callable_for(name)
        if target is None:
            continue
        parameters = inspect.signature(target).parameters
        if param not in parameters:
            continue
        actual = parameters[param].default
        try:
            documented = ast.literal_eval(literal)
        except (ValueError, SyntaxError):
            continue
        if documented != actual:
            mismatches.append(
                f"{name}({param}=...) documents {documented!r}, code default {actual!r}"
            )
    assert not mismatches, "API_REFERENCE signature defaults drifted:\n" + "\n".join(mismatches)
