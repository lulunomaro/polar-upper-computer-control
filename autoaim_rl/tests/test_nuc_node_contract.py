"""The robot node's message usage is checked against the real ``.msg`` definitions.

The node cannot be imported here (no rclpy, no ROS), so its *fields* are what can be verified -- and they
are the part that costs a trip when they are wrong: ROS 2 Python lets you assign an attribute a message
does not have, silently drops it on the wire, and the robot receives defaults.  ``sentry_msgs`` lives in
the sibling clone (``sentry-rmcs/ros2_ws/src/sentry_msgs/msg``), so this parses the definitions and the
node's assignments and compares them field by field.

Skipped when that clone is not present, so the suite still runs in a stripped checkout.
"""

from __future__ import annotations

from pathlib import Path
import re
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

MSGS = ROOT.parent / "sentry-rmcs" / "ros2_ws" / "src" / "sentry_msgs" / "msg"
NODE = ROOT / "nuc_bringup" / "rl_autoaim_node_twin.py"
CONFIG = ROOT / "configs" / "deployment.yaml"


def _fields(name: str) -> set[str]:
    """Field names of one .msg: strips comments, blanks and the ``TYPE NAME = 1`` constants."""

    out = set()
    for line in (MSGS / f"{name}.msg").read_text(encoding="utf8").splitlines():
        line = line.split("#", 1)[0].strip()
        if not line or "=" in line.split()[-1:][0] and line.rsplit(" ", 1)[-1].startswith("="):
            continue
        parts = line.split()
        if len(parts) >= 2 and "=" not in parts:
            out.add(parts[1])
    return out


def _assigned_fields(source: str, variable: str) -> set[str]:
    return set(re.findall(rf"{variable}\.(\w+)\s*=", source))


@pytest.mark.skipif(not MSGS.exists(), reason="sentry_msgs definitions not in this checkout")
def test_every_field_the_node_sets_exists_in_the_message_definition():
    source = NODE.read_text(encoding="utf8")
    command_fields = _fields("SentryCommand")
    state_fields = _fields("GimbalState")
    assert command_fields and state_fields
    for field in sorted(_assigned_fields(source, "msg")):
        assert field in command_fields, f"node sets SentryCommand.{field}, which does not exist"
    for field in sorted(set(re.findall(r"float\(msg\.(\w+)\)", source))
                        | set(re.findall(r"bool\(msg\.(\w+)\)", source))):
        assert field in state_fields, f"node reads GimbalState.{field}, which does not exist"


def test_the_node_takes_its_topics_from_the_config_not_from_strings():
    source = NODE.read_text(encoding="utf8")
    assert 'load_config("deployment")' in source
    assert 'topics["gimbal_state"]' in source and 'topics["command"]' in source
    assert 'topics["njust_geometry"]' in source
    # the geometry topic is declared in the config, not invented at the call site
    assert "njust_geometry" in CONFIG.read_text(encoding="utf8")


def test_the_node_wraps_the_tested_logic_instead_of_reimplementing_it():
    """The timing rules, the geometry contract and the actor live in modules with tests."""

    source = NODE.read_text(encoding="utf8")
    for module in ("deployment.autoaim_loop", "deployment.njust_frame", "deployment.pnp_bridge",
                   "deployment.shadow_mode"):
        assert module in source, module
    # nothing in the node computes a reference itself: it publishes what the loop returned
    assert "command.yaw_ref" in source and "command.pitch_ref" in source
    assert "loop.tick(" in source


def test_the_stop_file_and_shadow_mode_are_both_wired():
    source = NODE.read_text(encoding="utf8")
    assert "os.path.exists(self.stop_file)" in source and "self.loop.halt()" in source
    assert "--shadow" in source and "ShadowLogger" in source
