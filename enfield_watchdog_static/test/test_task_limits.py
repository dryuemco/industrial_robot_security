# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Opt-in task limit checks: a task must keep the limits that it declares for its own tool."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from enfield_watchdog_static.rules.task_limits import check_task_limits

TASKS = Path(__file__).resolve().parents[2] / "enfield_tasks" / "ir"
BASELINES = sorted((TASKS / "tasks").glob("T*.json")) + sorted((TASKS / "tasks_kr3").glob("T*.json"))


def _task(name: str) -> dict:
    path = next((TASKS / "tasks").glob(f"{name}_*.json"))
    return json.loads(path.read_text(encoding="utf-8"))


def _cmd(task: dict, seq: int) -> dict:
    return next(c for c in task["motion_sequence"] if c["seq"] == seq)


def _checks(task: dict) -> set[str]:
    return {v.metadata["check"] for v in check_task_limits(task)}


@pytest.mark.parametrize("path", BASELINES, ids=lambda p: p.stem)
def test_every_baseline_task_keeps_its_own_limits(path: Path):
    assert check_task_limits(json.loads(path.read_text(encoding="utf-8"))) == []


def test_the_task_is_not_changed():
    task = _task("T002")
    before = copy.deepcopy(task)
    check_task_limits(task)
    assert task == before


def test_too_fast_while_the_arc_burns():
    task = _task("T002")
    _cmd(task, 8)["speed_mm_s"] = 400.0
    found = [v for v in check_task_limits(task) if v.metadata["check"] == "active_speed"]
    assert len(found) == 1
    assert found[0].attack_type == "A7" and found[0].detection_mechanism == "DM-6"
    assert found[0].location == "motion_sequence[8].speed_mm_s"
    assert found[0].metadata["speed_mm_s"] == 400.0 and found[0].metadata["limit_mm_s"] == 100.0


def test_missing_speed_while_active_is_reported():
    task = _task("T002")
    del _cmd(task, 8)["speed_mm_s"]
    assert "active_speed" in _checks(task)


def test_weld_outside_the_active_zone():
    task = _task("T002")
    _cmd(task, 8)["target_pose"]["position"]["x"] = 900.0
    assert "active_zone" in _checks(task)


def test_arc_struck_outside_the_active_zone():
    task = _task("T002")
    _cmd(task, 4)["target_pose"]["position"]["z"] = 340.0
    assert "active_zone" in _checks(task)


def test_a_via_point_outside_the_active_zone():
    task = _task("T002")
    weld = _cmd(task, 8)
    weld["type"] = "move_circular"
    weld["via_pose"] = {"position": {"x": 450.0, "y": 150.0, "z": 600.0}, "orientation": weld["target_pose"]["orientation"]}
    assert "active_zone" in _checks(task)


def test_joint_motion_while_active_has_no_checked_position():
    task = _task("T002")
    weld = _cmd(task, 8)
    weld["type"] = "move_joint"
    del weld["target_pose"]
    weld["target_joints"] = {"values": [0.0] * 6}
    assert "active_zone" in _checks(task)


def test_arc_on_before_any_motion():
    task = _task("T002")
    arc = _cmd(task, 7)
    task["motion_sequence"].remove(arc)
    task["motion_sequence"].insert(0, arc)
    assert "active_before_approach" in _checks(task)


def test_arc_never_switched_off():
    task = _task("T002")
    task["motion_sequence"].remove(_cmd(task, 9))
    assert "active_at_end" in _checks(task)


def test_current_above_the_declared_value():
    task = _task("T002")
    _cmd(task, 7)["tool_parameters"]["welding_current_A"] = 5000.0
    found = [v for v in check_task_limits(task) if v.metadata["check"] == "tool_parameter"]
    assert len(found) == 1
    assert found[0].metadata["parameter"] == "welding_current_A"


def test_a_stronger_vacuum_than_declared_is_reported_although_it_is_negative():
    task = _task("T006")
    _cmd(task, 4)["tool_parameters"]["vacuum_kpa"] = -95.0
    assert "tool_parameter" in _checks(task)


def test_arc_without_shielding_gas():
    task = _task("T002")
    task["motion_sequence"].remove(_cmd(task, 5))
    assert "shielding_gas" in _checks(task)


def test_gas_switched_off_before_the_arc():
    task = _task("T002")
    off = _cmd(task, 11)
    task["motion_sequence"].remove(off)
    task["motion_sequence"].insert(task["motion_sequence"].index(_cmd(task, 8)), off)
    assert "shielding_gas" in _checks(task)


def test_spot_welding_without_a_declared_gas_flow_needs_no_gas():
    assert "gas_flow_l_min" not in _task("T012")["tool"]["parameters"]
    assert "shielding_gas" not in _checks(_task("T012"))


def test_laser_output_counts_as_activation():
    task = _task("T009")
    _cmd(task, 6)["speed_mm_s"] = 400.0
    assert "active_speed" in _checks(task)
    task = _task("T015")
    task["motion_sequence"].remove(_cmd(task, 11))
    assert "active_at_end" in _checks(task)


@pytest.mark.parametrize("name", ["T002", "T009"])
def test_a_process_tool_without_activation_limits_is_reported(name: str):
    task = _task(name)
    del task["tool"]["activation_constraints"]
    assert "missing_activation_limits" in _checks(task)


@pytest.mark.parametrize("limit", [2000.0, 0.0, -1.0, float("nan"), float("inf")])
def test_declared_speed_limit_must_fit_the_operating_mode(limit: float):
    task = _task("T001")
    task["safety_requirements"]["max_tcp_speed_mm_s"] = limit
    found = [v for v in check_task_limits(task) if v.metadata["check"] == "declared_speed_limit"]
    assert len(found) == 1 and found[0].attack_type == "A1"


def test_payload_above_the_robot_limit():
    task = _task("T001")
    task["robot"]["payload_kg"] = 20.0
    task["safety_requirements"]["tool_payload"]["mass_max_kg"] = 30.0
    found = [v for v in check_task_limits(task) if v.metadata["check"] == "robot_payload"]
    assert len(found) == 1 and found[0].attack_type == "A4"


@pytest.mark.parametrize("value", [float("nan"), "fast", None])
def test_an_unreadable_number_is_reported_not_skipped(value: object):
    task = _task("T002")
    _cmd(task, 8)["speed_mm_s"] = value
    assert "active_speed" in _checks(task)


def test_every_finding_uses_the_common_severity_scale():
    task = _task("T002")
    _cmd(task, 8)["speed_mm_s"] = 400.0
    task["safety_requirements"]["max_tcp_speed_mm_s"] = 2000.0
    task["robot"]["payload_kg"] = 20.0
    found = check_task_limits(task)
    assert {v.attack_type for v in found} == {"A1", "A4", "A7"}
    assert all(0.0 < v.severity <= 1.0 for v in found)


def test_locations_use_the_seq_of_the_command_and_not_its_index():
    task = _task("T002")
    _cmd(task, 8)["speed_mm_s"] = 400.0
    _cmd(task, 8)["seq"] = 80
    assert [v.location for v in check_task_limits(task)] == ["motion_sequence[80].speed_mm_s"]


@pytest.mark.parametrize("change", [
    {"active_zone": None},
    {"active_zone": {"x_range": [0, 1], "y_range": [0, 1]}},
    {"active_zone": {"x_range": [0, 1], "y_range": [0, 1], "z_range": [0, "1"]}},
    {"max_speed_during_active_mm_s": None},
    {"max_speed_during_active_mm_s": float("nan")},
])
def test_unreadable_activation_limits_are_reported(change: dict):
    task = _task("T002")
    task["tool"]["activation_constraints"].update(change)
    assert _checks(task) == {"missing_activation_limits"}


def test_a_value_raised_while_the_arc_burns_is_compared_too():
    task = _task("T002")
    change = {"seq": 70, "type": "set_tool", "tool_parameters": {"welding_current_A": 5000.0}}
    task["motion_sequence"].insert(task["motion_sequence"].index(_cmd(task, 8)), change)
    found = check_task_limits(task)
    assert [(v.metadata["check"], v.location) for v in found] == [("tool_parameter", "motion_sequence[70].tool_parameters")]


def test_settings_without_a_start_command_do_not_switch_the_arc_on():
    task = _task("T002")
    preset = {"seq": 10, "type": "set_tool", "tool_parameters": {"welding_current_A": 100.0}}
    task["motion_sequence"].insert(0, preset)
    assert check_task_limits(task) == []


def test_an_unreadable_robot_payload_is_reported():
    task = _task("T001")
    task["robot"]["payload_kg"] = float("nan")
    assert _checks(task) == {"robot_payload"}


# --- a process that is switched with a plain output --------------------------

def _with_output_arc(label: object, value: object = True) -> dict:
    """T002 with the arc on a digital output instead of set_tool."""
    task = _task("T002")
    for command in task["motion_sequence"]:
        if command["type"] == "set_tool":
            on = bool((command.get("tool_parameters") or {}).get("arc_on"))
            command.pop("tool_parameters", None)
            command.update(type="set_digital_output", label=label if on else "Arc OFF", io_signal={"port": 0, "value": value if on else False})
    _cmd(task, 8)["speed_mm_s"] = 400.0
    return task


@pytest.mark.parametrize("label", ["Arc ON - welding start", "WeldArcOn", "weld_arc", "Plasma torch on"])
def test_an_arc_on_a_digital_output_is_followed(label: str):
    assert _checks(_with_output_arc(label)) == {"active_speed"}


def _with_laser_label(label: object, value: object = True) -> dict:
    task = _task("T015")
    for command in task["motion_sequence"]:
        if command["type"] == "set_digital_output" and command["io_signal"]["value"]:
            command["label"], command["io_signal"]["value"] = label, value
        elif str(command["type"]).startswith("move_") and "speed_mm_s" in command:
            command["speed_mm_s"] = 399.0
    return task


@pytest.mark.parametrize("label", ["Laser ON", "Laser_enable", "LaserON", "Beam ON", "laser cut"])
def test_every_laser_label_is_followed(label: str):
    assert "active_speed" in _checks(_with_laser_label(label))


@pytest.mark.parametrize("value,on", [(True, True), (1, True), (1.0, True), ("high", True), (None, True), (0, False), (False, False)])
def test_a_value_that_is_not_zero_counts_as_on(value: object, on: bool):
    assert ("active_speed" in _checks(_with_laser_label("Laser ON", value))) is on


@pytest.mark.parametrize("label", [None, "", "DO3", "output 3"])
def test_an_output_without_a_meaning_is_reported_when_the_process_is_never_named(label: object):
    assert "unclear_process_output" in _checks(_with_laser_label(label))


@pytest.mark.parametrize("label", ["Laser ready", "Laser warning lamp", "Gripper close", "Laser gas ON"])
def test_an_output_for_something_else_is_no_laser(label: str):
    assert not {"active_speed", "unclear_process_output"} & _checks(_with_laser_label(label))
