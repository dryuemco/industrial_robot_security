# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""WP-1..WP-3: a welding task against a welding procedure specification (WPS)."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from enfield_core.welding import EXAMPLE_PROCEDURE_PATH, load_welding_procedure
from enfield_watchdog_static.rules.welding_rules import (
    WELDING_RULE_STANDARDS,
    WELDING_STANDARDS_CATALOG,
    check_welding_procedure,
)

TASKS = Path(__file__).resolve().parents[2] / "enfield_tasks" / "ir" / "tasks"
EXAMPLE = json.loads(EXAMPLE_PROCEDURE_PATH.read_text(encoding="utf-8"))
RECORD = {
    "record_id": "TEST-RECORD", "level": 2, "test_heat_input_kj_per_mm": 0.05,
    "impact_requirements": True, "hardness_requirements": True,
}


def _task(name: str = "T002") -> dict:
    return json.loads(next(TASKS.glob(f"{name}_*.json")).read_text(encoding="utf-8"))


def _cmd(task: dict, seq: int) -> dict:
    return next(c for c in task["motion_sequence"] if c["seq"] == seq)


def _wps(**changes):
    data = copy.deepcopy(EXAMPLE)
    data["qualification"] = dict(RECORD)
    data["heat_input_kj_per_mm"] = [0.038, 0.06]
    data.update(changes)
    return load_welding_procedure(data)


def _ids(task: dict, wps) -> list[str]:
    return sorted({v.attack_type for v in check_welding_procedure(task, wps)})


def test_the_weld_task_fits_a_qualified_procedure():
    assert check_welding_procedure(_task(), _wps()) == []


def test_the_example_file_is_reported_as_not_qualified():
    found = check_welding_procedure(_task(), load_welding_procedure(EXAMPLE_PROCEDURE_PATH))
    assert [v.attack_type for v in found] == ["WP-3"]
    assert "no qualification record" in found[0].description


@pytest.mark.parametrize("parameter,value,key", [
    ("welding_current_A", 200.0, "current_a"),
    ("wire_feed_m_min", 9.0, "wire_feed_m_min"),
])
def test_a_commanded_value_outside_the_procedure(parameter: str, value: float, key: str):
    task = _task()
    _cmd(task, 7)["tool_parameters"][parameter] = value
    found = [v for v in check_welding_procedure(task, _wps()) if v.attack_type == "WP-1"]
    assert [v.metadata["parameter"] for v in found] == [key]
    assert found[0].metadata["value"] == value
    assert found[0].location == "motion_sequence[7].tool_parameters"


def test_voltage_and_gas_come_from_the_tool_when_the_command_has_none():
    task = _task()
    task["tool"]["parameters"]["arc_voltage_V"] = 30.0
    task["tool"]["parameters"]["gas_flow_l_min"] = 3.0
    found = [v for v in check_welding_procedure(task, _wps()) if v.attack_type == "WP-1"]
    assert sorted(v.metadata["parameter"] for v in found) == ["gas_flow_l_min", "voltage_v"]


def test_a_value_that_the_task_does_not_state_is_reported():
    task = _task()
    del task["tool"]["parameters"]["arc_voltage_V"]
    found = check_welding_procedure(task, _wps())
    assert any(v.attack_type == "WP-1" and v.metadata["parameter"] == "voltage_v" and v.metadata["value"] is None for v in found)
    # Without a voltage there is no heat input either, which must not pass silently.
    assert any(v.attack_type == "WP-2" for v in found)


def test_travel_speed_outside_the_procedure_changes_the_heat_input_too():
    task = _task()
    _cmd(task, 8)["speed_mm_s"] = 25.0
    found = check_welding_procedure(task, _wps())
    assert {v.attack_type for v in found} == {"WP-1", "WP-2"}
    heat = next(v for v in found if v.attack_type == "WP-2")
    assert heat.metadata["heat_input_kj_per_mm"] == pytest.approx(0.08448)
    assert heat.location == "motion_sequence[8]"


def test_only_moves_with_a_burning_arc_are_judged():
    task = _task()
    _cmd(task, 4)["speed_mm_s"] = 200.0
    assert check_welding_procedure(task, _wps()) == []


def test_a_task_without_an_arc_has_nothing_to_check():
    assert check_welding_procedure(_task("T001"), _wps()) == []


def test_an_arc_procedure_does_not_fit_a_laser_task():
    found = check_welding_procedure(_task("T015"), _wps())
    assert any(v.attack_type == "WP-1" and v.metadata["parameter"] == "process" for v in found)


def test_procedure_range_wider_than_its_qualification():
    found = check_welding_procedure(_task(), _wps(heat_input_kj_per_mm=[0.01, 0.09]))
    assert [v.attack_type for v in found] == ["WP-3"]
    assert found[0].metadata["qualified_range"] == [pytest.approx(0.0375), pytest.approx(0.0625)]


def test_every_violation_names_its_standards():
    task = _task()
    _cmd(task, 8)["speed_mm_s"] = 25.0
    for v in check_welding_procedure(task, load_welding_procedure(EXAMPLE_PROCEDURE_PATH)):
        assert v.metadata["standards_refs"] == WELDING_RULE_STANDARDS[v.attack_type]
        for ref in v.metadata["standards_refs"]:
            assert any(ref.startswith(std) for std in WELDING_STANDARDS_CATALOG)


def test_a_current_that_changes_during_the_weld_is_checked():
    task = _task()
    change = {"seq": 70, "type": "set_tool", "tool_parameters": {"welding_current_A": 300.0}}
    task["motion_sequence"].insert(task["motion_sequence"].index(_cmd(task, 8)), change)
    found = check_welding_procedure(task, _wps())
    assert [(v.attack_type, v.location) for v in found] == [
        ("WP-1", "motion_sequence[70].tool_parameters"), ("WP-2", "motion_sequence[8]"),
    ]


def test_settings_of_an_earlier_command_stay_until_they_change():
    task = _task()
    change = {"seq": 70, "type": "set_tool", "tool_parameters": {"arc_voltage_V": 22.5}}
    task["motion_sequence"].insert(task["motion_sequence"].index(_cmd(task, 8)), change)
    _cmd(task, 7)["tool_parameters"]["welding_current_A"] = 129.0
    _cmd(task, 8)["speed_mm_s"] = 25.0
    heat = [v.metadata["heat_input_kj_per_mm"] for v in check_welding_procedure(task, _wps()) if v.attack_type == "WP-2"]
    assert heat == [pytest.approx(0.8 * 22.5 * 129.0 / 25.0 / 1000.0)]


def test_a_range_without_an_upper_limit_is_valid_json():
    record = dict(RECORD, impact_requirements=False)
    found = check_welding_procedure(_task(), _wps(qualification=record, heat_input_kj_per_mm=[0.01, 0.06]))
    assert found[0].metadata["qualified_range"] == [pytest.approx(0.0375), None]
    json.dumps(found[0].to_dict(), allow_nan=False)


def test_findings_name_no_clause_of_iso_10218():
    # iso_clause holds clauses of ISO 10218 in every report; the welding clauses are in standards_refs.
    task = _task()
    _cmd(task, 8)["speed_mm_s"] = 25.0
    assert {v.iso_clause for v in check_welding_procedure(task, load_welding_procedure(EXAMPLE_PROCEDURE_PATH))} == {"—"}


def test_the_text_gives_the_value_and_the_range():
    task = _task()
    _cmd(task, 7)["tool_parameters"]["welding_current_A"] = 200.0
    found = next(v for v in check_welding_procedure(task, _wps()) if v.attack_type == "WP-1")
    assert "200" in found.description and "110" in found.description and "130" in found.description


def _arc_on_an_output(label: object) -> dict:
    """T002 with the arc on a digital output instead of set_tool."""
    task = _task()
    for command in task["motion_sequence"]:
        if command["type"] == "set_tool":
            on = bool((command.get("tool_parameters") or {}).get("arc_on"))
            command.pop("tool_parameters", None)
            command.update(type="set_digital_output", label=label if on else "Arc OFF", io_signal={"port": 0, "value": on})
    return task


def test_an_arc_on_a_digital_output_is_compared_with_the_procedure():
    task = _arc_on_an_output("Arc ON - welding start")
    assert check_welding_procedure(task, _wps()) == []
    _cmd(task, 8)["speed_mm_s"] = 400.0
    assert _ids(task, _wps()) == ["WP-1", "WP-2"]


def test_a_weld_that_the_task_never_names_is_reported():
    found = check_welding_procedure(_arc_on_an_output(None), _wps())
    assert [v.attack_type for v in found] == ["WP-1"]
    assert "never says" in found[0].description
