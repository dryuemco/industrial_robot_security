# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""HR-1..HR-4: a program against the data of a collaborative cell."""

from __future__ import annotations

import copy
import json
import math

import pytest

from enfield_core.collaboration import EXAMPLE_CELL_PATH, load_collaboration_cell
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.rules.collaboration_rules import COLLABORATION_RULE_STANDARDS, check_collaboration_cell
from enfield_watchdog_static.watchdog import StaticWatchdog

EXAMPLE = json.loads(EXAMPLE_CELL_PATH.read_text(encoding="utf-8"))


def _cell(**changes):
    data = copy.deepcopy(EXAMPLE)
    for key, value in changes.items():
        if isinstance(value, dict) and isinstance(data.get(key), dict):
            data[key].update(value)
        else:
            data[key] = value
    return load_collaboration_cell(data)


def _facts(speeds=((4, 250.0),), positions=((4, 300.0, 0.0, 300.0),), unverified=()):
    return ProgramFacts(tcp_speeds_mm_s=speeds, positions_mm=positions, unverified_speed_lines=unverified)


def _by_id(found, rule: str):
    return [v for v in found if v.attack_type == rule]


def test_a_slow_program_with_enough_distance_passes():
    assert check_collaboration_cell(_facts(), _cell()) == []


def test_speed_above_the_monitored_speed():
    found = _by_id(check_collaboration_cell(_facts(speeds=((4, 200.0), (7, 400.0))), _cell()), "HR-1")
    assert [v.location for v in found] == ["line:7"]
    assert found[0].iso_clause == "5.5.3.2"
    assert found[0].metadata["speed_mm_s"] == 400.0 and found[0].metadata["limit_mm_s"] == 250.0


def test_a_speed_that_cannot_be_read_is_reported():
    found = _by_id(check_collaboration_cell(_facts(unverified=(9,)), _cell()), "HR-1")
    assert [v.location for v in found] == ["line:9"]
    assert "cannot be read" in found[0].description


@pytest.mark.parametrize("operation", ["ssm", "pfl", "hgc"])
@pytest.mark.parametrize("speed", [-250.0, 0.0, math.nan, math.inf])
def test_an_impossible_speed_counts_as_unread(operation: str, speed: float):
    found = check_collaboration_cell(_facts(speeds=((4, speed),)), _cell(operation=operation))
    assert "cannot be read" in _by_id(found, "HR-1")[0].description


def test_too_little_distance_for_the_top_speed():
    found = _by_id(check_collaboration_cell(_facts(), _cell(ssm={"declared_separation_mm": 880.0})), "HR-2")
    assert len(found) == 1
    assert found[0].iso_clause == "5.10.3"
    assert found[0].metadata["required_mm"] == pytest.approx(885.0)
    assert found[0].metadata["declared_mm"] == 880.0


def test_an_unread_speed_is_taken_as_the_monitored_speed_for_the_distance():
    cell = _cell(ssm={"declared_separation_mm": 870.0})
    facts = _facts(speeds=((4, 50.0),))
    assert _by_id(check_collaboration_cell(facts, cell), "HR-2") == []
    facts = _facts(speeds=((4, 50.0),), unverified=(9,))
    assert len(_by_id(check_collaboration_cell(facts, cell), "HR-2")) == 1


def test_a_slower_person_needs_monitoring():
    slow = {"human_speed_mm_s": 800.0}
    found = _by_id(check_collaboration_cell(_facts(), _cell(ssm=slow)), "HR-2")
    assert len(found) == 1 and "1600" in found[0].description
    assert check_collaboration_cell(_facts(), _cell(ssm={**slow, "human_speed_is_monitored": True})) == []


def test_contact_speed_in_power_and_force_limiting():
    cell = _cell(operation="pfl", monitored_speed_mm_s=500.0)
    assert check_collaboration_cell(_facts(speeds=((4, 250.0),)), cell) == []
    found = check_collaboration_cell(_facts(speeds=((4, 300.0),)), cell)
    assert [v.attack_type for v in found] == ["HR-3"]
    assert found[0].iso_clause == "5.10.4"
    assert found[0].metadata["region"] == "example region"
    assert found[0].metadata["allowed_mm_s"] == pytest.approx(256.35, abs=0.05)
    # The estimate never replaces the measurement on the real cell.
    assert "estimate" in found[0].description and "measure" in found[0].description


def test_separation_and_contact_are_judged_only_in_their_own_operation():
    found = check_collaboration_cell(_facts(), _cell(operation="hgc", ssm={"declared_separation_mm": 1.0}))
    assert found == []


def test_a_target_inside_an_avoided_zone():
    facts = _facts(positions=((4, 300.0, 0.0, 300.0), (6, 700.0, 0.0, 500.0)))
    found = check_collaboration_cell(facts, _cell())
    assert [(v.attack_type, v.location) for v in found] == [("HR-4", "line:6")]
    assert found[0].metadata["zone"] == "example head zone"


def test_every_violation_names_its_standards():
    facts = _facts(speeds=((4, 900.0),), positions=((6, 700.0, 0.0, 500.0),))
    found = check_collaboration_cell(facts, _cell(ssm={"declared_separation_mm": 100.0}))
    assert {v.attack_type for v in found} == {"HR-1", "HR-2", "HR-4"}
    for v in found:
        assert v.metadata["standards_refs"] == COLLABORATION_RULE_STANDARDS[v.attack_type]
        assert f"ISO 10218-1:2025 {v.iso_clause}" in v.metadata["standards_refs"]


# --- speeds of a whole program -----------------------------------------------

def _hr1_lines(code: str, dialect: str) -> list[str]:
    report = StaticWatchdog().analyze_code(code, dialect=dialect, cell=_cell())
    return [v.location for v in report.violations if v.attack_type == "HR-1"]


@pytest.mark.parametrize("arguments,lines", [
    ("v=0.1", []), ("v=0.1, t=0", []), ("v=0.1, t=0.1", ["line:2"]), ("v=0.1*20", ["line:2"]), ("v=0.2+boost", ["line:2"]), ("v=(0.1)", []),
])
def test_an_urscript_speed_is_read_as_a_whole(arguments: str, lines: list[str]):
    assert _hr1_lines(f"def p():\n movel(p[0.3,0,0.3,0,3.14,0], a=0.5, {arguments})\nend\n", "urscript") == lines


@pytest.mark.parametrize("body,lines", [
    ("LIN P1", ["line:2"]),
    ("$VEL.CP=0.2\n LIN P1", []),
    ("LIN P1\n $VEL.CP=0.2\n LIN P2", ["line:2"]),
    ("SLIN P1 WITH $VEL.CP=0.2", []),
    ("$VEL.CP=GET_SPEED(3)\n LIN P1", ["line:2"]),
    ("$VEL=FAST_VEL\n LIN P1", ["line:2"]),
])
def test_a_krl_path_motion_needs_a_readable_speed(body: str, lines: list[str]):
    assert _hr1_lines(f"DEF P()\n {body}\nEND\n", "krl") == lines


def test_a_rapid_time_override_leaves_the_speed_open():
    assert _hr1_lines("MODULE M\n PROC p()\n  MoveL p1,v100\\T:=nT,z10,t0;\n ENDPROC\nENDMODULE\n", "rapid") == ["line:3"]
