# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Heat input, WPS file and qualified range (EN 1011-1, ISO 15609-1, ISO 15614-1)."""

from __future__ import annotations

import copy
import json
import math

import pytest

from enfield_core.welding import (
    EXAMPLE_PROCEDURE_PATH,
    Qualification,
    Range,
    heat_input_kj_per_mm,
    load_welding_procedure,
    qualified_heat_input_range,
    thermal_efficiency,
)

EXAMPLE = json.loads(EXAMPLE_PROCEDURE_PATH.read_text(encoding="utf-8"))


def test_heat_input_is_k_times_voltage_times_current_over_speed():
    # 0.8 * 22 V * 120 A / 50 mm/s = 42.24 J/mm
    assert heat_input_kj_per_mm(0.8, 22.0, 120.0, 50.0) == pytest.approx(0.04224)


@pytest.mark.parametrize("speed", [0.0, -5.0, math.nan, math.inf])
def test_heat_input_needs_a_real_travel_speed(speed: float):
    with pytest.raises(ValueError):
        heat_input_kj_per_mm(0.8, 22.0, 120.0, speed)


def test_thermal_efficiency_comes_from_the_process_file():
    assert thermal_efficiency("135") == 0.8
    assert thermal_efficiency("141") == 0.6
    with pytest.raises(ValueError, match="999"):
        thermal_efficiency("999")


def test_range_includes_its_limits():
    r = Range(1.0, 2.0)
    assert r.contains(1.0) and r.contains(2.0)
    assert not r.contains(0.999) and not r.contains(2.001)
    assert not r.contains(math.nan)


def test_example_file_loads_into_typed_ranges():
    wps = load_welding_procedure(EXAMPLE_PROCEDURE_PATH)
    assert wps.wps_id == "EXAMPLE-WPS-01"
    assert wps.process == "135"
    assert wps.current_a == Range(110.0, 130.0)
    assert wps.heat_input_kj_per_mm == Range(0.03, 0.06)
    assert wps.qualification is None
    assert "Not a qualified procedure" in wps.status


@pytest.mark.parametrize("change", [
    {"process": "999"},
    {"current_a": [130.0, 110.0]},
    {"current_a": [110.0]},
    {"voltage_v": [21.0, "23"]},
    {"voltage_v": [21.0, math.nan]},
    {"travel_speed_mm_s": [0.0, 50.0]},
    {"travel_speed_mm_s": None},
    {"surprise": 1},
])
def test_a_faulty_file_is_refused(change: dict):
    data = copy.deepcopy(EXAMPLE)
    data.update(change)
    with pytest.raises(ValueError):
        load_welding_procedure(data)


@pytest.mark.parametrize("field,value", [
    ("record_id", ""),
    ("level", 3),
    ("level", True),
    ("level", 2.0),
    ("test_heat_input_kj_per_mm", 0.0),
    ("test_heat_input_kj_per_mm", 10**400),
    ("impact_requirements", "yes"),
    ("hardness_requirements", None),
])
def test_a_faulty_qualification_is_refused(field: str, value: object):
    data = copy.deepcopy(EXAMPLE)
    data["qualification"] = {
        "record_id": "R1", "level": 2, "test_heat_input_kj_per_mm": 0.05,
        "impact_requirements": True, "hardness_requirements": True,
    }
    assert load_welding_procedure(data).qualification.level == 2
    data["qualification"][field] = value
    with pytest.raises(ValueError, match=rf"qualification\.{field}"):
        load_welding_procedure(data)


@pytest.mark.parametrize(
    "key", ["process", "current_a", "travel_speed_mm_s", "heat_input_kj_per_mm", "qualification"]
)
def test_a_missing_field_is_refused(key: str):
    data = copy.deepcopy(EXAMPLE)
    del data[key]
    with pytest.raises(ValueError, match=key):
        load_welding_procedure(data)


def test_level_two_limits_depend_on_impact_and_hardness_requirements():
    both = Qualification("R1", 2, 0.05, impact_requirements=True, hardness_requirements=True)
    r = qualified_heat_input_range(both)
    assert (r.low, r.high) == (pytest.approx(0.0375), pytest.approx(0.0625))

    impact = Qualification("R1", 2, 0.05, impact_requirements=True, hardness_requirements=False)
    assert qualified_heat_input_range(impact).low == 0.0
    assert qualified_heat_input_range(impact).high == pytest.approx(0.0625)

    hardness = Qualification("R1", 2, 0.05, impact_requirements=False, hardness_requirements=True)
    assert qualified_heat_input_range(hardness).low == pytest.approx(0.0375)
    assert qualified_heat_input_range(hardness).high == math.inf


def test_level_one_upper_limit_is_the_test_piece():
    record = Qualification("R1", 1, 0.05, impact_requirements=False, hardness_requirements=False)
    r = qualified_heat_input_range(record)
    assert (r.low, r.high) == (0.0, 0.05)
