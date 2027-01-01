# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Separation distance and contact speed (ISO 10218-2:2025 Annexes L and M, ISO 13855:2024)."""

from __future__ import annotations

import copy
import json
import math

import pytest

from enfield_core.collaboration import (
    EXAMPLE_CELL_PATH,
    allowed_contact_speed_mm_s,
    effective_robot_mass_kg,
    load_collaboration_cell,
    protective_separation_distance_mm,
    reduced_mass_kg,
)

EXAMPLE = json.loads(EXAMPLE_CELL_PATH.read_text(encoding="utf-8"))


def _cell(**changes):
    data = copy.deepcopy(EXAMPLE)
    for key, value in changes.items():
        if isinstance(value, dict) and isinstance(data.get(key), dict):
            data[key].update(value)
        else:
            data[key] = value
    return load_collaboration_cell(data)


def test_separation_distance_is_the_sum_of_its_parts():
    # Sh = 1600 * (0.1 + 0.3) = 640, Sr = 250 * 0.1 = 25, Ss = 60, C = 100, Zd = 50, Zr = 10
    distance = protective_separation_distance_mm(_cell().ssm, robot_speed_mm_s=250.0)
    assert distance == pytest.approx(885.0)


def test_separation_distance_grows_with_the_robot_speed():
    ssm = _cell().ssm
    slow = protective_separation_distance_mm(ssm, robot_speed_mm_s=0.0)
    fast = protective_separation_distance_mm(ssm, robot_speed_mm_s=1000.0)
    assert slow == pytest.approx(860.0)
    assert fast == pytest.approx(960.0)


@pytest.mark.parametrize("speed", [-1.0, math.nan, math.inf])
def test_separation_distance_refuses_an_impossible_speed(speed: float):
    with pytest.raises(ValueError):
        protective_separation_distance_mm(_cell().ssm, robot_speed_mm_s=speed)


@pytest.mark.parametrize("speed,monitored,expected", [
    (2000.0, False, 1045.0),  # 2000 * 0.4 + 25 + 220
    (800.0, False, 885.0),    # a person who is not monitored counts as walking at 1600 mm/s
    (800.0, True, 565.0),
])
def test_speed_of_the_person_in_the_distance(speed: float, monitored: bool, expected: float):
    ssm = _cell(ssm={"human_speed_mm_s": speed, "human_speed_is_monitored": monitored}).ssm
    distance = protective_separation_distance_mm(ssm, robot_speed_mm_s=250.0)
    assert distance == pytest.approx(expected)


def test_two_body_masses():
    assert effective_robot_mass_kg(30.0, 2.0) == pytest.approx(17.0)
    assert reduced_mass_kg(40.0, 17.0) == pytest.approx(40.0 * 17.0 / 57.0)


def test_contact_speed_from_the_force_limit():
    pfl = _cell().pfl
    # 140 N / sqrt(11.9298 kg * 25 000 N/m) = 0.25635 m/s
    assert allowed_contact_speed_mm_s(pfl, pfl.regions[0]) == pytest.approx(256.35, abs=0.05)


def test_the_stricter_of_force_and_pressure_counts():
    region = dict(
        EXAMPLE["pfl"]["regions"][0], max_transient_pressure_n_per_cm2=70.0, contact_area_cm2=1.0
    )
    pfl = _cell(pfl={"regions": [region]}).pfl
    assert allowed_contact_speed_mm_s(pfl, pfl.regions[0]) == pytest.approx(256.35 / 2.0, abs=0.05)


def test_example_file_loads():
    cell = load_collaboration_cell(EXAMPLE_CELL_PATH)
    assert cell.cell_id == "EXAMPLE-CELL-01"
    assert cell.operation == "ssm"
    assert cell.monitored_speed_mm_s == 250.0
    assert cell.avoid_zones[0].contains((700.0, 0.0, 500.0))
    assert not cell.avoid_zones[0].contains((500.0, 0.0, 500.0))
    assert "Not measured" in cell.status


@pytest.mark.parametrize("change", [
    {"operation": "fenced"},
    {"monitored_speed_mm_s": 0.0},
    {"monitored_speed_mm_s": "250"},
    {"ssm": None},
    {"operation": "pfl", "pfl": None},
    {"operation": "pfl", "pfl": {"regions": []}},
    {"ssm": {"stopping_time_s": -0.1}},
    {"ssm": {"stopping_time_s": math.nan}},
    {"ssm": {"declared_separation_mm": 0.0}},
    {"avoid_zones": [{"label": "z", "x_mm": [1.0, 0.0], "y_mm": [0.0, 1.0], "z_mm": [0.0, 1.0]}]},
    {"surprise": 1},
])
def test_a_faulty_file_is_refused(change: dict):
    with pytest.raises(ValueError):
        _cell(**change)


@pytest.mark.parametrize("key", ["operation", "monitored_speed_mm_s", "avoid_zones", "pfl"])
def test_a_missing_field_is_refused(key: str):
    data = copy.deepcopy(EXAMPLE)
    del data[key]
    with pytest.raises(ValueError, match=key):
        load_collaboration_cell(data)


def test_an_unused_part_may_be_null():
    assert _cell(pfl=None).pfl is None


def test_half_a_pressure_limit_is_refused():
    region = dict(EXAMPLE["pfl"]["regions"][0], max_transient_pressure_n_per_cm2=70.0)
    with pytest.raises(ValueError, match="contact_area_cm2"):
        _cell(pfl={"regions": [region]})
