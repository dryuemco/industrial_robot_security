# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Reach, collision, load and stopping checks of the KR 3, and the cell file."""

from __future__ import annotations

import json
import math

import pytest

from enfield_core.envelope import (
    Box,
    body_boxes,
    boxes_overlap,
    collisions,
    load_problems,
    max_cog_distance_mm,
    reach_excess_mm,
    stopping_distance_mm,
)
from enfield_core.kinematics import Pose, fk, get_robot, ik
from enfield_core.krl_cell import DEFAULT_PATH, load_cell, task_in_cell

KR3 = "kuka_kr3_r540"
REACH = 541.0
DOWN = (0.0, 0.0, 1.0, 0.0)
TOOL = Pose((0.0, 0.0, 100.0))
READY = get_robot(KR3).ready_rad
UNIT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
INERTIA = (0.01, 0.01, 0.01)


def _deg(*values):
    return tuple(math.radians(v) for v in values)


# -- reach ---------------------------------------------------------------------------


def test_stretched_arm_is_at_the_published_reach():
    # The elbow offset of 20 mm is taken up by axis 3.
    q = _deg(30.0, 0.0, math.degrees(math.atan2(20.0, 260.0)), 0.0, 40.0, 0.0)
    assert reach_excess_mm(KR3, fk(KR3, q, TOOL), TOOL, REACH) == pytest.approx(0.0, abs=0.5)


@pytest.mark.parametrize("xyz", [(350.0, 210.0, 400.0), (400.0, -200.0, 400.0)])
def test_target_farther_than_541_mm_from_the_base_can_be_in_reach(xyz):
    assert math.hypot(*xyz) > REACH
    target = Pose(xyz, DOWN)
    assert ik(KR3, target, READY, TOOL)
    assert reach_excess_mm(KR3, target, TOOL, REACH) < 0.0


def test_target_nearer_than_541_mm_can_be_out_of_reach():
    target = Pose((530.0, 0.0, 60.0), DOWN)
    assert math.hypot(*target.xyz_mm) < REACH
    assert not ik(KR3, target, READY, TOOL)
    assert reach_excess_mm(KR3, target, TOOL, REACH) > 0.0


def test_unknown_orientation_is_judged_by_the_best_case():
    target = Pose((560.0, 0.0, 345.0), DOWN)
    assert reach_excess_mm(KR3, target, TOOL, REACH) > 0.0
    assert reach_excess_mm(KR3, target, TOOL, REACH, orientation_known=False) < 0.0


# -- collisions ----------------------------------------------------------------------


def test_boxes_overlap_depends_on_distance_and_clearance():
    a = Box((0.0, 0.0, 0.0), UNIT, (10.0, 10.0, 10.0))
    b = Box((25.0, 0.0, 0.0), UNIT, (10.0, 10.0, 10.0))
    turned = Box(b.centre, ((0.6, 0.8, 0.0), (-0.8, 0.6, 0.0), UNIT[2]), b.half)
    assert not boxes_overlap(a, b)
    assert boxes_overlap(a, b, clearance_mm=6.0)
    assert not boxes_overlap(a, turned)


def test_ready_pose_is_free():
    assert collisions(KR3, READY, TOOL) == []


def test_tool_box_ends_at_the_tcp():
    box = body_boxes(KR3, READY, TOOL)["tool"]
    assert box.lowest_z() == pytest.approx(fk(KR3, READY, TOOL).xyz_mm[2])


@pytest.mark.parametrize(("q", "contact"), [
    (_deg(0.0, -120.0, 150.0, 0.0, 60.0, 0.0), "tool"),
    (_deg(0.0, 40.0, 60.0, 0.0, 0.0, 0.0), "floor"),
])
def test_contacts_are_found(q, contact):
    assert any(contact in text for text in collisions(KR3, q, TOOL))


# -- load ----------------------------------------------------------------------------


def test_load_inside_the_diagram_is_accepted():
    assert load_problems(KR3, 3.0, (0.0, 0.0, 80.0), INERTIA) == []
    assert load_problems(KR3, 2.0, (60.0, 0.0, 80.0), (0.045, 0.045, 0.045)) == []


@pytest.mark.parametrize(("mass", "cog", "inertia"), [
    (3.0, (0.0, 0.0, 100.0), INERTIA),
    (3.0, (62.0, 0.0, 10.0), INERTIA),
    (2.5, (0.0, 0.0, 130.0), INERTIA),
    (3.1, (0.0, 0.0, 10.0), INERTIA),
    (0.0, (0.0, 0.0, 10.0), INERTIA),
    (1.0, (0.0, 0.0, 50.0), (0.01, 0.05, 0.01)),
])
def test_load_outside_the_diagram_is_reported(mass, cog, inertia):
    assert load_problems(KR3, mass, cog, inertia)


def test_heavier_and_wider_loads_have_to_be_closer():
    limits = [max_cog_distance_mm(KR3, m) for m in (1.0, 2.0, 2.2, 2.5, 3.0)]
    assert limits == sorted(limits, reverse=True)
    assert max_cog_distance_mm(KR3, 2.0, 50.0) < max_cog_distance_mm(KR3, 2.0)


# -- stopping --------------------------------------------------------------------------


def test_stopping_distance_grows_with_speed():
    top = get_robot(KR3).joints[0].max_vel_rad_s
    distances = [
        stopping_distance_mm(KR3, READY, (share * top, 0, 0, 0, 0, 0), TOOL)
        for share in (0.0, 0.1, 0.33, 1.0)
    ]
    radius = math.hypot(*fk(KR3, READY, TOOL).xyz_mm[:2])
    assert distances[0] == 0.0
    assert distances == sorted(distances)
    assert distances[2] == pytest.approx(math.radians(22.0) * radius)
    assert distances[3] == pytest.approx(math.radians(80.0) * radius)


# -- cell file -------------------------------------------------------------------------


def _cell_file(tmp_path, **changes):
    data = {**json.loads(DEFAULT_PATH.read_text(encoding="utf-8")), **changes}
    path = tmp_path / "cell.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_default_cell_is_not_measured_and_leaves_the_task_alone():
    cell = load_cell()
    task = {"robot": {"payload_kg": 1.0}}
    assert not cell.measured
    assert task_in_cell(task, cell) is task


def test_measured_values_replace_those_of_the_task(tmp_path):
    load = {"mass_kg": 1.7, "cog_mm": [1.0, 2.0, 60.0], "inertia_kg_m2": [0.002, 0.002, 0.001]}
    path = _cell_file(tmp_path, measured=True, tcp_mm_deg=[0, 0, 142.5, 0, 0, 0], load=load)
    original = {"robot": {"payload_kg": 1.0}, "tool": {"type": "gripper"}}
    task = task_in_cell(original, load_cell(path))
    assert task["robot"]["payload_kg"] == 1.7
    assert task["tool"]["tcp_offset"]["position"]["z"] == 142.5
    assert task["safety_requirements"]["tool_payload"]["cog_true_mm"] == [1.0, 2.0, 60.0]
    assert original == {"robot": {"payload_kg": 1.0}, "tool": {"type": "gripper"}}


@pytest.mark.parametrize("changes", [{"measured": True}, {"tcp_mm_deg": [0, 0, 100]}])
def test_incomplete_cell_files_are_rejected(tmp_path, changes):
    with pytest.raises(ValueError):
        load_cell(_cell_file(tmp_path, **changes))
