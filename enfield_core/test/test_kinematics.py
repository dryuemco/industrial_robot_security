# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Kinematics of the three FACT robots against KDL references and round trips."""

from __future__ import annotations

import json
import math
import random
from pathlib import Path

import pytest

from enfield_core.kinematics import (
    JOINT_LIMITS,
    UNREACHABLE,
    Pose,
    fk,
    get_robot,
    ik,
    ik_all,
    matrix_to_zyx_deg,
    zyx_deg_to_matrix,
)

REFERENCE = json.loads(
    (Path(__file__).parent / "fixtures" / "fk_reference.json").read_text(encoding="utf-8")
)
ROBOTS = sorted(REFERENCE["robots"])
KR3 = "kuka_kr3_r540"
KR3_READY = [0.0, -math.pi / 2, math.pi / 2, 0.0, math.pi / 2, 0.0]


def _rad(values):
    return [math.radians(v) for v in values]


def _assert_same_pose(a: Pose, b: Pose, mm: float = 1e-3) -> None:
    assert math.dist(a.xyz_mm, b.xyz_mm) < mm
    assert abs(sum(x * y for x, y in zip(a.quat_wxyz, b.quat_wxyz))) == pytest.approx(
        1.0, abs=1e-8
    )


@pytest.mark.parametrize("robot", ROBOTS)
def test_fk_matches_kdl_on_the_published_urdf(robot):
    for case in REFERENCE["robots"][robot]["cases"]:
        _assert_same_pose(
            fk(robot, _rad(case["q_deg"])), Pose(tuple(case["xyz_mm"]), tuple(case["quat_wxyz"]))
        )


@pytest.mark.parametrize("robot", ["ur5e", KR3])
def test_limits_match_the_published_urdf(robot):
    for joint, (low, high, speed) in zip(
        get_robot(robot).joints, REFERENCE["robots"][robot]["limits_deg_and_deg_s"]
    ):
        assert math.degrees(joint.min_rad) == pytest.approx(low, abs=1e-3)
        assert math.degrees(joint.max_rad) == pytest.approx(high, abs=1e-3)
        assert math.degrees(joint.max_vel_rad_s) == pytest.approx(speed, abs=1e-3)


@pytest.mark.parametrize("robot", ROBOTS)
def test_ik_round_trip_over_the_whole_joint_range(robot):
    rng = random.Random(7)
    joints = get_robot(robot).joints
    for _ in range(25):
        target = fk(robot, [rng.uniform(j.min_rad, j.max_rad) for j in joints])
        result = ik(robot, target, [0.0] * 6)
        assert result, result.detail
        assert not get_robot(robot).limit_violations(result.q_rad)
        _assert_same_pose(fk(robot, result.q_rad), target)


def test_kr3_upright_pose_from_datasheet_dimensions():
    # a1 = 20, a2 = 260, a3 = 20 (offset), d4 = 260, d1 = 345, flange 75 mm.
    pose = fk(KR3, KR3_READY)
    assert pose.xyz_mm == pytest.approx((20 + 260, 0.0, 345 + 260 + 20 - 75))
    _assert_same_pose(pose, Pose.from_zyx_deg(280.0, 0.0, 550.0, 180.0, 0.0, 180.0))


def test_kr3_positive_a1_turns_clockwise_seen_from_above():
    x, y, _ = fk(KR3, _rad([30.0, -90.0, 90.0, 0.0, 90.0, 0.0])).xyz_mm
    assert math.degrees(math.atan2(y, x)) == pytest.approx(-30.0)


def test_kr3_published_reach_is_the_wrist_centre():
    # Arm stretched so that the wrist centre lies on the shoulder line.
    a3 = math.atan2(20.0, 260.0)
    tool = Pose((0.0, 0.0, -75.0))
    x, _, z = fk(KR3, [0.0, 0.0, a3, 0.0, 0.0, 0.0], tool).xyz_mm
    assert math.hypot(x, z - 345.0) == pytest.approx(541.0, abs=0.5)


def test_ur5e_task_home_points_along_negative_x_of_the_controller_base():
    x, y, z = fk("ur5e", [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]).xyz_mm
    assert (x, y, z) == pytest.approx((-491.9, -133.3, 487.9), abs=0.1)


@pytest.mark.parametrize(
    "abc", [(180, 0, 180), (30, 40, -50), (0, 90, 25), (0, -90, 25), (-120, -10, 5)]
)
def test_abc_round_trip_is_zyx(abc):
    m = zyx_deg_to_matrix(*abc)
    again = zyx_deg_to_matrix(*matrix_to_zyx_deg(m))
    assert all(a == pytest.approx(b, abs=1e-9) for ra, rb in zip(m, again) for a, b in zip(ra, rb))


def test_tool_is_applied_in_the_flange_frame():
    tool = Pose((0.0, 0.0, 120.0))
    assert fk(KR3, KR3_READY, tool).xyz_mm == pytest.approx((280.0, 0.0, 430.0))
    result = ik(KR3, Pose.from_zyx_deg(280.0, 0.0, 430.0, 180.0, 0.0, 180.0), KR3_READY, tool)
    assert result.q_rad == pytest.approx(KR3_READY, abs=1e-6)


def test_unreachable_is_a_reasoned_failure_not_a_clamped_answer():
    result = ik(KR3, Pose.from_zyx_deg(900.0, 0.0, 400.0, 180.0, 0.0, 180.0), KR3_READY)
    assert not result
    assert result.q_rad is None
    assert result.reason == UNREACHABLE


def test_solution_only_outside_the_limits_is_reported_as_joint_limits():
    # A5 = 125 deg with a folded elbow: the flipped wrist needs |A5| > 120 as well.
    q = _rad([0.0, -90.0, 90.0, 0.0, 125.0, 0.0])
    result = ik(KR3, fk(KR3, q), q)
    assert result.reason == JOINT_LIMITS
    assert "A5" in result.detail or "A2" in result.detail or "A1" in result.detail


def test_continuity_prefers_the_branch_of_the_seed():
    pose = fk(KR3, _rad([10.0, -80.0, 95.0, 5.0, 70.0, 20.0]))
    branches = ik_all(KR3, pose)
    assert len(branches) > 1
    for branch in branches:
        assert ik(KR3, pose, branch).q_rad == pytest.approx(branch, abs=1e-5)


def test_wrong_seed_length_and_unknown_robot_are_errors():
    with pytest.raises(ValueError):
        ik(KR3, fk(KR3, KR3_READY), [0.0] * 5)
    with pytest.raises(KeyError):
        fk("no_such_robot", [0.0] * 6)
