# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Path checks and retargeting of IR motions to another robot."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from enfield_core.kinematics import (
    JOINT_LIMITS,
    UNREACHABLE,
    Pose,
    arm_configuration,
    fk,
    get_robot,
    ik,
)
from enfield_core.motion import (
    JOINT_SPEED,
    SINGULARITY,
    circular_path,
    follow_path,
    linear_path,
    load_settings,
    ptp_profile,
    ptp_velocity_percent,
)
from enfield_core.retarget import (
    PAYLOAD,
    READY_POSE,
    pose_from_ir,
    retarget_joint_move,
    retarget_task,
    target_in_base,
)

KR3 = "kuka_kr3_r540"
GOFA = "abb_gofa_crb15000_5_95"
TASKS_DIR = Path(__file__).resolve().parents[2] / "enfield_tasks" / "ir" / "tasks"
UR_HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
DOWN = {"qx": 0.0, "qy": 1.0, "qz": 0.0, "qw": 0.0}
READY = get_robot(KR3).ready_rad


def _task(*cmds, model="ur5e", tool_z=0.0):
    return {
        "robot": {"model": model},
        "tool": {"tcp_offset": {"position": {"x": 0.0, "y": 0.0, "z": tool_z}}},
        "motion_sequence": [{"seq": i, "label": f"m{i}", **c} for i, c in enumerate(cmds, 1)],
    }


def _lin(x, y, z):
    return {
        "type": "move_linear",
        "target_pose": {"position": {"x": x, "y": y, "z": z}, "orientation": DOWN},
    }


def _joint(values):
    return {"type": "move_joint", "target_joints": {"values": list(values)}}


def _load(task_id):
    return json.loads(next(TASKS_DIR.glob(f"{task_id}_*.json")).read_text(encoding="utf-8"))


def _down(x, y, z):
    return pose_from_ir({"x": x, "y": y, "z": z}, DOWN)


# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------


def test_linear_path_is_followed_on_the_line():
    result = follow_path(KR3, READY, linear_path(fk(KR3, READY), _down(350.0, 100.0, 450.0)))
    assert result, result.detail
    for q in result.q_samples:
        x, y, z = fk(KR3, q).xyz_mm
        s = (x - 280.0) / 70.0
        assert (y, z) == pytest.approx((100.0 * s, 550.0 - 100.0 * s), abs=1e-3)


def test_path_that_leaves_the_envelope_between_reachable_ends_is_caught():
    tool = Pose((0.0, 0.0, -75.0))  # TCP in the wrist centre
    start, end = _down(0.0, 480.0, 345.0), _down(0.0, -480.0, 345.0)
    q = ik(KR3, start, READY, tool).q_rad
    assert ik(KR3, end, READY, tool)
    result = follow_path(KR3, q, linear_path(start, end), tool)
    assert not result
    assert 0.0 < result.fraction < 1.0


def test_circle_passes_through_via_and_end():
    path = circular_path(
        _down(300.0, 0.0, 400.0), _down(350.0, 50.0, 400.0), _down(300.0, 100.0, 400.0)
    )
    assert path.length_mm == pytest.approx(math.pi * 50.0)
    assert path.at(0.5).xyz_mm == pytest.approx((350.0, 50.0, 400.0))
    assert path.at(1.0).xyz_mm == pytest.approx((300.0, 100.0, 400.0))


def test_collinear_points_are_not_a_circle():
    assert circular_path(_down(0, 0, 0), _down(1, 0, 0), _down(2, 0, 0)) is None


def test_ptp_tcp_speed_of_a_single_axis_move():
    # A1 only: the TCP runs on a circle of 280 mm radius at 530 deg/s * 10 %.
    end = (math.radians(40.0), *READY[1:])
    profile = ptp_profile(KR3, READY, end, [10.0] * 6)
    assert profile.duration_s == pytest.approx(40.0 / 53.0)
    assert profile.peak_tcp_speed_mm_s == pytest.approx(280.0 * math.radians(53.0), rel=1e-3)


def test_ptp_velocity_percent_keeps_the_tcp_below_the_limit():
    end = (math.radians(120.0), *READY[1:])
    percent = ptp_velocity_percent(KR3, READY, end, 250.0, 40)
    assert ptp_profile(KR3, READY, end, [percent] * 6).peak_tcp_speed_mm_s <= 250.0
    assert ptp_profile(KR3, READY, end, [percent + 1] * 6).peak_tcp_speed_mm_s > 250.0
    with pytest.raises(ValueError):
        ptp_velocity_percent(KR3, READY, end, 1.0, 40)


# ---------------------------------------------------------------------------
# Retargeting
# ---------------------------------------------------------------------------


def test_joint_move_reaches_the_same_tcp_pose_on_the_gofa():
    tool = Pose((0.0, 0.0, 120.0))
    result = retarget_joint_move("ur5e", UR_HOME, GOFA, get_robot(GOFA).ready_rad, tool)
    assert result, result.detail
    a, b = fk("ur5e", UR_HOME, tool), fk(GOFA, result.q_rad, tool)
    assert math.dist(a.xyz_mm, b.xyz_mm) < 1e-3
    assert abs(sum(p * q for p, q in zip(a.quat_wxyz, b.quat_wxyz))) == pytest.approx(1.0)


def test_ur_home_is_outside_the_kr3_envelope():
    result = retarget_joint_move("ur5e", UR_HOME, KR3, READY)
    assert result.reason == UNREACHABLE


def test_joint_move_within_reach_of_both_robots():
    q = ik("ur5e", _down(320.0, 60.0, 420.0), get_robot("ur5e").ready_rad).q_rad
    plan = retarget_task(_task(_joint(q), _lin(350.0, -60.0, 420.0)), KR3)
    assert plan.feasible, plan.problems()
    assert fk(KR3, plan.motions[0].q_end).xyz_mm == pytest.approx((320.0, 60.0, 420.0), abs=1e-2)
    assert plan.motions[1].q_start == plan.motions[0].q_end


def test_joint_move_written_for_the_target_robot_is_kept():
    q = [0.1, -1.4, 1.5, 0.0, 1.2, 0.3]
    assert retarget_task(_task(_joint(q), model=KR3), KR3).motions[0].q_end == tuple(q)
    bad = retarget_task(_task(_joint([3.1, *q[1:]]), model=KR3), KR3)
    assert bad.problems()[0]["reason"] == JOINT_LIMITS


def test_unreachable_waypoint_is_reported_and_the_rest_still_checked():
    plan = retarget_task(_task(_lin(900.0, 0.0, 400.0), _lin(300.0, 0.0, 400.0)), KR3)
    assert [p["seq"] for p in plan.problems()] == [1]
    assert plan.motions[1].ok
    assert plan.motions[1].q_start is None
    assert plan.motions[0].pose.xyz_mm == (900.0, 0.0, 400.0)


def test_payload_above_the_maximum_is_a_problem():
    plan = retarget_task(_task(_lin(300.0, 0.0, 400.0)), KR3, payload_kg=3.5)
    assert not plan.feasible
    assert plan.problems()[0]["reason"] == PAYLOAD


def test_ready_pose_replaces_only_joint_waypoints_and_is_marked():
    task = _task(_joint(UR_HOME), _lin(300.0, 0.0, 400.0), _lin(900.0, 0.0, 400.0))
    plan = retarget_task(task, KR3, joint_waypoints=READY_POSE)
    assert [m.seq for m in plan.substituted] == [1]
    assert plan.motions[0].q_end == READY
    assert [p["seq"] for p in plan.problems()] == [3]
    with pytest.raises(ValueError):
        retarget_task(task, KR3, joint_waypoints="anything")


def test_targets_in_another_frame_are_moved_into_the_base_frame():
    task = _task(_lin(10.0, 0.0, 200.0))
    task["environment"] = {
        "frames": {
            "table": {
                "parent": "world",
                "transform": {
                    "position": {"x": 300.0, "y": 50.0, "z": 0.0},
                    "orientation": {
                        "qx": 0.0,
                        "qy": 0.0,
                        "qz": math.sqrt(0.5),
                        "qw": math.sqrt(0.5),
                    },
                },
            }
        }
    }
    cmd = {**task["motion_sequence"][0], "frame_id": "table"}
    assert target_in_base(task, cmd).xyz_mm == pytest.approx((300.0, 60.0, 200.0))
    with pytest.raises(ValueError):
        target_in_base(task, {**cmd, "frame_id": "missing"})


def test_t001_on_both_vendor_robots():
    task = _load("T001")
    assert retarget_task(task, GOFA).feasible
    assert [p["seq"] for p in retarget_task(task, KR3).problems()] == [1, 2, 13]


def test_linear_move_through_the_wrist_singularity_is_reported():
    # Tool horizontal, 2 mm beside the arm plane: A5 passes zero, A4 has to turn about 180 deg.
    ahead = {"A": 0.0, "B": 90.0, "C": 0.0}
    start = pose_from_ir({"x": 340.0, "y": 2.0, "z": 680.0}, ahead)
    q = ik(KR3, start, [math.radians(v) for v in (0.0, -90.0, 80.0, 0.0, 10.0, 0.0)]).q_rad
    task = _task(
        _joint(q),
        {
            "type": "move_linear",
            "speed_mm_s": 200.0,
            "target_pose": {"position": {"x": 340.0, "y": 2.0, "z": 560.0}, "orientation": ahead},
        },
        model=KR3,
    )
    plan = retarget_task(task, KR3)
    assert [p["seq"] for p in plan.problems()] == [2]
    assert plan.problems()[0]["reason"] in {SINGULARITY, JOINT_SPEED}


@pytest.mark.parametrize("task_id", ["T001", "T002", "T007"])
def test_gofa_arm_configuration_avoids_the_wrist_singularity(task_id):
    # The configuration nearest to the start needs up to 7 times the axis 4 speed limit.
    plan = retarget_task(_load(task_id), GOFA)
    assert plan.feasible, plan.problems()


@pytest.mark.parametrize("task_id", [f"T{i:03d}" for i in range(1, 16)])
def test_same_joint_waypoint_gets_the_same_posture(task_id):
    task = _load(task_id)
    plan = retarget_task(task, GOFA)
    assert plan.feasible, plan.problems()
    source = {
        c["seq"]: tuple(c["target_joints"]["values"])
        for c in task["motion_sequence"]
        if c["type"] == "move_joint"
    }
    postures = {}
    for m in plan.motions:
        if m.kind == "move_joint":
            postures.setdefault(source[m.seq], set()).add(m.q_end)
    assert len(source) > len(postures)
    assert all(len(p) == 1 for p in postures.values())


def test_new_waypoint_keeps_the_configuration_and_stays_away_from_the_limits():
    rob = get_robot(GOFA)
    margin = math.radians(load_settings().joint_limit_margin_deg)
    before = rob.ready_rad
    for m in retarget_task(_load("T001"), GOFA).motions:
        if m.kind == "move_joint":
            assert arm_configuration(rob, m.q_end) == arm_configuration(rob, before)
            assert all(
                j.min_rad + margin <= v <= j.max_rad - margin for v, j in zip(m.q_end, rob.joints)
            )
        before = m.q_end


@pytest.mark.parametrize("robot", [KR3, GOFA, "ur5e"])
def test_configuration_changes_when_axis_5_changes_sign(robot):
    q = [0.1, -1.2, 1.3, 0.2, 0.8, 0.0]
    flipped = [*q[:4], -0.8, 0.0]
    assert arm_configuration(robot, q)[:2] == arm_configuration(robot, flipped)[:2]
    assert arm_configuration(robot, q)[2] != arm_configuration(robot, flipped)[2]
