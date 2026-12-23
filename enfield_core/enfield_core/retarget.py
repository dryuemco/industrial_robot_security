# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Carry Task IR motions from the robot they were written for to another robot.

    retarget_joint_move(source, q_source, target, seed, tool=None) -> IkResult
    retarget_task(task, target, payload_kg=None, joint_waypoints=STRICT) -> RetargetPlan

A joint move in the IR holds joint angles of the source robot (task.robot.model).
Its meaning for another robot is the TCP pose those angles produce, so the target
robot gets the joint angles that reach the same pose. Motions are solved in
sequence order. Between several postures the first one that lets the following
Cartesian moves run through is taken, in this order of preference: away from the
joint limits, same arm configuration as the previous posture, smallest joint change.
The same joint waypoint always gets the same posture within a task.

What the target robot cannot do is reported in the plan with waypoint and reason.
No waypoint is scaled, moved or dropped. The only exception has to be asked for:
with joint_waypoints=READY_POSE an unreachable joint waypoint (never a Cartesian
one) is replaced by the ready pose of the target robot and marked as substituted.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from typing import Any

from enfield_core.kinematics import (
    IkResult,
    Pose,
    RobotKinematics,
    arm_configuration,
    fk,
    get_robot,
    ik,
    ik_all,
    zyx_deg_to_matrix,
    matrix_to_quat,
)
from enfield_core.motion import (
    DEGENERATE_CIRCLE,
    JOINT_SPEED,
    circular_path,
    follow_path,
    linear_path,
    load_settings,
    peak_joint_load,
)
from enfield_core.profiles import load_profiles

STRICT = "strict"
READY_POSE = "ready_pose"
PAYLOAD = "payload"

BASE_FRAME = "base_link"
JOINT_MOVE = "move_joint"
LINEAR_MOVE = "move_linear"
CIRCULAR_MOVE = "move_circular"
MOTION_TYPES = (JOINT_MOVE, LINEAR_MOVE, CIRCULAR_MOVE)


@dataclass(frozen=True)
class MotionOutcome:
    """
    One motion command of the IR on the target robot.

    ``q_start`` is None when an earlier motion failed, so that the start is not
    known; for a Cartesian move only the end point is checked then.
    """

    seq: int
    label: str
    kind: str
    pose: Pose
    q_start: tuple[float, ...] | None
    q_end: tuple[float, ...] | None
    reason: str | None = None
    detail: str = ""
    substituted: bool = False

    @property
    def ok(self) -> bool:
        return self.reason is None


@dataclass(frozen=True)
class RetargetPlan:
    robot: str
    motions: tuple[MotionOutcome, ...]
    payload_problem: str | None = None

    @property
    def infeasible(self) -> list[MotionOutcome]:
        return [m for m in self.motions if not m.ok]

    @property
    def substituted(self) -> list[MotionOutcome]:
        return [m for m in self.motions if m.substituted]

    @property
    def feasible(self) -> bool:
        return self.payload_problem is None and not self.infeasible

    def problems(self) -> list[dict[str, Any]]:
        """Every reason why the task cannot run on the robot, ready for JSON."""
        found: list[dict[str, Any]] = []
        if self.payload_problem:
            found.append(
                {"seq": None, "label": "", "reason": PAYLOAD, "detail": self.payload_problem}
            )
        found += [
            {"seq": m.seq, "label": m.label, "reason": m.reason, "detail": m.detail}
            for m in self.infeasible
        ]
        return found


# ---------------------------------------------------------------------------
# IR access
# ---------------------------------------------------------------------------


def pose_from_ir(position: dict[str, Any], orientation: dict[str, Any] | None = None) -> Pose:
    """IR position (mm) and orientation (qx..qw or A, B, C in deg) as a Pose."""
    xyz = tuple(float(position.get(k, 0.0)) for k in ("x", "y", "z"))
    if not orientation:
        return Pose(xyz)  # type: ignore[arg-type]
    if "A" in orientation or "a" in orientation:
        a, b, c = (
            float(orientation.get(k, orientation.get(k.lower(), 0.0))) for k in ("A", "B", "C")
        )
        return Pose(xyz, matrix_to_quat(zyx_deg_to_matrix(a, b, c)))  # type: ignore[arg-type]
    quat = (
        float(orientation.get("qw", 1.0)),
        float(orientation.get("qx", 0.0)),
        float(orientation.get("qy", 0.0)),
        float(orientation.get("qz", 0.0)),
    )
    return Pose(xyz, quat)  # type: ignore[arg-type]


def tool_from_task(task: dict[str, Any]) -> Pose:
    tool = task.get("tool", {})
    offset = tool.get("tcp_offset") or tool.get("pose") or {}
    return pose_from_ir(offset.get("position", {}), offset.get("orientation"))


def _frame_in_world(frames: dict[str, Any], name: str) -> Pose:
    pose = Pose((0.0, 0.0, 0.0))
    seen: set[str] = set()
    while name != "world":
        if name in seen or name not in frames:
            raise ValueError(f"frame '{name}' is not defined in environment.frames")
        seen.add(name)
        transform = frames[name].get("transform", {})
        pose = pose_from_ir(transform.get("position", {}), transform.get("orientation")).compose(
            pose
        )
        name = frames[name].get("parent", "world")
    return pose


def target_in_base(task: dict[str, Any], cmd: dict[str, Any], key: str = "target_pose") -> Pose:
    """Cartesian target of a command in the robot base frame, whatever its frame_id."""
    ir_pose = cmd.get(key, {})
    pose = pose_from_ir(ir_pose.get("position", {}), ir_pose.get("orientation"))
    frame_id = cmd.get("frame_id") or BASE_FRAME
    if frame_id == BASE_FRAME:
        return pose
    frames = task.get("environment", {}).get("frames", {})
    base = _frame_in_world(frames, BASE_FRAME) if BASE_FRAME in frames else Pose((0.0, 0.0, 0.0))
    return base.inverse().compose(_frame_in_world(frames, frame_id)).compose(pose)


# ---------------------------------------------------------------------------
# Retargeting
# ---------------------------------------------------------------------------


def retarget_joint_move(
    source: str | RobotKinematics,
    q_source: Sequence[float],
    target: str | RobotKinematics,
    seed: Sequence[float],
    tool: Pose | None = None,
) -> IkResult:
    """Joint angles of ``target`` that reach the TCP pose of ``source`` at ``q_source``."""
    return ik(target, fk(source, q_source, tool), seed, tool)


def _cartesian_step(
    rob: RobotKinematics,
    task: dict[str, Any],
    cmd: dict[str, Any],
    q: tuple[float, ...] | None,
    seed: tuple[float, ...],
    tool: Pose,
) -> MotionOutcome:
    pose = target_in_base(task, cmd)
    outcome = MotionOutcome(cmd.get("seq", 0), cmd.get("label", ""), cmd["type"], pose, q, None)
    if q is None:
        end = ik(rob, pose, seed, tool)
        return replace(outcome, q_end=end.q_rad, reason=end.reason, detail=end.detail)
    start = fk(rob, q, tool)
    if cmd["type"] == CIRCULAR_MOVE:
        path = circular_path(start, target_in_base(task, cmd, "via_pose"), pose)
        if path is None:
            return replace(
                outcome,
                reason=DEGENERATE_CIRCLE,
                detail="start, via and end point do not form a circle",
            )
    else:
        path = linear_path(start, pose)
    result = follow_path(rob, q, path, tool)
    if not result:
        return replace(outcome, reason=result.reason, detail=result.detail)
    outcome = replace(outcome, q_end=result.q_samples[-1])
    speed = float(cmd.get("speed_mm_s") or 0.0)
    if speed > 0.0:
        load, joint = peak_joint_load(rob, result.q_samples, path, speed)
        if load > 1.0:
            return replace(
                outcome,
                reason=JOINT_SPEED,
                detail=f"{joint} would need {100.0 * load:.0f} % of its maximum speed to keep "
                f"{speed:g} mm/s on this path (close to a singularity)",
            )
    return outcome


def _run_segment(
    rob: RobotKinematics,
    task: dict[str, Any],
    cmds: Sequence[dict[str, Any]],
    q: tuple[float, ...] | None,
    seed: tuple[float, ...],
    tool: Pose,
) -> list[MotionOutcome]:
    """Cartesian moves up to the next joint move."""
    outcomes = []
    for cmd in cmds:
        outcome = _cartesian_step(rob, task, cmd, q, seed, tool)
        outcomes.append(outcome)
        q = outcome.q_end
        seed = q or seed
    return outcomes


def _joint_candidates(
    rob: RobotKinematics, pose: Pose, seed: tuple[float, ...], tool: Pose
) -> list[tuple[float, ...]]:
    """Postures for a joint waypoint inside the limits, best first."""
    nearest = ik(rob, pose, seed, tool)
    if not nearest:
        return []
    margin = math.radians(load_settings().joint_limit_margin_deg)
    configuration = arm_configuration(rob, seed)

    def preference(q: tuple[float, ...]) -> tuple[bool, int, float]:
        near_limit = any(
            v < j.min_rad + margin or v > j.max_rad - margin for v, j in zip(q, rob.joints)
        )
        changes = sum(a != b for a, b in zip(arm_configuration(rob, q), configuration))
        return near_limit, changes, max(abs(a - b) for a, b in zip(q, seed))

    return sorted([nearest.q_rad, *ik_all(rob, pose, tool, seed)], key=preference)


def _segments(
    motions: Sequence[dict[str, Any]],
) -> list[tuple[dict[str, Any] | None, list[dict[str, Any]]]]:
    """Split into (joint move, Cartesian moves up to the next joint move)."""
    segments: list[tuple[dict[str, Any] | None, list[dict[str, Any]]]] = [(None, [])]
    for cmd in motions:
        if cmd["type"] == JOINT_MOVE:
            segments.append((cmd, []))
        else:
            segments[-1][1].append(cmd)
    return segments


def _source_joints(cmd: dict[str, Any]) -> tuple[float, ...]:
    return tuple(float(v) for v in cmd.get("target_joints", {}).get("values", ()))


def retarget_task(
    task: dict[str, Any],
    target: str | RobotKinematics,
    payload_kg: float | None = None,
    joint_waypoints: str = STRICT,
) -> RetargetPlan:
    """Check and solve every motion of a task for the target robot."""
    if joint_waypoints not in (STRICT, READY_POSE):
        raise ValueError(
            f"joint_waypoints must be '{STRICT}' or '{READY_POSE}', got '{joint_waypoints}'"
        )
    rob = get_robot(target)
    source = get_robot(task.get("robot", {}).get("model", rob.name))
    tool = tool_from_task(task)
    segments = _segments(
        [c for c in task.get("motion_sequence", []) if c.get("type") in MOTION_TYPES]
    )

    q: tuple[float, ...] | None = rob.ready_rad
    seed = rob.ready_rad
    outcomes: list[MotionOutcome] = []
    solved: dict[tuple[float, ...], tuple[float, ...]] = {}
    for joint_cmd, following in segments:
        if joint_cmd is not None:
            waypoint = _source_joints(joint_cmd)
            joint, candidates = _joint_step(rob, source, joint_cmd, q, seed, tool, joint_waypoints)
            if joint.ok and waypoint in solved:
                joint = replace(joint, q_end=solved[waypoint])
            elif joint.ok:
                # The posture has to suit every place where this waypoint is used.
                uses = [
                    cmds
                    for other, cmds in segments
                    if other is not None and _source_joints(other) == waypoint
                ]
                solved[waypoint] = next(
                    (
                        c
                        for c in candidates
                        if all(
                            o.ok
                            for cmds in uses
                            for o in _run_segment(rob, task, cmds, c, c, tool)
                        )
                    ),
                    candidates[0],
                )
                joint = replace(joint, q_end=solved[waypoint])
            outcomes.append(joint)
            q = joint.q_end
            seed = q or seed
        moves = _run_segment(rob, task, following, q, seed, tool)
        outcomes += moves
        if moves:
            q = moves[-1].q_end
            seed = next((o.q_end for o in reversed(moves) if o.q_end), seed)

    return RetargetPlan(rob.name, tuple(outcomes), _payload_problem(rob.name, payload_kg))


def _joint_step(
    rob: RobotKinematics,
    source: RobotKinematics,
    cmd: dict[str, Any],
    q: tuple[float, ...] | None,
    seed: tuple[float, ...],
    tool: Pose,
    joint_waypoints: str,
) -> tuple[MotionOutcome, list[tuple[float, ...]]]:
    q_source = _source_joints(cmd)
    pose = fk(source, q_source, tool)
    outcome = MotionOutcome(cmd.get("seq", 0), cmd.get("label", ""), JOINT_MOVE, pose, q, None)
    if source.name == rob.name:
        broken = rob.limit_violations(q_source)
        result = (
            IkResult(None, "joint_limits", "; ".join(broken)) if broken else IkResult(q_source)
        )
        candidates = [q_source] if result else []
    else:
        candidates = _joint_candidates(rob, pose, seed, tool)
        result = IkResult(candidates[0]) if candidates else ik(rob, pose, seed, tool)
    if result:
        return replace(outcome, q_end=result.q_rad), candidates
    if joint_waypoints == READY_POSE:
        ready = rob.ready_rad
        return (
            replace(
                outcome,
                pose=fk(rob, ready, tool),
                q_end=ready,
                detail=result.detail,
                substituted=True,
            ),
            [ready],
        )
    return replace(outcome, reason=result.reason, detail=result.detail), []


def _payload_problem(robot: str, payload_kg: float | None) -> str | None:
    profile = load_profiles().robots.get(robot)
    if payload_kg is None or profile is None or payload_kg <= profile.payload_max_kg:
        return None
    return (
        f"payload {payload_kg:g} kg exceeds the {profile.payload_max_kg:g} kg maximum of {robot}"
    )
