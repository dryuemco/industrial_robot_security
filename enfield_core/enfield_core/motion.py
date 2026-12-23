# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Path checks for point-to-point, linear and circular moves, standard library only.

A path is sampled and followed joint configuration by joint configuration. The
first sample that cannot be reached, breaks an axis limit or jumps to another arm
configuration ends the check with a reason; nothing is clamped or skipped.
Lengths are in mm, joint angles in rad, speeds in mm/s and rad/s.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

from enfield_core.kinematics import (
    Pose,
    RobotKinematics,
    Vec3,
    axis_angle_matrix,
    fk,
    get_robot,
    ik,
    mat_mul,
    mat_vec,
    matrix_to_quat,
    quat_to_matrix,
    rotation_vector,
    transpose,
)

CONFIG_PATH = Path(__file__).parent / "config" / "motion_check.json"

SINGULARITY = "singularity"
JOINT_SPEED = "joint_speed"
DEGENERATE_CIRCLE = "degenerate_circle"


@dataclass(frozen=True)
class MotionCheckSettings:
    schema_version: int
    linear_step_mm: float
    rotation_step_deg: float
    branch_change_deg: float
    ptp_samples: int
    orientation_speed_deg_s: float
    joint_limit_margin_deg: float


@lru_cache(maxsize=1)
def load_settings() -> MotionCheckSettings:
    return MotionCheckSettings(**json.loads(CONFIG_PATH.read_text(encoding="utf-8")))


@dataclass(frozen=True)
class CartesianPath:
    """A path in space: ``at(s)`` for s in [0, 1] and its length."""

    at: Callable[[float], Pose]
    length_mm: float
    rotation_rad: float


@dataclass(frozen=True)
class PathResult:
    """Joint samples along a path; truthy only when the whole path can be followed."""

    q_samples: list[tuple[float, ...]] = field(default_factory=list)
    reason: str | None = None
    detail: str = ""
    fraction: float = 1.0

    @property
    def ok(self) -> bool:
        return self.reason is None

    def __bool__(self) -> bool:
        return self.ok


@dataclass(frozen=True)
class PtpProfile:
    """Synchronised axis move: all axes start and stop together."""

    duration_s: float
    peak_tcp_speed_mm_s: float


def _slerp(
    start: Pose, end: Pose
) -> tuple[Callable[[float], tuple[float, float, float, float]], float]:
    r0 = quat_to_matrix(start.quat_wxyz)
    rot = rotation_vector(mat_mul(quat_to_matrix(end.quat_wxyz), transpose(r0)))
    angle = math.hypot(*rot)
    if angle < 1e-12:
        return (lambda s: end.quat_wxyz), 0.0
    axis = tuple(v / angle for v in rot)
    return (lambda s: matrix_to_quat(mat_mul(axis_angle_matrix(axis, s * angle), r0))), angle


def linear_path(start: Pose, end: Pose) -> CartesianPath:
    """Straight TCP path with uniformly changing orientation (KUKA $ORI_TYPE = #VAR)."""
    orientation, angle = _slerp(start, end)
    a, b = start.xyz_mm, end.xyz_mm

    def at(s: float) -> Pose:
        x, y, z = (p + s * (q - p) for p, q in zip(a, b))
        return Pose((x, y, z), orientation(s))

    return CartesianPath(at, math.dist(a, b), angle)


def circular_path(start: Pose, via: Pose, end: Pose) -> CartesianPath | None:
    """Arc from start through via to end; None when the points do not define a circle."""
    p0, p1, p2 = start.xyz_mm, via.xyz_mm, end.xyz_mm
    u = _sub(p1, p0)
    v = _sub(p2, p0)
    normal = _cross(u, v)
    n2 = _dot(normal, normal)
    scale = _dot(u, u) * _dot(v, v)
    if scale == 0.0 or n2 / scale < 1e-10:
        return None
    # Circumcentre relative to p0.
    term = _sub(_scale(v, _dot(u, u)), _scale(u, _dot(v, v)))
    centre_offset = _scale(_cross(term, normal), 0.5 / n2)
    centre = _add(p0, centre_offset)
    axis = _scale(normal, 1.0 / math.sqrt(n2))
    arm = _sub(p0, centre)
    radius = math.hypot(*arm)
    side = _cross(axis, arm)
    d = _sub(p2, centre)
    sweep = math.atan2(_dot(d, side), _dot(d, arm)) % (2.0 * math.pi)
    orientation, angle = _slerp(start, end)

    def at(s: float) -> Pose:
        offset = mat_vec(axis_angle_matrix(axis, s * sweep), arm)
        return Pose(_add(centre, offset), orientation(s))

    return CartesianPath(at, radius * sweep, angle)


def _add(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a: Sequence[float], k: float) -> Vec3:
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def sample_count(path: CartesianPath) -> int:
    s = load_settings()
    return max(
        1,
        math.ceil(path.length_mm / s.linear_step_mm),
        math.ceil(math.degrees(path.rotation_rad) / s.rotation_step_deg),
    )


def follow_path(
    robot: str | RobotKinematics,
    q_start: Sequence[float],
    path: CartesianPath,
    tool: Pose | None = None,
) -> PathResult:
    """Follow a Cartesian path without leaving the arm configuration of ``q_start``."""
    rob = get_robot(robot)
    jump = math.radians(load_settings().branch_change_deg)
    count = sample_count(path)
    samples = [tuple(q_start)]
    for i in range(1, count + 1):
        fraction = i / count
        pose = path.at(fraction)
        result = ik(rob, pose, samples[-1], tool)
        where = "({:.1f}, {:.1f}, {:.1f}) mm, {:.0f} % of the path".format(
            *pose.xyz_mm, 100.0 * fraction
        )
        if not result:
            return PathResult(samples, result.reason, f"TCP at {where}: {result.detail}", fraction)
        deltas = [abs(a - b) for a, b in zip(result.q_rad, samples[-1])]
        worst = max(range(len(deltas)), key=deltas.__getitem__)
        if deltas[worst] > jump:
            return PathResult(
                samples,
                SINGULARITY,
                f"TCP at {where}: {rob.joints[worst].name} would have to jump by "
                f"{math.degrees(deltas[worst]):.0f} deg within one "
                f"{load_settings().linear_step_mm:.0f} mm step "
                "(singularity or axis limit on the path)",
                fraction,
            )
        samples.append(result.q_rad)
    return PathResult(samples)


def path_duration(path: CartesianPath, tcp_speed_mm_s: float) -> float:
    """Travel time in s without acceleration ramps, limited by TCP or orientation speed."""
    return max(
        path.length_mm / tcp_speed_mm_s,
        math.degrees(path.rotation_rad) / load_settings().orientation_speed_deg_s,
    )


def peak_joint_load(
    robot: str | RobotKinematics,
    q_samples: Sequence[Sequence[float]],
    path: CartesianPath,
    tcp_speed_mm_s: float,
) -> tuple[float, str]:
    """
    Highest joint speed on an evenly sampled path as a fraction of the joint maximum.

    Returns the fraction and the joint name. A value above 1 means that the
    programmed TCP speed cannot be kept, typically close to a singularity. On short
    paths with a large change of orientation the time follows from the orientation
    speed instead, because every controller limits that separately.
    """
    rob = get_robot(robot)
    duration = path_duration(path, tcp_speed_mm_s)
    if len(q_samples) < 2 or duration == 0.0:
        return 0.0, ""
    dt = duration / (len(q_samples) - 1)
    return max(
        (abs(b - a) / dt / joint.max_vel_rad_s, joint.name)
        for before, after in zip(q_samples, q_samples[1:])
        for a, b, joint in zip(before, after, rob.joints)
    )


def ptp_profile(
    robot: str | RobotKinematics,
    q_start: Sequence[float],
    q_end: Sequence[float],
    velocity_percent: Sequence[float],
    tool: Pose | None = None,
) -> PtpProfile:
    """
    Duration and peak TCP speed of a synchronised move at constant axis speed.

    Acceleration ramps are left out, so the duration is a lower bound and the TCP
    speed an upper bound.
    """
    rob = get_robot(robot)
    duration = max(
        abs(b - a) / (j.max_vel_rad_s * pct / 100.0)
        for a, b, j, pct in zip(q_start, q_end, rob.joints, velocity_percent)
    )
    if duration == 0.0:
        return PtpProfile(0.0, 0.0)
    n = load_settings().ptp_samples
    points = [
        fk(rob, [a + (b - a) * i / n for a, b in zip(q_start, q_end)], tool).xyz_mm
        for i in range(n + 1)
    ]
    peak = max(math.dist(p, q) for p, q in zip(points, points[1:])) * n / duration
    return PtpProfile(duration, peak)


def ptp_velocity_percent(
    robot: str | RobotKinematics,
    q_start: Sequence[float],
    q_end: Sequence[float],
    tcp_limit_mm_s: float,
    max_percent: int,
    tool: Pose | None = None,
) -> int:
    """
    Largest whole axis velocity percentage that keeps the TCP at or below the limit.

    Raises ValueError when even 1 % is too fast.
    """
    peak = ptp_profile(robot, q_start, q_end, [100.0] * len(q_start), tool).peak_tcp_speed_mm_s
    if peak == 0.0:
        return max_percent
    percent = min(max_percent, math.floor(100.0 * tcp_limit_mm_s / peak))
    if percent < 1:
        raise ValueError(
            f"no whole axis velocity percentage keeps the TCP below {tcp_limit_mm_s:g} mm/s"
        )
    return percent
