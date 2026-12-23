# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Forward and inverse kinematics of 6R arms, standard library only.

Public API (lengths in mm, joint angles in rad):

    fk(robot, q_rad, tool=None) -> Pose
    ik(robot, pose, seed, tool=None) -> IkResult
    ik_all(robot, pose, tool=None) -> list[tuple[float, ...]]

``robot`` is a name from config/robot_kinematics.json ("ur5e",
"abb_gofa_crb15000_5_95", "kuka_kr3_r540") or a loaded RobotKinematics.
``tool`` is the TCP pose in the controller flange frame. Poses are expressed in
the controller base frame of the vendor and joint angles use the vendor's own
sign convention, so they can be written to a program without conversion.

ik() never clamps. A failed IkResult is falsy, has ``q_rad=None`` and carries a
``reason`` (UNREACHABLE or JOINT_LIMITS) with a readable ``detail``. The solver
is numerical with a fixed set of restarts: UNREACHABLE means that no restart
converged, which is not a formal proof.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

CONFIG_PATH = Path(__file__).parent / "config" / "robot_kinematics.json"

UNREACHABLE = "unreachable"
JOINT_LIMITS = "joint_limits"

Vec3 = tuple[float, float, float]
Mat3 = tuple[Vec3, Vec3, Vec3]
Frame = tuple[Mat3, Vec3]

_IDENTITY: Mat3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
_HALTON_BASES = (2, 3, 5, 7, 11, 13)
_MM_PER_M = 1000.0


# ---------------------------------------------------------------------------
# Rotation helpers
# ---------------------------------------------------------------------------


def mat_mul(a: Mat3, b: Mat3) -> Mat3:
    return tuple(  # type: ignore[return-value]
        tuple(a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3))
        for i in range(3)
    )


def mat_vec(a: Mat3, v: Sequence[float]) -> Vec3:
    return tuple(  # type: ignore[return-value]
        a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] for i in range(3)
    )


def transpose(a: Mat3) -> Mat3:
    return tuple(zip(*a))  # type: ignore[return-value]


def axis_angle_matrix(axis: Sequence[float], angle: float) -> Mat3:
    """Rotation matrix for a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def zyx_deg_to_matrix(a_deg: float, b_deg: float, c_deg: float) -> Mat3:
    """KUKA A, B, C: R = Rz(A) * Ry(B) * Rx(C)."""
    rz = axis_angle_matrix((0.0, 0.0, 1.0), math.radians(a_deg))
    ry = axis_angle_matrix((0.0, 1.0, 0.0), math.radians(b_deg))
    rx = axis_angle_matrix((1.0, 0.0, 0.0), math.radians(c_deg))
    return mat_mul(mat_mul(rz, ry), rx)


def matrix_to_zyx_deg(m: Mat3) -> Vec3:
    """Inverse of zyx_deg_to_matrix; A is set to 0 in the B = +-90 deg singularity."""
    cos_b = math.hypot(m[0][0], m[1][0])
    b = math.atan2(-m[2][0], cos_b)
    if cos_b < 1e-9:
        # Only A - C (or A + C) is defined here.
        c = math.atan2(math.copysign(1.0, b) * m[0][1], m[1][1])
        return (0.0, math.degrees(b), math.degrees(c))
    return (
        math.degrees(math.atan2(m[1][0], m[0][0])),
        math.degrees(b),
        math.degrees(math.atan2(m[2][1], m[2][2])),
    )


def quat_to_matrix(q_wxyz: Sequence[float]) -> Mat3:
    w, x, y, z = q_wxyz
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        raise ValueError("zero-norm quaternion")
    w, x, y, z = w / n, x / n, y / n, z / n
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )


def matrix_to_quat(m: Mat3) -> tuple[float, float, float, float]:
    """Return the unit quaternion (w, x, y, z) with w >= 0."""
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = (s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    else:
        i = max(range(3), key=lambda k: m[k][k])
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(max(0.0, 1.0 + m[i][i] - m[j][j] - m[k][k]))
        vec = [0.0, 0.0, 0.0]
        vec[i] = s / 4
        vec[j] = (m[j][i] + m[i][j]) / s
        vec[k] = (m[k][i] + m[i][k]) / s
        q = ((m[k][j] - m[j][k]) / s, vec[0], vec[1], vec[2])
    return tuple(-c for c in q) if q[0] < 0.0 else q  # type: ignore[return-value]


def rotation_vector(m: Mat3) -> Vec3:
    """Axis times angle (rad) of a rotation matrix, angle in [0, pi]."""
    w, x, y, z = matrix_to_quat(m)
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-15:
        return (0.0, 0.0, 0.0)
    f = 2.0 * math.atan2(s, w) / s
    return (x * f, y * f, z * f)


# ---------------------------------------------------------------------------
# Poses and robot parameters
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Pose:
    """Position in mm and orientation as a unit quaternion (w, x, y, z)."""

    xyz_mm: Vec3
    quat_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)

    @classmethod
    def from_frame(cls, frame: Frame) -> Pose:
        return cls(frame[1], matrix_to_quat(frame[0]))

    @classmethod
    def from_zyx_deg(cls, x: float, y: float, z: float, a: float, b: float, c: float) -> Pose:
        """Build a pose from a KUKA frame {X, Y, Z, A, B, C}."""
        return cls((x, y, z), matrix_to_quat(zyx_deg_to_matrix(a, b, c)))

    @property
    def frame(self) -> Frame:
        return quat_to_matrix(self.quat_wxyz), self.xyz_mm

    @property
    def zyx_deg(self) -> Vec3:
        return matrix_to_zyx_deg(quat_to_matrix(self.quat_wxyz))

    def compose(self, other: Pose) -> Pose:
        """Return self * other, where ``other`` is given in the frame of ``self``."""
        return Pose.from_frame(_frame_mul(self.frame, other.frame))

    def inverse(self) -> Pose:
        r, p = self.frame
        rt = transpose(r)
        x, y, z = mat_vec(rt, p)
        return Pose((-x, -y, -z), matrix_to_quat(rt))


@dataclass(frozen=True)
class Joint:
    name: str
    origin: Frame
    axis: Vec3
    min_rad: float
    max_rad: float
    max_vel_rad_s: float


@dataclass(frozen=True)
class SolverSettings:
    position_tolerance_mm: float
    orientation_tolerance_deg: float
    max_iterations: int
    restart_count: int
    near_seed_deg: float
    limit_tolerance_deg: float
    initial_damping: float
    duplicate_tolerance_deg: float


@dataclass(frozen=True)
class RobotKinematics:
    name: str
    source: str
    joints: tuple[Joint, ...]
    flange: Frame
    ready_rad: tuple[float, ...]
    solver: SolverSettings

    def limit_violations(self, q_rad: Sequence[float]) -> list[str]:
        """Describe every joint outside its range; empty when all are inside."""
        tol = math.radians(self.solver.limit_tolerance_deg)
        return [
            f"{j.name} = {math.degrees(q):.2f} deg outside "
            f"[{math.degrees(j.min_rad):.0f}, {math.degrees(j.max_rad):.0f}] deg"
            for j, q in zip(self.joints, q_rad)
            if not j.min_rad - tol <= q <= j.max_rad + tol
        ]


@dataclass(frozen=True)
class IkResult:
    """Outcome of ik(); truthy only when a solution inside the limits was found."""

    q_rad: tuple[float, ...] | None
    reason: str | None = None
    detail: str = ""

    @property
    def ok(self) -> bool:
        return self.q_rad is not None

    def __bool__(self) -> bool:
        return self.ok


def _load_frame(xyz_mm: Sequence[float], rpy_deg: Sequence[float]) -> Frame:
    roll, pitch, yaw = rpy_deg
    x, y, z = (float(v) for v in xyz_mm)
    return zyx_deg_to_matrix(yaw, pitch, roll), (x, y, z)


@lru_cache(maxsize=1)
def load_kinematics() -> dict[str, RobotKinematics]:
    """All robots of config/robot_kinematics.json by name."""
    data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    solver = SolverSettings(**data["ik_solver"])
    return {
        name: RobotKinematics(
            name=name,
            source=info["source"],
            joints=tuple(
                Joint(
                    name=j["name"],
                    origin=_load_frame(j["origin_xyz_mm"], j["origin_rpy_deg"]),
                    axis=tuple(float(v) for v in j["axis"]),  # type: ignore[arg-type]
                    min_rad=math.radians(j["min_deg"]),
                    max_rad=math.radians(j["max_deg"]),
                    max_vel_rad_s=math.radians(j["max_vel_deg_s"]),
                )
                for j in info["joints"]
            ),
            ready_rad=tuple(math.radians(v) for v in info["ready_deg"]),
            flange=_load_frame(info["flange"]["xyz_mm"], info["flange"]["rpy_deg"]),
            solver=solver,
        )
        for name, info in data["robots"].items()
    }


def get_robot(robot: str | RobotKinematics) -> RobotKinematics:
    if isinstance(robot, RobotKinematics):
        return robot
    robots = load_kinematics()
    if robot not in robots:
        raise KeyError(f"no kinematic parameters for robot '{robot}'; known: {sorted(robots)}")
    return robots[robot]


# ---------------------------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------------------------


def _frame_mul(a: Frame, b: Frame) -> Frame:
    p = mat_vec(a[0], b[1])
    return mat_mul(a[0], b[0]), (a[1][0] + p[0], a[1][1] + p[1], a[1][2] + p[2])


def _chain(robot: RobotKinematics, q: Sequence[float]) -> tuple[Frame, list[tuple[Vec3, Vec3]]]:
    """Flange frame plus (axis direction, axis point) of every joint in the base frame."""
    t: Frame = (_IDENTITY, (0.0, 0.0, 0.0))
    axes: list[tuple[Vec3, Vec3]] = []
    for joint, angle in zip(robot.joints, q):
        r, p = _frame_mul(t, joint.origin)
        axes.append((mat_vec(r, joint.axis), p))
        t = (mat_mul(r, axis_angle_matrix(joint.axis, angle)), p)
    return _frame_mul(t, robot.flange), axes


def axis_points(robot: str | RobotKinematics, q_rad: Sequence[float]) -> list[Vec3]:
    """Return a point on every joint axis (the joint origin) in the base frame, in mm."""
    rob = get_robot(robot)
    _check_length(rob, q_rad, "joint values")
    return [point for _, point in _chain(rob, q_rad)[1]]


def joint_axes(robot: str | RobotKinematics, q_rad: Sequence[float]) -> list[tuple[Vec3, Vec3]]:
    """Return direction and one point of every joint axis in the base frame."""
    rob = get_robot(robot)
    _check_length(rob, q_rad, "joint values")
    return _chain(rob, q_rad)[1]


def link_frames(robot: str | RobotKinematics, q_rad: Sequence[float]) -> list[Frame]:
    """Return the frame of the base and of every link after its joint has turned."""
    rob = get_robot(robot)
    _check_length(rob, q_rad, "joint values")
    frames: list[Frame] = [(_IDENTITY, (0.0, 0.0, 0.0))]
    for joint, angle in zip(rob.joints, q_rad):
        rotation, origin = _frame_mul(frames[-1], joint.origin)
        frames.append((mat_mul(rotation, axis_angle_matrix(joint.axis, angle)), origin))
    return frames


def arm_configuration(
    robot: str | RobotKinematics, q_rad: Sequence[float]
) -> tuple[bool, bool, bool]:
    """
    Shoulder, elbow and wrist side of a posture, without vendor-specific numbering.

    Two postures with equal values belong to the same arm configuration: the wrist is
    on the same side of axis 1, the elbow bends the same way and axis 5 has the same sign.
    """
    rob = get_robot(robot)
    _check_length(rob, q_rad, "joint values")
    axes = _chain(rob, q_rad)[1]
    (dir1, _), (dir2, shoulder), (_, elbow), _, (_, wrist), _ = axes
    forward = _cross(dir2, dir1)
    upper = [b - a for a, b in zip(shoulder, elbow)]
    lower = [b - a for a, b in zip(elbow, wrist)]
    to_wrist = [b - a for a, b in zip(axes[0][1], wrist)]
    return (
        sum(a * b for a, b in zip(to_wrist, forward)) >= 0.0,
        sum(a * b for a, b in zip(_cross(upper, lower), dir2)) >= 0.0,
        math.sin(q_rad[4]) >= 0.0,
    )


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _check_length(robot: RobotKinematics, q: Sequence[float], what: str) -> None:
    if len(q) != len(robot.joints):
        raise ValueError(f"{robot.name} needs {len(robot.joints)} {what}, got {len(q)}")


def fk(robot: str | RobotKinematics, q_rad: Sequence[float], tool: Pose | None = None) -> Pose:
    """Pose of the flange, or of the TCP when ``tool`` is given. Limits are not checked."""
    rob = get_robot(robot)
    _check_length(rob, q_rad, "joint values")
    flange = Pose.from_frame(_chain(rob, q_rad)[0])
    return flange.compose(tool) if tool is not None else flange


# ---------------------------------------------------------------------------
# Inverse kinematics
# ---------------------------------------------------------------------------


def _solve_linear(a: list[list[float]], b: list[float]) -> list[float] | None:
    """Gaussian elimination with partial pivoting."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-300:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        for r in range(col + 1, n):
            f = m[r][col] / m[col][col]
            if f:
                for c in range(col, n + 1):
                    m[r][c] -= f * m[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][c] * x[c] for c in range(r + 1, n))) / m[r][r]
    return x


def _error(target: Frame, current: Frame) -> list[float]:
    rot = rotation_vector(mat_mul(target[0], transpose(current[0])))
    return [(t - c) / _MM_PER_M for t, c in zip(target[1], current[1])] + list(rot)


def _refine(rob: RobotKinematics, target: Frame, seed: Sequence[float]) -> list[float] | None:
    """Levenberg-Marquardt from one start value; None when it does not converge."""
    s = rob.solver
    pos_tol = s.position_tolerance_mm / _MM_PER_M
    rot_tol = math.radians(s.orientation_tolerance_deg)
    n = len(rob.joints)
    q = [float(v) for v in seed]
    damping = s.initial_damping
    current, axes = _chain(rob, q)
    err = _error(target, current)
    cost = sum(e * e for e in err)
    for _ in range(s.max_iterations):
        if math.hypot(*err[:3]) <= pos_tol and math.hypot(*err[3:]) <= rot_tol:
            return q
        px, py, pz = current[1]
        cols = []
        for (ax, ay, az), (ox, oy, oz) in axes:
            dx, dy, dz = (px - ox) / _MM_PER_M, (py - oy) / _MM_PER_M, (pz - oz) / _MM_PER_M
            cols.append((ay * dz - az * dy, az * dx - ax * dz, ax * dy - ay * dx, ax, ay, az))
        jtj = [[sum(a * b for a, b in zip(cols[i], cols[j])) for j in range(n)] for i in range(n)]
        jte = [sum(a * b for a, b in zip(cols[i], err)) for i in range(n)]
        while True:
            damped = [
                [jtj[i][j] + (damping if i == j else 0.0) for j in range(n)] for i in range(n)
            ]
            step = _solve_linear(damped, jte)
            if step is not None:
                trial = [a + b for a, b in zip(q, step)]
                frame, trial_axes = _chain(rob, trial)
                trial_err = _error(target, frame)
                trial_cost = sum(e * e for e in trial_err)
                if trial_cost < cost:
                    break
            damping = max(damping, 1e-12) * 10.0
            if damping > 1e6:
                return None
        q, current, axes, err, cost = trial, frame, trial_axes, trial_err, trial_cost
        damping *= 0.1
    return None


def _wrap_near(joint: Joint, value: float, near: float, tol: float) -> float:
    """Return the 2*pi equivalent in the limits closest to ``near``, else closest to the range."""
    base = value - 2.0 * math.pi * round((value - near) / (2.0 * math.pi))
    options = [base + 2.0 * math.pi * k for k in range(-2, 3)]
    inside = [v for v in options if joint.min_rad - tol <= v <= joint.max_rad + tol]
    if inside:
        return min(inside, key=lambda v: abs(v - near))
    return min(options, key=lambda v: max(joint.min_rad - v, v - joint.max_rad))


def _halton(index: int, base: int) -> float:
    result, fraction = 0.0, 1.0
    while index:
        fraction /= base
        index, digit = divmod(index, base)
        result += digit * fraction
    return result


@lru_cache(maxsize=None)
def _restart_seeds(name: str) -> tuple[tuple[float, ...], ...]:
    rob = load_kinematics()[name]
    return tuple(
        tuple(
            j.min_rad + (j.max_rad - j.min_rad) * _halton(i, base)
            for j, base in zip(rob.joints, _HALTON_BASES)
        )
        for i in range(1, rob.solver.restart_count + 1)
    )


def _distance(a: Sequence[float], b: Sequence[float]) -> float:
    return max(abs(x - y) for x, y in zip(a, b))


def _solutions(
    rob: RobotKinematics, target: Frame, near: Sequence[float], starts: Sequence[Sequence[float]]
) -> list[tuple[float, ...]]:
    """Distinct converged solutions, wrapped towards ``near``, inside or outside the limits."""
    tol = math.radians(rob.solver.limit_tolerance_deg)
    dup = math.radians(rob.solver.duplicate_tolerance_deg)
    found: list[tuple[float, ...]] = []
    for start in starts:
        q = _refine(rob, target, start)
        if q is None:
            continue
        wrapped = tuple(_wrap_near(j, v, n, tol) for j, v, n in zip(rob.joints, q, near))
        if all(_distance(wrapped, other) > dup for other in found):
            found.append(wrapped)
    return found


def _flange_target(pose: Pose, tool: Pose | None) -> Frame:
    return (pose.compose(tool.inverse()) if tool is not None else pose).frame


def ik_all(
    robot: str | RobotKinematics,
    pose: Pose,
    tool: Pose | None = None,
    near: Sequence[float] | None = None,
) -> list[tuple[float, ...]]:
    """
    All solutions inside the joint limits that the restarts find.

    There is at most one per 2*pi family, the one closest to ``near`` (default: zero).
    """
    rob = get_robot(robot)
    near = near if near is not None else [0.0] * len(rob.joints)
    found = _solutions(rob, _flange_target(pose, tool), near, _restart_seeds(rob.name))
    return [q for q in found if not rob.limit_violations(q)]


def ik(
    robot: str | RobotKinematics, pose: Pose, seed: Sequence[float], tool: Pose | None = None
) -> IkResult:
    """
    Joint angles that put the TCP on ``pose``, as close to ``seed`` as possible.

    The branch next to the seed is preferred. Only when it does not exist or
    breaks a limit are other branches searched, and the closest one is returned.
    """
    rob = get_robot(robot)
    _check_length(rob, seed, "seed values")
    target = _flange_target(pose, tool)
    near = math.radians(rob.solver.near_seed_deg)
    found = _solutions(rob, target, seed, [seed])
    if found and not rob.limit_violations(found[0]) and _distance(found[0], seed) <= near:
        return IkResult(found[0])
    found += _solutions(rob, target, seed, _restart_seeds(rob.name))
    inside = [q for q in found if not rob.limit_violations(q)]
    if inside:
        return IkResult(min(inside, key=lambda q: _distance(q, seed)))
    x, y, z = target[1]
    where = f"{rob.name} flange at ({x:.1f}, {y:.1f}, {z:.1f}) mm"
    if not found:
        return IkResult(
            None, UNREACHABLE, f"{where}: outside the work envelope, no joint solution found"
        )
    best = min(found, key=lambda q: len(rob.limit_violations(q)))
    return IkResult(
        None,
        JOINT_LIMITS,
        f"{where}: every solution breaks a limit, e.g. {'; '.join(rob.limit_violations(best))}",
    )
