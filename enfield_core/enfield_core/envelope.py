# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Checks of a posture and a load against the body of the robot, standard library only.

    reach_excess_mm(robot, target, tool, reach_mm)  wrist centre beyond the reach
    collisions(robot, q, tool)                      links, tool and floor
    load_problems(robot, mass, cog, inertia)        payload diagram
    stopping_distance_mm(robot, q, speed, tool)     upper estimate for a STOP 1

Links are boxes, so contacts are reported early rather than late. Cell parts such as
tables and fixtures are not known here. Data and sources: config/robot_envelope.json.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

from enfield_core.kinematics import (
    Frame,
    Pose,
    RobotKinematics,
    Vec3,
    axis_points,
    fk,
    get_robot,
    joint_axes,
    link_frames,
    mat_vec,
)

CONFIG_PATH = Path(__file__).parent / "config" / "robot_envelope.json"
TOOL = "tool"


@dataclass(frozen=True)
class Box:
    """An oriented box: centre, axis directions and half lengths."""

    centre: Vec3
    axes: tuple[Vec3, Vec3, Vec3]
    half: Vec3

    def lowest_z(self) -> float:
        return self.centre[2] - sum(h * abs(a[2]) for h, a in zip(self.half, self.axes))


@lru_cache(maxsize=None)
def load_envelope(robot: str) -> dict[str, Any]:
    robots = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))["robots"]
    if robot not in robots:
        raise ValueError(f"no envelope data for robot '{robot}'")
    return robots[robot]


# ---------------------------------------------------------------------------
# Reach
# ---------------------------------------------------------------------------


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


@lru_cache(maxsize=None)
def _wrist_in_flange(robot: str) -> Vec3:
    """Wrist centre (origin of axis 5) in the flange frame; the same for every posture."""
    rob = get_robot(robot)
    zero = (0.0,) * len(rob.joints)
    return fk(rob, zero).inverse().compose(Pose(axis_points(rob, zero)[4])).xyz_mm


def reach_excess_mm(
    robot: str, target: Pose, tool: Pose, reach_mm: float, orientation_known: bool = True
) -> float:
    """
    Return by how much a TCP target lies beyond the reach; negative inside.

    The published reach of a KUKA arm is the distance from axis 1 to the wrist centre
    with the arm stretched out at shoulder height. The wrist centre can therefore be at
    most reach minus shoulder offset away from axis 2. Without a known orientation the
    result is the excess for the most favourable one.
    """
    rob = get_robot(robot)
    shoulder = axis_points(rob, (0.0,) * len(rob.joints))[1]
    offset = math.hypot(shoulder[0], shoulder[1])
    wrist = Pose(_wrist_in_flange(rob.name))
    x, y, z = target.xyz_mm
    slack = 0.0
    if orientation_known:
        x, y, z = target.compose(tool.inverse()).compose(wrist).xyz_mm
    else:
        slack = math.hypot(*tool.inverse().compose(wrist).xyz_mm)
    distance = math.hypot(math.hypot(x, y) - offset, z - shoulder[2])
    return distance - slack - (reach_mm - offset)


# ---------------------------------------------------------------------------
# Collisions
# ---------------------------------------------------------------------------


def _box(frame: Frame, low: Sequence[float], high: Sequence[float]) -> Box:
    rotation, origin = frame
    local = tuple((a + b) / 2.0 for a, b in zip(low, high))
    offset = mat_vec(rotation, local)
    axes = tuple(tuple(row[i] for row in rotation) for i in range(3))
    centre = tuple(o + d for o, d in zip(origin, offset))
    return Box(
        centre,  # type: ignore[arg-type]
        axes,  # type: ignore[arg-type]
        tuple((b - a) / 2.0 for a, b in zip(low, high)),  # type: ignore[arg-type]
    )


def body_boxes(robot: str | RobotKinematics, q_rad: Sequence[float], tool: Pose) -> dict[str, Box]:
    """Boxes around the links and around a tool that reaches from the flange to the TCP."""
    rob = get_robot(robot)
    data = load_envelope(rob.name)
    frames = link_frames(rob, q_rad)
    boxes = {b["name"]: _box(frames[b["frame"]], b["min_mm"], b["max_mm"]) for b in data["links"]}
    x, y, z = tool.xyz_mm
    width = data["tool_half_width_mm"]
    boxes[TOOL] = _box(
        fk(rob, q_rad).frame,
        (min(x, 0.0) - width, min(y, 0.0) - width, min(z, 0.0)),
        (max(x, 0.0) + width, max(y, 0.0) + width, max(z, 0.0)),
    )
    return boxes


def boxes_overlap(a: Box, b: Box, clearance_mm: float = 0.0) -> bool:
    """Separating axis test; True also when the boxes are closer than the clearance."""
    between = tuple(q - p for p, q in zip(a.centre, b.centre))
    candidates = [*a.axes, *b.axes, *(_cross(u, v) for u in a.axes for v in b.axes)]
    for axis in candidates:
        length = math.hypot(*axis)
        if length < 1e-9:
            continue
        extent = sum(h * abs(_dot(axis, d)) for box in (a, b) for h, d in zip(box.half, box.axes))
        if abs(_dot(axis, between)) > extent + clearance_mm * length:
            return False
    return True


def collisions(robot: str | RobotKinematics, q_rad: Sequence[float], tool: Pose) -> list[str]:
    """Pairs that are closer than the clearance, and moving parts too close to the floor."""
    rob = get_robot(robot)
    data = load_envelope(rob.name)
    boxes = body_boxes(rob, q_rad, tool)
    found = [
        f"{first} and {second}"
        for first, second in data["collision_pairs"]
        if boxes_overlap(boxes[first], boxes[second], data["clearance_mm"])
    ]
    fixed = ("base", "link_1")
    return found + [
        f"{name} and floor"
        for name, box in boxes.items()
        if name not in fixed and box.lowest_z() < data["floor_clearance_mm"]
    ]


# ---------------------------------------------------------------------------
# Load
# ---------------------------------------------------------------------------


def _load_curve(robot: str, mass_kg: float) -> dict[str, float] | None:
    """Curve of the next higher mass in the payload diagram."""
    curves = load_envelope(robot)["load"]["curves"]
    return next((c for c in curves if mass_kg <= c["mass_kg"]), None)


def max_cog_distance_mm(robot: str, mass_kg: float, lateral_mm: float = 0.0) -> float:
    """Largest distance of the load centre from the flange face; 0 when not permitted."""
    curve = _load_curve(robot, mass_kg)
    tolerance = load_envelope(robot)["load"]["reading_tolerance_mm"]
    if curve is None or lateral_mm > curve["lxy_mm"] - tolerance:
        return 0.0
    slope = (curve["lz_axis_mm"] - curve["lz_corner_mm"]) / curve["lxy_mm"]
    return curve["lz_axis_mm"] - slope * lateral_mm - tolerance


def load_problems(
    robot: str, mass_kg: float, cog_mm: Sequence[float], inertia_kg_m2: Sequence[float]
) -> list[str]:
    """Reasons why a load on the flange is outside the payload diagram."""
    data = load_envelope(robot)["load"]
    if mass_kg <= 0.0:
        return [f"load mass {mass_kg:g} kg is not positive"]
    if _load_curve(robot, mass_kg) is None:
        return [f"load mass {mass_kg:g} kg exceeds {data['curves'][-1]['mass_kg']:g} kg"]
    found = []
    lateral = math.hypot(cog_mm[0], cog_mm[1])
    limit = max_cog_distance_mm(robot, mass_kg, lateral)
    if abs(cog_mm[2]) > limit:
        found.append(
            f"load centre is {abs(cog_mm[2]):g} mm in front of the flange and {lateral:g} mm "
            f"beside its axis; {mass_kg:g} kg allows {limit:.0f} mm there"
        )
    if max(inertia_kg_m2) > data["inertia_max_kg_m2"]:
        found.append(
            f"moment of inertia {max(inertia_kg_m2):g} kg m2 exceeds {data['inertia_max_kg_m2']:g}"
        )
    return found


# ---------------------------------------------------------------------------
# Stopping
# ---------------------------------------------------------------------------


def stopping_distance_mm(
    robot: str | RobotKinematics,
    q_rad: Sequence[float],
    speed_rad_s: Sequence[float],
    tool: Pose,
) -> float:
    """
    Upper estimate of the TCP travel after a STOP 1, from the graphs for axes 1 to 3.

    Stopping angle grows with speed at least linearly, so a straight line through zero
    and the lowest published point is not below the real curve. The three axes are added
    as if they all moved the TCP the same way. Axes 4 to 6 have no published data and
    are left out.
    """
    rob = get_robot(robot)
    data = load_envelope(rob.name)["stopping"]
    tcp = fk(rob, q_rad, tool).xyz_mm
    low, high = data["override"]
    total = 0.0
    for (direction, point), joint, speed, (at_low, at_high) in zip(
        joint_axes(rob, q_rad), rob.joints, speed_rad_s, data["angle_deg"]
    ):
        share = abs(speed) / joint.max_vel_rad_s
        if share <= low:
            angle = at_low * share / low
        else:
            angle = at_low + (at_high - at_low) * (share - low) / (high - low)
        arm = _cross(direction, tuple(t - p for t, p in zip(tcp, point)))
        total += math.radians(angle) * math.hypot(*arm)
    return total
