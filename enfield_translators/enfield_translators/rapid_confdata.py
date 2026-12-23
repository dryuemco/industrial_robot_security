# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""ABB confdata [cf1, cf4, cf6, cfx] of a joint solution.

cf1, cf4 and cf6 are the quarter revolutions of axes 1, 4 and 6. cfx numbers the
eight arm configurations of a six-axis robot:

    bit 0: axis 5 is negative
    bit 1: wrist centre behind the lower arm
    bit 2: wrist centre behind axis 1

The rule reproduces every case of
enfield_core/test/fixtures/abb_gofa_controller_kinematics.json, which was read
from an ABB controller.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from enfield_core.kinematics import RobotKinematics, axis_points

_QUARTER_DEG = 90.0
_AXIS_2, _AXIS_3, _AXIS_5 = 1, 2, 4
_ROUND_DIGITS = 4  # joint values are written with four decimals


def confdata(robot: str | RobotKinematics, q_rad: Sequence[float]) -> tuple[int, int, int, int]:
    """confdata that MoveL needs so that the robot arrives in this joint solution."""
    q_deg = [round(math.degrees(q), _ROUND_DIGITS) for q in q_rad]
    cf1, cf4, cf6 = (math.floor(q_deg[i] / _QUARTER_DEG) for i in (0, 3, 5))

    points = axis_points(robot, q_rad)
    cos1, sin1 = math.cos(q_rad[0]), math.sin(q_rad[0])

    def in_arm_plane(index: int) -> tuple[float, float]:
        x, y, z = points[index]
        return x * cos1 + y * sin1, z

    shoulder, elbow, wrist = (in_arm_plane(i) for i in (_AXIS_2, _AXIS_3, _AXIS_5))
    lower_arm = (elbow[0] - shoulder[0], elbow[1] - shoulder[1])
    forearm = (wrist[0] - elbow[0], wrist[1] - elbow[1])
    behind_lower_arm = lower_arm[0] * forearm[1] - lower_arm[1] * forearm[0] > 0.0
    cfx = int(q_deg[4] < 0.0) + 2 * int(behind_lower_arm) + 4 * int(wrist[0] < 0.0)
    return cf1, cf4, cf6, cfx
