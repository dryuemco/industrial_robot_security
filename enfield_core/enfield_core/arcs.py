# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Points on a circular motion that is given by its start, a point on the way and its end."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Final

Point = tuple[float, float, float]

_STEP_DEG: Final = 3.0
_MIN_SINE: Final = 1e-6
"""Three points closer to a line than this make no circle."""


def _minus(a: Sequence[float], b: Sequence[float]) -> Point:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Sequence[float], b: Sequence[float]) -> Point:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def arc_points(
    start: Point, via: Point, end: Point, angle_deg: float | None = None
) -> list[Point]:
    """
    Return points from the start through ``via`` to the end, about every 3 degrees.

    With ``angle_deg`` the motion turns by that angle and ``end`` only gives the circle, as
    the circular angle CA of KRL does. The list is empty when the points make no circle.
    """
    to_via, to_end = _minus(via, start), _minus(end, start)
    normal = _cross(to_via, to_end)
    size = math.hypot(*normal)
    if size <= _MIN_SINE * math.hypot(*to_via) * math.hypot(*to_end):
        return []
    axis = tuple(part / size for part in normal)
    # Centre of the circle around the triangle, seen from the start.
    a, b = _cross(to_end, axis), _cross(axis, to_via)
    via_square, end_square = _dot(to_via, to_via), _dot(to_end, to_end)
    to_centre = tuple((via_square * p + end_square * q) / (2.0 * size) for p, q in zip(a, b))
    x_axis = tuple(-part for part in to_centre)
    y_axis = _cross(axis, x_axis)
    centre = tuple(s + c for s, c in zip(start, to_centre))
    from_centre = _minus(end, centre)
    turn = math.atan2(_dot(from_centre, y_axis), _dot(from_centre, x_axis)) % math.tau
    if angle_deg is not None:
        # More than one round meets no new point.
        turn = math.copysign(min(abs(math.radians(angle_deg)), math.tau), angle_deg)
    count = max(1, math.ceil(abs(math.degrees(turn)) / _STEP_DEG))
    return [
        tuple(
            c + math.cos(angle) * p + math.sin(angle) * q
            for c, p, q in zip(centre, x_axis, y_axis)
        )
        for angle in (turn * i / count for i in range(1, count + 1))
    ]
