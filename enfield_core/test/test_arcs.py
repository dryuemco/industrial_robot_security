# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Tests for the points of a circular motion."""

import math

import pytest

from enfield_core.arcs import arc_points


def test_a_half_circle_goes_through_the_point_on_the_way():
    points = arc_points((100.0, 0.0, 50.0), (0.0, 100.0, 50.0), (-100.0, 0.0, 50.0))
    assert all(math.hypot(x, y) == pytest.approx(100.0) for x, y, _ in points)
    assert all(z == pytest.approx(50.0) for _, _, z in points)
    assert min(math.dist(point, (0.0, 100.0, 50.0)) for point in points) < 3.0
    assert points[-1] == pytest.approx((-100.0, 0.0, 50.0), abs=1e-9)


def test_the_long_way_round_is_taken_when_the_point_on_the_way_lies_there():
    points = arc_points((100.0, 0.0, 0.0), (0.0, 0.0, -100.0), (0.0, 0.0, 100.0))
    assert min(z for _, _, z in points) == pytest.approx(-100.0, abs=0.2)


def test_an_arc_can_dip_below_all_three_points():
    low = min(z for _, _, z in arc_points((0.0, 0.0, 50.0), (20.0, 0.0, 20.0), (200.0, 0.0, 50.0)))
    assert low == pytest.approx(-14.66, abs=0.05)


@pytest.mark.parametrize("angle,end", [
    (90.0, (0.0, 100.0, 0.0)),
    (-90.0, (0.0, -100.0, 0.0)),
    (1440.0, (100.0, 0.0, 0.0)),
])
def test_a_given_angle_replaces_the_end(angle: float, end: tuple):
    points = arc_points((100.0, 0.0, 0.0), (0.0, 100.0, 0.0), (-100.0, 0.0, 0.0), angle)
    assert points[-1] == pytest.approx(end, abs=1e-9)
    assert len(points) <= 120


@pytest.mark.parametrize("via,end", [
    ((1.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
])
def test_points_on_a_line_make_no_circle(via: tuple, end: tuple):
    assert arc_points((0.0, 0.0, 0.0), via, end) == []
