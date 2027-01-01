# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Limits that a task sets for the motions and the loads of its program, read from the Task IR."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from enfield_watchdog_static.rules.task_limits import Zone, read_zone
from enfield_watchdog_static.rules.task_reader import finite_number

Vector = tuple[float, float, float]


@dataclass(frozen=True)
class HalfSpace:
    """A point is inside when its product with the normal is not larger than the offset in mm."""

    normal: Vector
    offset_mm: float


@dataclass(frozen=True)
class Cone:
    """Directions in which the Z axis of the tool must not point."""

    axis: Vector
    half_angle_deg: float
    label: str


@dataclass(frozen=True)
class TaskEnvelope:
    """An empty envelope stands for a program without a task."""

    safeguarded_space: tuple[HalfSpace, ...] = ()
    forbidden_cones: tuple[Cone, ...] = ()
    active_zone: Zone | None = None
    """Where the arc or the laser may be on."""
    max_active_speed_mm_s: float | None = None
    min_load_kg: float | None = None
    max_load_kg: float | None = None
    max_cog_mm: float | None = None


def _vector(values: Any) -> Vector:
    x, y, z = map(float, values)
    return (x, y, z)


def task_envelope(task: dict[str, Any]) -> TaskEnvelope:
    """Read the envelope. What the task does not state sets no limit here."""
    safety = task.get("safety_requirements") or {}
    activation = (task.get("tool") or {}).get("activation_constraints") or {}
    load = safety.get("tool_payload") or {}
    return TaskEnvelope(
        safeguarded_space=tuple(
            HalfSpace(_vector(part["normal"]), float(part["offset"]))
            for part in (safety.get("safeguarded_space") or {}).get("halfspaces") or ()
        ),
        forbidden_cones=tuple(
            Cone(_vector(cone["axis"]), float(cone["half_angle_deg"]), str(cone.get("label") or f"cone {i}"))
            for i, cone in enumerate(safety.get("forbidden_orientation_cones") or (), 1)
        ),
        active_zone=read_zone(activation.get("active_zone")),
        max_active_speed_mm_s=finite_number(activation.get("max_speed_during_active_mm_s")),
        min_load_kg=finite_number(load.get("mass_min_kg")),
        max_load_kg=finite_number(load.get("mass_max_kg")),
        max_cog_mm=finite_number(load.get("cog_radius_max_mm")),
    )
