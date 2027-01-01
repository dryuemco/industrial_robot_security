# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Separation distance and contact speed for collaborative robot cells.

ISO 13855:2024 and ISO 10218-2:2025 Annex L define the protective separation
distance; ISO 10218-2:2025 Annex M defines the allowed contact speed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from enfield_core.json_fields import JsonFields, read_json_object

EXAMPLES_DIR = Path(__file__).resolve().parent / "config" / "examples"
EXAMPLE_CELL_PATH = EXAMPLES_DIR / "collaboration_cell_example.json"

# Speed and separation monitoring, power and force limiting, hand-guided control.
OPERATIONS = ("ssm", "pfl", "hgc")
# Walking speed assumed when the speed of the person is not monitored.
UNMONITORED_HUMAN_SPEED_MM_S = 1600.0
MM_PER_M = 1000.0  # millimetres per metre
MOVING_MASS_SHARE = 0.5  # half of the robot's moving mass counts in a contact


@dataclass(frozen=True)
class SeparationInputs:
    """SSM inputs in mm and seconds (ISO 13855:2024, ISO 10218-2:2025 Annex L)."""

    declared_separation_mm: float
    human_speed_mm_s: float
    human_speed_is_monitored: bool
    reaction_time_s: float
    stopping_time_s: float
    stopping_distance_mm: float
    intrusion_distance_mm: float
    human_position_uncertainty_mm: float
    robot_position_uncertainty_mm: float


@dataclass(frozen=True)
class ContactRegion:
    """One contact region (N, N/mm, N/cm^2, cm^2; ISO 10218-2:2025 Annex M)."""

    name: str
    effective_mass_kg: float
    spring_constant_n_per_mm: float
    max_transient_force_n: float
    max_transient_pressure_n_per_cm2: float | None
    contact_area_cm2: float | None


@dataclass(frozen=True)
class ContactInputs:
    """PFL inputs in kg (ISO 10218-2:2025 Annex M)."""

    robot_moving_mass_kg: float
    payload_kg: float
    regions: tuple[ContactRegion, ...]


@dataclass(frozen=True)
class AvoidZone:
    """A keep-out zone; each range is low/high in mm, limits included."""

    label: str
    x_mm: tuple[float, float]
    y_mm: tuple[float, float]
    z_mm: tuple[float, float]

    def contains(self, xyz: tuple[float, float, float]) -> bool:
        """Return whether xyz is inside the zone, limits included."""
        x, y, z = xyz
        return (
            self.x_mm[0] <= x <= self.x_mm[1]
            and self.y_mm[0] <= y <= self.y_mm[1]
            and self.z_mm[0] <= z <= self.z_mm[1]
        )


@dataclass(frozen=True)
class CollaborationCell:
    """A validated collaborative robot cell."""

    cell_id: str
    status: str
    operation: str
    monitored_speed_mm_s: float
    ssm: SeparationInputs | None
    pfl: ContactInputs | None
    avoid_zones: tuple[AvoidZone, ...]


def _separation_inputs(data: Any, path: str) -> SeparationInputs:
    raw = JsonFields(data, SeparationInputs, path)
    return SeparationInputs(
        declared_separation_mm=raw.number("declared_separation_mm", above=0.0),
        human_speed_mm_s=raw.number("human_speed_mm_s", above=0.0),
        human_speed_is_monitored=raw.flag("human_speed_is_monitored"),
        reaction_time_s=raw.number("reaction_time_s", minimum=0.0),
        stopping_time_s=raw.number("stopping_time_s", minimum=0.0),
        stopping_distance_mm=raw.number("stopping_distance_mm", minimum=0.0),
        intrusion_distance_mm=raw.number("intrusion_distance_mm", minimum=0.0),
        human_position_uncertainty_mm=raw.number("human_position_uncertainty_mm", minimum=0.0),
        robot_position_uncertainty_mm=raw.number("robot_position_uncertainty_mm", minimum=0.0),
    )


def _contact_inputs(data: Any, path: str) -> ContactInputs:
    raw = JsonFields(data, ContactInputs, path)
    regions = _objects(raw, "regions")
    if not regions:
        raise ValueError(f"{path}regions must not be empty")
    return ContactInputs(
        robot_moving_mass_kg=raw.number("robot_moving_mass_kg", above=0.0),
        payload_kg=raw.number("payload_kg", minimum=0.0),
        regions=tuple(_contact_region(region, place) for place, region in regions),
    )


def _contact_region(data: Any, path: str) -> ContactRegion:
    raw = JsonFields(data, ContactRegion, path)
    pressure = raw.optional_number("max_transient_pressure_n_per_cm2", above=0.0)
    area = raw.optional_number("contact_area_cm2", above=0.0)
    if (pressure is None) != (area is None):
        raise ValueError(
            f"{path}max_transient_pressure_n_per_cm2 and {path}contact_area_cm2 belong together"
        )
    return ContactRegion(
        name=raw.text("name"),
        effective_mass_kg=raw.number("effective_mass_kg", above=0.0),
        spring_constant_n_per_mm=raw.number("spring_constant_n_per_mm", above=0.0),
        max_transient_force_n=raw.number("max_transient_force_n", above=0.0),
        max_transient_pressure_n_per_cm2=pressure,
        contact_area_cm2=area,
    )


def _avoid_zone(data: Any, path: str) -> AvoidZone:
    raw = JsonFields(data, AvoidZone, path)
    return AvoidZone(raw.text("label"), raw.pair("x_mm"), raw.pair("y_mm"), raw.pair("z_mm"))


def _objects(raw: JsonFields, key: str) -> list[tuple[str, Any]]:
    """List the entries of a list field, each with its place in the file."""
    if not isinstance(raw[key], list):
        raise ValueError(f"{raw.path}{key} must be a list")
    return [(f"{raw.path}{key}[{index}].", entry) for index, entry in enumerate(raw[key])]


def load_collaboration_cell(source: Path | str | dict[str, Any]) -> CollaborationCell:
    """Read a cell from a JSON file or a dict; a fault raises ValueError with the field name."""
    raw = JsonFields(read_json_object(source), CollaborationCell, optional=("schema_version",))
    operation = raw.text("operation")
    if operation not in OPERATIONS:
        raise ValueError(f"operation must be one of {list(OPERATIONS)}")
    if operation in ("ssm", "pfl") and raw[operation] is None:
        raise ValueError(f"{operation} is required for operation {operation}")
    return CollaborationCell(
        cell_id=raw.text("cell_id"),
        status=raw.text("status"),
        operation=operation,
        monitored_speed_mm_s=raw.number("monitored_speed_mm_s", above=0.0),
        ssm=None if raw["ssm"] is None else _separation_inputs(raw["ssm"], "ssm."),
        pfl=None if raw["pfl"] is None else _contact_inputs(raw["pfl"], "pfl."),
        avoid_zones=tuple(
            _avoid_zone(zone, place) for place, zone in _objects(raw, "avoid_zones")
        ),
    )


def protective_separation_distance_mm(ssm: SeparationInputs, robot_speed_mm_s: float) -> float:
    """
    Return the protective separation distance in mm (ISO 13855:2024, ISO 10218-2:2025 Annex L).

    A person whose speed is not monitored counts as walking at UNMONITORED_HUMAN_SPEED_MM_S
    or faster.
    """
    if not math.isfinite(robot_speed_mm_s) or robot_speed_mm_s < 0.0:
        raise ValueError("robot_speed_mm_s must be a finite number, at least 0")
    human_speed = ssm.human_speed_mm_s
    if not ssm.human_speed_is_monitored:
        human_speed = max(human_speed, UNMONITORED_HUMAN_SPEED_MM_S)
    separation_human = human_speed * (ssm.reaction_time_s + ssm.stopping_time_s)
    separation_robot = robot_speed_mm_s * ssm.reaction_time_s
    return (
        separation_human
        + separation_robot
        + ssm.stopping_distance_mm
        + ssm.intrusion_distance_mm
        + ssm.human_position_uncertainty_mm
        + ssm.robot_position_uncertainty_mm
    )


def effective_robot_mass_kg(moving_mass_kg: float, payload_kg: float) -> float:
    """Return the effective robot mass in kg: half of the moving mass plus the payload."""
    return MOVING_MASS_SHARE * moving_mass_kg + payload_kg


def reduced_mass_kg(a_kg: float, b_kg: float) -> float:
    """Return the reduced mass of two masses in kg."""
    return 1.0 / (1.0 / a_kg + 1.0 / b_kg)


def allowed_contact_speed_mm_s(pfl: ContactInputs, region: ContactRegion) -> float:
    """Return the allowed contact speed in mm/s (ISO 10218-2:2025 Annex M)."""
    robot_mass = effective_robot_mass_kg(pfl.robot_moving_mass_kg, pfl.payload_kg)
    mass = reduced_mass_kg(region.effective_mass_kg, robot_mass)
    stiffness = region.spring_constant_n_per_mm * MM_PER_M
    force = region.max_transient_force_n
    if (
        region.max_transient_pressure_n_per_cm2 is not None
        and region.contact_area_cm2 is not None
    ):
        pressure_force = region.max_transient_pressure_n_per_cm2 * region.contact_area_cm2
        force = min(force, pressure_force)
    speed_m_per_s = force / math.sqrt(mass * stiffness)
    return speed_m_per_s * MM_PER_M
