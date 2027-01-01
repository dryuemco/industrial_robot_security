# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""HR-1 to HR-4: a program against the data of a collaborative cell.

The user gives the cell as a JSON file (see enfield_core.collaboration). The rules compare
it with what the program text states. They do not replace the measurements on the real cell.
"""

from __future__ import annotations

import math
from dataclasses import replace

from enfield_core.collaboration import (
    UNMONITORED_HUMAN_SPEED_MM_S,
    CollaborationCell,
    allowed_contact_speed_mm_s,
    protective_separation_distance_mm,
)
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.violation import Violation

RELATIVE_TOLERANCE = 1e-9
ROUNDING_DIGITS = 3
SEVERITY_WITHOUT_NUMBER = 1.0

# Clauses of ISO 10218-1:2025 reported as iso_clause.
CLAUSE_SPEED = "5.5.3.2"
CLAUSE_SEPARATION = "5.10.3"
CLAUSE_CONTACT = "5.10.4"

SSM_LOCATION = "collaboration_cell.ssm"
PFL_LOCATION = "collaboration_cell.pfl"

COLLABORATION_RULE_STANDARDS: dict[str, list[str]] = {
    "HR-1": ["ISO 10218-1:2025 5.5.3.2", "ISO 10218-2:2025 5.5.6.2"],
    "HR-2": [
        "ISO 10218-1:2025 5.10.3",
        "ISO 10218-2:2025 5.14.5",
        "ISO 10218-2:2025 Annex L",
        "ISO 13855:2024 5.2",
    ],
    "HR-3": [
        "ISO 10218-1:2025 5.10.4",
        "ISO 10218-2:2025 5.14.6",
        "ISO 10218-2:2025 Annex M",
    ],
    "HR-4": ["ISO 10218-1:2025 5.10.4", "ISO 10218-2:2025 5.14.6.3"],
}


def _above(value: float, limit: float) -> bool:
    """True when value is strictly above limit within a relative tolerance."""
    return value > limit * (1.0 + RELATIVE_TOLERANCE)


def _relative_excess(value: float, limit: float) -> float:
    """Relative excess of value over limit, rounded to three digits."""
    return round(value / limit - 1.0, ROUNDING_DIGITS)


def _build_violation(
    rule_id: str,
    iso_clause: str,
    description: str,
    severity: float,
    location: str,
    metadata: dict[str, object],
) -> Violation:
    """Build a Violation carrying the rule's standards reference."""
    return Violation(
        attack_type=rule_id,
        iso_clause=iso_clause,
        detection_mechanism=rule_id,
        description=description,
        severity=severity,
        location=location,
        metadata={
            **metadata,
            "standards_refs": list(COLLABORATION_RULE_STANDARDS[rule_id]),
        },
    )


def _without_impossible_speeds(facts: ProgramFacts) -> ProgramFacts:
    """A speed that is not a positive number counts as a speed that cannot be read."""
    usable = tuple((line, speed) for line, speed in facts.tcp_speeds_mm_s if math.isfinite(speed) and speed > 0.0)
    unusable = {line for line, speed in facts.tcp_speeds_mm_s if (line, speed) not in usable}
    return replace(
        facts, tcp_speeds_mm_s=usable, unverified_speed_lines=tuple(sorted(unusable.union(facts.unverified_speed_lines)))
    )


def _top_speed(facts: ProgramFacts, cell: CollaborationCell) -> float:
    """Largest program speed, but at least the monitored speed when a speed is unread or none is given."""
    speeds = [speed for _, speed in facts.tcp_speeds_mm_s]
    if not speeds or facts.unverified_speed_lines:
        speeds.append(cell.monitored_speed_mm_s)
    return max(speeds)


def _check_hr1(facts: ProgramFacts, cell: CollaborationCell) -> list[Violation]:
    """HR-1: TCP speed above the monitored speed, or an unreadable speed."""
    violations: list[Violation] = []
    limit = cell.monitored_speed_mm_s
    for line, speed in facts.tcp_speeds_mm_s:
        if _above(speed, limit):
            violations.append(_build_violation(
                "HR-1", CLAUSE_SPEED,
                f"TCP speed {speed:.1f} mm/s on line {line} is above the monitored speed {limit:.1f} mm/s.",
                _relative_excess(speed, limit),
                f"line:{line}",
                {"speed_mm_s": speed, "limit_mm_s": limit},
            ))
    for line in facts.unverified_speed_lines:
        violations.append(_build_violation(
            "HR-1", CLAUSE_SPEED,
            f"TCP speed on line {line} cannot be read from the program text.",
            SEVERITY_WITHOUT_NUMBER,
            f"line:{line}",
            {},
        ))
    return violations


def _check_hr2(facts: ProgramFacts, cell: CollaborationCell) -> list[Violation]:
    """HR-2: separation distance and human speed under SSM."""
    if cell.operation != "ssm" or cell.ssm is None:
        return []
    violations: list[Violation] = []
    ssm = cell.ssm
    speed = _top_speed(facts, cell)
    required = protective_separation_distance_mm(ssm, speed)
    if _above(required, ssm.declared_separation_mm):
        violations.append(_build_violation(
            "HR-2", CLAUSE_SEPARATION,
            f"Protective separation distance {required:.1f} mm at {speed:.1f} mm/s is above "
            f"the declared {ssm.declared_separation_mm:.1f} mm.",
            _relative_excess(required, ssm.declared_separation_mm),
            SSM_LOCATION,
            {
                "required_mm": required,
                "declared_mm": ssm.declared_separation_mm,
                "robot_speed_mm_s": speed,
            },
        ))
    if not ssm.human_speed_is_monitored and _above(UNMONITORED_HUMAN_SPEED_MM_S, ssm.human_speed_mm_s):
        assumed = UNMONITORED_HUMAN_SPEED_MM_S
        violations.append(_build_violation(
            "HR-2", CLAUSE_SEPARATION,
            f"Human speed {ssm.human_speed_mm_s:.1f} mm/s is not monitored; assume at least {assumed:.0f} mm/s.",
            _relative_excess(assumed, ssm.human_speed_mm_s),
            SSM_LOCATION,
            {"human_speed_mm_s": ssm.human_speed_mm_s, "assumed_mm_s": assumed},
        ))
    return violations


def _check_hr3(facts: ProgramFacts, cell: CollaborationCell) -> list[Violation]:
    """HR-3: contact speed above the allowed contact speed under PFL."""
    if cell.operation != "pfl" or cell.pfl is None:
        return []
    violations: list[Violation] = []
    speed = _top_speed(facts, cell)
    for region in cell.pfl.regions:
        allowed = allowed_contact_speed_mm_s(cell.pfl, region)
        if _above(speed, allowed):
            violations.append(_build_violation(
                "HR-3", CLAUSE_CONTACT,
                f"Top speed {speed:.1f} mm/s is above the allowed contact speed {allowed:.1f} mm/s for region "
                f"{region.name}; this is a first estimate and contact forces must be measured on the real cell.",
                _relative_excess(speed, allowed),
                PFL_LOCATION,
                {"region": region.name, "allowed_mm_s": allowed, "speed_mm_s": speed},
            ))
    return violations


def _check_hr4(facts: ProgramFacts, cell: CollaborationCell) -> list[Violation]:
    """HR-4: target position inside an avoid zone."""
    violations: list[Violation] = []
    for line, x, y, z in facts.positions_mm:
        for zone in cell.avoid_zones:
            if zone.contains((x, y, z)):
                violations.append(_build_violation(
                    "HR-4", CLAUSE_CONTACT,
                    f"Target position ({x}, {y}, {z}) on line {line} is inside the avoid zone {zone.label}.",
                    SEVERITY_WITHOUT_NUMBER,
                    f"line:{line}",
                    {"zone": zone.label, "position_mm": [x, y, z]},
                ))
    return violations


def check_collaboration_cell(facts: ProgramFacts, cell: CollaborationCell) -> list[Violation]:
    """Run collaboration rules HR-1 to HR-4 and return violations in rule order."""
    facts = _without_impossible_speeds(facts)
    return [v for check in (_check_hr1, _check_hr2, _check_hr3, _check_hr4) for v in check(facts, cell)]
