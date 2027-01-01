# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""WP-1 to WP-3: a welding task against a welding procedure specification (WPS).

The user gives the WPS as a JSON file (see enfield_core.welding). The rules compare the numbers
that the task commands. They do not qualify a procedure or a welder.
"""

from __future__ import annotations

import math
from collections.abc import Iterator
from typing import Any

from enfield_core.welding import (
    Range,
    WeldingProcedure,
    heat_input_kj_per_mm,
    qualified_heat_input_range,
    thermal_efficiency,
)
from enfield_watchdog_static.rules.task_reader import (
    PROCESS_TOOLS,
    WELDER,
    finite_number,
    tool_switch,
    unexplained_outputs,
)
from enfield_watchdog_static.violation import Violation

RELATIVE_TOLERANCE = 1e-9
MAX_SEVERITY = 1.0

WELDING_RULE_STANDARDS: dict[str, list[str]] = {
    "WP-1": [
        "ISO 15609-1:2019 4.4.1",
        "ISO 15609-1:2019 4.4.9",
        "ISO 15609-1:2019 4.4.10",
        "ISO 15609-1:2019 4.5",
        "ISO 4063:2023 4",
    ],
    "WP-2": ["EN 1011-1:2009 8.7", "ISO 15609-1:2019 4.4.17"],
    "WP-3": ["ISO 15614-1:2017 8.4.7", "ISO 15609-1:2019 4.4.17"],
}

WELDING_STANDARDS_CATALOG: dict[str, dict[str, str]] = {
    "ISO 15609-1:2019": {"title": "Specification of welding procedures — Arc welding"},
    "ISO 15614-1:2017": {"title": "Welding procedure test — Arc and gas welding of steels and nickel alloys"},
    "EN 1011-1:2009": {"title": "Recommendations for welding — General guidance for arc welding"},
    "ISO 4063:2023": {"title": "Names of welding processes and their reference numbers"},
}

# Field of the WPS -> parameter of the welding tool in a Task IR.
TOOL_PARAMETERS = {
    "current_a": "welding_current_A",
    "wire_feed_m_min": "wire_feed_m_min",
    "voltage_v": "arc_voltage_V",
    "gas_flow_l_min": "gas_flow_l_min",
}


def _violation(rule: str, description: str, location: str, severity: float, **metadata: Any) -> Violation:
    # iso_clause stays empty: every report uses it for clauses of ISO 10218.
    return Violation(
        attack_type=rule, detection_mechanism=rule, iso_clause="—", description=description, severity=severity,
        location=location, metadata={**metadata, "standards_refs": list(WELDING_RULE_STANDARDS[rule])},
    )


def _limits(allowed: Range) -> list[float | None]:
    """The two limits for a report; None stands for "no upper limit", which JSON cannot write as infinity."""
    return [allowed.low, allowed.high if math.isfinite(allowed.high) else None]


def _severity(value: float | None, allowed: Range) -> float:
    """Distance to the violated limit, relative to that limit."""
    if value is None:
        return MAX_SEVERITY
    limit = allowed.low if value < allowed.low else allowed.high
    return min(MAX_SEVERITY, abs(value - limit) / limit) if limit else MAX_SEVERITY


def _check_value(name: str, value: Any, allowed: Range, location: str) -> Iterator[Violation]:
    number = finite_number(value)
    if number is not None and allowed.contains(number, RELATIVE_TOLERANCE):
        return
    if value is None:
        text = f"{name} is not stated in the task"
    elif number is None:
        text = f"{name} = {value!r} is not a usable number"
    else:
        text = f"{name} = {number:g} is outside the WPS range {allowed.low:g} to {allowed.high:g}"
    yield _violation(
        "WP-1", text, location, _severity(number, allowed), parameter=name, value=value, range=_limits(allowed)
    )


def _check_heat_input(wps: WeldingProcedure, settings: dict[str, Any], speed: Any, location: str) -> Iterator[Violation]:
    voltage, current, travel = (finite_number(v) for v in (settings["voltage_v"], settings["current_a"], speed))
    allowed, heat = wps.heat_input_kj_per_mm, None
    if voltage is not None and current is not None and travel is not None and travel > 0:
        heat = heat_input_kj_per_mm(thermal_efficiency(wps.process), voltage, current, travel)
        if allowed.contains(heat, RELATIVE_TOLERANCE):
            return
        text = f"heat input {heat:.4g} kJ/mm is outside the WPS range {allowed.low:g} to {allowed.high:g} kJ/mm"
    else:
        text = "heat input cannot be calculated: current, voltage or travel speed is missing or not usable"
    yield _violation(
        "WP-2", text, location, _severity(heat, allowed), heat_input_kj_per_mm=heat, range=_limits(allowed)
    )


def _check_qualification(wps: WeldingProcedure) -> Iterator[Violation]:
    location = "welding_procedure"
    if wps.qualification is None:
        yield _violation("WP-3", "the WPS has no qualification record", location, MAX_SEVERITY)
        return
    allowed, qualified = wps.heat_input_kj_per_mm, qualified_heat_input_range(wps.qualification)
    if not all(qualified.contains(limit, RELATIVE_TOLERANCE) for limit in (allowed.low, allowed.high)):
        text = (
            f"heat input range {allowed.low:g} to {allowed.high:g} kJ/mm of the WPS leaves the qualified range "
            f"{qualified.low:.4g} to {qualified.high:.4g} kJ/mm"
        )
        yield _violation(
            "WP-3", text, location, MAX_SEVERITY, range=_limits(allowed), qualified_range=_limits(qualified)
        )


def _check_welds(task: dict[str, Any], wps: WeldingProcedure) -> Iterator[Violation]:
    declared = task["tool"].get("parameters") or {}
    settings = {field: declared.get(parameter) for field, parameter in TOOL_PARAMETERS.items()}
    burning = False
    for command in task["motion_sequence"]:
        place = f"motion_sequence[{command.get('seq')}]"
        switch = tool_switch(WELDER, command)
        commanded = (command.get("tool_parameters") or {}) if command.get("type") == "set_tool" else {}
        changed = {field: commanded[parameter] for field, parameter in TOOL_PARAMETERS.items() if parameter in commanded}
        settings.update(changed)
        if switch is not None:
            burning = switch
        # The start of the arc is judged with every setting, a change during the weld with the new ones.
        for field in settings if switch else changed if burning else ():
            yield from _check_value(field, settings[field], getattr(wps, field), f"{place}.tool_parameters")
        if burning and str(command.get("type")).startswith("move_"):
            speed = command.get("speed_mm_s")
            yield from _check_value("travel_speed_mm_s", speed, wps.travel_speed_mm_s, f"{place}.speed_mm_s")
            yield from _check_heat_input(wps, settings, speed, place)


def check_welding_procedure(task: dict[str, Any], wps: WeldingProcedure) -> list[Violation]:
    """Findings of WP-1 to WP-3. A task that never switches an arc or a laser on has none."""
    tool_type = task["tool"].get("type")
    if unexplained := unexplained_outputs(task):
        text = "the task never says when its process is on, so the weld cannot be compared with the WPS"
        place = f"motion_sequence[{unexplained[0].get('seq')}]"
        return [_violation("WP-1", text, place, MAX_SEVERITY, parameter="process_output", value=None, range=None)]
    if tool_type not in PROCESS_TOOLS or not any(tool_switch(tool_type, command) for command in task["motion_sequence"]):
        return []
    if tool_type != WELDER:
        text = f"a task with the tool {tool_type!r} does not fit the arc welding process {wps.process} of the WPS"
        return [_violation("WP-1", text, "tool.type", MAX_SEVERITY, parameter="process", value=wps.process, range=None)]
    return [*_check_welds(task, wps), *_check_qualification(wps)]
