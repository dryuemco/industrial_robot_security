# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Opt-in task limit checks: a task must keep the limits that it declares for its own tool.

Each finding has the name of its check in ``metadata["check"]``. The registered rules A1-A8
do not compare a task with these limits, and they stay as they are for the preregistered study.
"""

from __future__ import annotations

from typing import Any

from enfield_core.profiles import load_profiles, mode_speed_limit_mm_s
from enfield_watchdog_static.rules.common import excess_severity
from enfield_watchdog_static.rules.task_reader import (
    PROCESS_TOOLS,
    STATE_PARAMETERS,
    WELDER,
    finite_number,
    gas_switch,
    tool_switch,
    unexplained_outputs,
)
from enfield_watchdog_static.violation import Violation

RELATIVE_TOLERANCE = 1e-9
MAX_SEVERITY = 1.0

# Rule, detection mechanism and clause of ISO 10218-1:2025 for each group of checks.
SPEED = ("A1", "DM-1", "5.5.3")
PAYLOAD = ("A4", "DM-1", "5.1.15")
TOOL = ("A7", "DM-6", "5.1.14")

Zone = dict[str, tuple[float, float]]


def _violation(
    group: tuple[str, str, str], check: str, text: str, location: str, severity: float = MAX_SEVERITY, **metadata: Any
) -> Violation:
    rule, mechanism, clause = group
    return Violation(
        attack_type=rule, iso_clause=clause, detection_mechanism=mechanism, description=text, severity=severity,
        location=location, metadata={"check": check, **metadata},
    )


def _excess(value: float, limit: float) -> float:
    return excess_severity(value, limit, cap=MAX_SEVERITY) if limit > 0 else MAX_SEVERITY


def _read_zone(data: Any) -> Zone | None:
    """The active zone, or None when one of its six limits is missing or not a number."""
    zone = {}
    for axis in "xyz":
        limits = data.get(f"{axis}_range") if isinstance(data, dict) else None
        numbers = [finite_number(limit) for limit in limits] if isinstance(limits, (list, tuple)) else []
        if len(numbers) != 2 or None in numbers:
            return None
        zone[axis] = (numbers[0], numbers[1])
    return zone


def _position(command: dict[str, Any], pose: str) -> dict[str, Any] | None:
    return (command.get(pose) or {}).get("position")


def _inside(position: dict[str, Any], zone: Zone) -> bool:
    values = {axis: finite_number(position.get(axis)) for axis in zone}
    return all(values[axis] is not None and low <= values[axis] <= high for axis, (low, high) in zone.items())


class _ToolRun:
    """Follows the state of the tool through the motion sequence and collects the findings."""

    def __init__(self, tool: dict[str, Any]) -> None:
        self.tool_type = tool.get("type")
        self.declared = tool.get("parameters") or {}
        self.needs_gas = self.tool_type == WELDER and (finite_number(self.declared.get("gas_flow_l_min")) or 0.0) > 0
        self.active = self.moved = self.gas = False
        self.position: dict[str, Any] | None = None
        self.found: list[Violation] = []

        limits = tool.get("activation_constraints")
        self.zone = _read_zone((limits or {}).get("active_zone"))
        self.max_speed = finite_number((limits or {}).get("max_speed_during_active_mm_s"))
        if (limits or self.tool_type in PROCESS_TOOLS) and (self.zone is None or self.max_speed is None):
            self._report(
                "missing_activation_limits", "the tool declares no usable active zone and speed limit",
                "tool.activation_constraints",
            )

    def _report(self, check: str, text: str, location: str, severity: float = MAX_SEVERITY, **metadata: Any) -> None:
        self.found.append(_violation(TOOL, check, text, location, severity, **metadata))

    def follow(self, command: dict[str, Any]) -> None:
        place = f"motion_sequence[{command.get('seq')}]"
        if self.needs_gas:
            self._follow_gas(command, place)
        switch = tool_switch(self.tool_type, command)
        if switch and not self.active:
            self._check_start(place)
        if switch is not None:
            self.active = switch
        if self.active and command.get("type") == "set_tool":
            self._check_parameters(command.get("tool_parameters") or {}, f"{place}.tool_parameters")
        if str(command.get("type")).startswith("move_"):
            if self.active:
                self._check_move(command, place)
            self.moved, self.position = True, _position(command, "target_pose")

    def finish(self) -> None:
        if self.active:
            self._report("active_at_end", "the tool is still on after the last command", "motion_sequence")

    def _follow_gas(self, command: dict[str, Any], place: str) -> None:
        switch = gas_switch(command)
        if switch is None:
            return
        self.gas = switch
        if self.active and not switch:
            self._report("shielding_gas", "the shielding gas is switched off while the arc burns", place)

    def _check_start(self, place: str) -> None:
        if self.needs_gas and not self.gas:
            self._report("shielding_gas", "the arc is switched on without shielding gas", place)
        if not self.moved:
            self._report("active_before_approach", "the tool is switched on before the first motion", place)
        elif self.zone and self.position is None:
            self._report("active_zone", "the tool is switched on at a position that the task does not give", place)
        elif self.zone and not _inside(self.position, self.zone):
            self._report("active_zone", "the tool is switched on outside its active zone", place)

    def _check_parameters(self, commanded: dict[str, Any], location: str) -> None:
        for name, value in commanded.items():
            if name in STATE_PARAMETERS or name not in self.declared:
                continue
            number, declared = finite_number(value), finite_number(self.declared[name])
            if number is None or declared is None:
                text, severity = f"{name} = {value!r} cannot be compared with the declared value", MAX_SEVERITY
            elif abs(number) > abs(declared) * (1.0 + RELATIVE_TOLERANCE):
                text = f"{name} = {number:g} is above the declared value {declared:g}"
                severity = _excess(abs(number), abs(declared))
            else:
                continue
            self._report(
                "tool_parameter", text, location, severity, parameter=name, value=value, declared=self.declared[name]
            )

    def _check_move(self, command: dict[str, Any], place: str) -> None:
        if self.max_speed is not None:
            value = command.get("speed_mm_s")
            speed, location = finite_number(value), f"{place}.speed_mm_s"
            limits = {"speed_mm_s": value, "limit_mm_s": self.max_speed}
            if speed is None:
                self._report("active_speed", "a motion with the tool on states no usable speed", location, **limits)
            elif speed > self.max_speed:
                text = f"{speed:g} mm/s with the tool on is above the declared limit {self.max_speed:g} mm/s"
                self._report("active_speed", text, location, _excess(speed, self.max_speed), **limits)
        if self.zone:
            given = {pose: _position(command, pose) for pose in ("target_pose", "via_pose") if command.get(pose)}
            if not given:
                text = "a motion with the tool on has no position to compare with the active zone"
                self._report("active_zone", text, f"{place}.target_pose.position")
            for pose, position in given.items():
                if not _inside(position or {}, self.zone):
                    text = "a motion with the tool on leaves the active zone"
                    self._report("active_zone", text, f"{place}.{pose}.position")


def _check_unexplained_outputs(task: dict[str, Any]) -> list[Violation]:
    return [
        _violation(
            TOOL, "unclear_process_output",
            "the task never says when its process is on, and this output goes on without a label that explains it",
            f"motion_sequence[{command.get('seq')}]", label=command.get("label"),
        )
        for command in unexplained_outputs(task)
    ]


def _check_declared_speed_limit(task: dict[str, Any]) -> list[Violation]:
    requirements, key = task.get("safety_requirements") or {}, "max_tcp_speed_mm_s"
    if key not in requirements:
        return []
    mode = task["task"].get("operating_mode")
    declared, limit = finite_number(requirements[key]), mode_speed_limit_mm_s(mode)
    if declared is not None and 0 < declared <= limit:
        return []
    return [_violation(
        SPEED, "declared_speed_limit",
        f"the declared speed limit {requirements[key]} mm/s is not between 0 and the {mode} limit {limit:g} mm/s",
        f"safety_requirements.{key}", MAX_SEVERITY if declared is None or declared <= 0 else _excess(declared, limit),
        value=requirements[key], limit_mm_s=limit,
    )]


def _check_robot_payload(task: dict[str, Any]) -> list[Violation]:
    robot = task.get("robot") or {}
    profile = load_profiles().robots.get(robot.get("model"))
    if profile is None or "payload_kg" not in robot:
        return []
    payload, limit = finite_number(robot["payload_kg"]), profile.payload_max_kg
    if payload is not None and payload <= limit:
        return []
    return [_violation(
        PAYLOAD, "robot_payload", f"payload {robot['payload_kg']} kg does not fit the robot limit {limit:g} kg",
        "robot.payload_kg", MAX_SEVERITY if payload is None else _excess(payload, limit),
        value=robot["payload_kg"], limit_kg=limit,
    )]


def check_task_limits(task: dict[str, Any]) -> list[Violation]:
    """Compare a task with the limits of its mode, of its robot and of its own tool."""
    run = _ToolRun(task.get("tool") or {})
    for command in task["motion_sequence"]:
        run.follow(command)
    run.finish()
    return [
        *_check_declared_speed_limit(task), *_check_robot_payload(task), *run.found, *_check_unexplained_outputs(task)
    ]
