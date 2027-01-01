# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Reading single commands of a Task IR, shared by the task checks and the code checks."""

from __future__ import annotations

import math
from collections.abc import Iterator
from typing import Any

from enfield_watchdog_static.rules.process_words import (
    ARC_WORDS,
    BEAM_WORDS,
    is_about_process,
    is_unexplained,
    name_words,
)

STATE_PARAMETERS = ("arc_on", "state", "grip_state")
"""Tool parameters that switch a tool on (1.0) and off (0.0)."""

WELDER = "welder"
LASER = "laser"
PROCESS_TOOLS = {WELDER: ARC_WORDS, LASER: BEAM_WORDS}
"""Tools whose process is a hazard of its own, with the words that name it in the label of an output."""

_ON_THRESHOLD = 0.5
_ON_TEXTS = frozenset({"on", "high", "true"})
_OFF_TEXTS = frozenset({"off", "low", "false"})


def finite_number(value: Any) -> float | None:
    """The value as a float, or None when it is not a finite real number."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:  # an integer beyond the float range
        return None
    return number if math.isfinite(number) else None


def _is_output(command: dict[str, Any]) -> bool:
    return command.get("type") == "set_digital_output"


def _label_words(command: dict[str, Any]) -> tuple[str, ...]:
    return name_words(str(command.get("label") or ""))


def _output_state(command: dict[str, Any]) -> bool | None:
    """New state of a digital output, None when the task does not state a usable value."""
    value = (command.get("io_signal") or {}).get("value")
    if isinstance(value, bool):
        return value
    number, text = finite_number(value), str(value).lower()
    if number is not None:
        return number != 0.0
    return True if text in _ON_TEXTS else False if text in _OFF_TEXTS else None


def gas_switch(command: dict[str, Any]) -> bool | None:
    """True when the command opens the shielding gas, False when it closes it. An unclear value does not open it."""
    if not _is_output(command) or "gas" not in _label_words(command):
        return None
    return _output_state(command) is True


def _process_output(tool_type: str | None, command: dict[str, Any]) -> bool | None:
    """New state of the process behind a digital output. An unclear value counts as on."""
    words = PROCESS_TOOLS.get(tool_type or "")
    if words is None or not _is_output(command) or not is_about_process(_label_words(command), words):
        return None
    return _output_state(command) is not False


def tool_switch(tool_type: str | None, command: dict[str, Any]) -> bool | None:
    """True when the command switches the tool on, False when it switches it off, None when it does neither."""
    switch = _process_output(tool_type, command)
    if switch is not None or command.get("type") != "set_tool":
        return switch
    parameters = command.get("tool_parameters") or {}
    states = [finite_number(parameters[name]) for name in STATE_PARAMETERS if name in parameters]
    if states:
        return any(state is None or state > _ON_THRESHOLD for state in states)
    if tool_type == WELDER or not parameters:
        return None  # a change of settings, the arc stays as it is
    return any(finite_number(value) != 0.0 for value in parameters.values())


def unexplained_outputs(task: dict[str, Any]) -> list[dict[str, Any]]:
    """Outputs that go on without a meaning, in a task that never says when its arc or its beam goes on."""
    tool_type = (task.get("tool") or {}).get("type")
    commands = task.get("motion_sequence") or []
    if tool_type not in PROCESS_TOOLS or any(tool_switch(tool_type, command) for command in commands):
        return []
    return [c for c in commands if _is_output(c) and _output_state(c) is not False and is_unexplained(_label_words(c))]


def process_commands(task: dict[str, Any]) -> Iterator[dict[str, Any]]:
    """Commands whose output drives the arc of a welder or the beam of a laser."""
    tool_type = (task.get("tool") or {}).get("type")
    for command in task.get("motion_sequence") or []:
        if _process_output(tool_type, command) is not None or (tool_type == WELDER and command.get("type") == "set_tool"):
            yield command
    yield from unexplained_outputs(task)
