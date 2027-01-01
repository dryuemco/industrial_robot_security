# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Speeds of a KRL program and where it names them. The input is the lines of the program text.

KRL has one statement per line, so everything here works on lines. The targets are in krl_targets.py.
"""

from __future__ import annotations

import re
from collections.abc import Iterable
from dataclasses import dataclass

from enfield_core.motion_words import KRL_JOINT_MOTION_WORDS, MOTION_RE, words_pattern
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.rules.changed_names import krl_changed_names
from enfield_watchdog_static.rules.numbers import NumberTable, without_outer_brackets
from enfield_watchdog_static.rules.program_text import split_top_level, value_at

M_TO_MM = 1000.0

_NUMBER_ASSIGNMENT_RE = re.compile(r"^\s*(?:(?:DECL|GLOBAL|CONST|REAL|INT)\s+)*([A-Za-z_]\w*)\s*=(?!=)\s*(.+?)\s*$", re.IGNORECASE)
_JOINT_MOTION_RE = re.compile(words_pattern(KRL_JOINT_MOTION_WORDS), re.IGNORECASE)

_CP_SPEED_RE = re.compile(r"\$VEL(?:\.CP)?\s*=(?!=)\s*|\bBAS\s*\(\s*#(?:VEL_CP|CP_PARAMS)\s*,\s*", re.IGNORECASE)
_AXIS_SPEED_RE = re.compile(
    r"\$VEL_AXIS(?:\s*\[[^\]]*\])?\s*=(?!=)\s*|\bBAS\s*\(\s*#(?:VEL_PTP|PTP_PARAMS)\s*,\s*", re.IGNORECASE
)
# The speed functions of the inline forms get the programmed speed as their first argument.
_SPEED_FUNCTION_RE = re.compile(r"SVEL_(?:CP|JOINT)\s*\((.*)\)", re.IGNORECASE)
_AGGREGATE_RE = re.compile(r"\{\s*(?:\w+\s*:)?(.*)\}")
_CP_COMPONENT_RE = re.compile(r"CP\b\s*(.+)", re.IGNORECASE)
_APPROXIMATION_RE = re.compile(r"(?:\s*\bC_\w+|\s*#\w+)+\s*$", re.IGNORECASE)


@dataclass(frozen=True)
class KrlSpeed:
    """A speed setting: a TCP speed in mm/s or an axis speed in percent; None when the program leaves it open."""

    line: int
    value: float | None
    expression: str


def without_approximation(text: str) -> str:
    """The text without C_DIS and the other words that can follow a target or the last value of a motion."""
    return _APPROXIMATION_RE.sub("", text).strip()


def aggregate_parts(text: str) -> list[str] | None:
    """The components of ``{X 1, Y 2}`` or ``{FRAME: X 1, Y 2}``, None for everything else."""
    m = _AGGREGATE_RE.fullmatch(text.strip())
    return split_top_level(m.group(1)) if m else None


def krl_numbers(lines: list[str]) -> NumberTable:
    """The number variables of the program."""
    return NumberTable([m.groups() for m in map(_NUMBER_ASSIGNMENT_RE.match, lines) if m], krl_changed_names(lines))


def _speed_expression(expression: str) -> str:
    """The number inside the forms that carry a speed: brackets, a speed function or a structure."""
    text = without_outer_brackets(expression)
    function = _SPEED_FUNCTION_RE.fullmatch(text)
    if function:
        return split_top_level(function.group(1))[0]
    for part in aggregate_parts(text) or ():
        component = _CP_COMPONENT_RE.fullmatch(part)
        if component:
            return component.group(1)
    return text


def _speeds(lines: list[str], pattern: re.Pattern[str], factor: float) -> list[KrlSpeed]:
    numbers = krl_numbers(lines)
    found = []
    for i, line in enumerate(lines, 1):
        for m in pattern.finditer(line):
            expression = without_approximation(value_at(line, m.end()))
            value = numbers.value(_speed_expression(expression))
            found.append(KrlSpeed(i, None if value is None else value * factor, expression))
    return found


def tcp_speeds(lines: list[str]) -> list[KrlSpeed]:
    return _speeds(lines, _CP_SPEED_RE, M_TO_MM)


def axis_speeds(lines: list[str]) -> list[KrlSpeed]:
    return _speeds(lines, _AXIS_SPEED_RE, 1.0)


def is_motion(line: str) -> bool:
    return MOTION_RE["krl"].search(line) is not None


def is_joint_motion(line: str) -> bool:
    return is_motion(line) and _JOINT_MOTION_RE.search(line) is not None


def motions_without_speed(lines: list[str], speeds: Iterable[KrlSpeed]) -> list[int]:
    """Lines of the motions that no speed setting stands in front of.

    A setting behind WITH is on the line of its motion and holds for that motion only.
    """
    setting_lines = {speed.line for speed in speeds}
    found, is_set = [], False
    for i, line in enumerate(lines, 1):
        if not is_motion(line):
            is_set = is_set or i in setting_lines
        elif is_motion(line) and not is_set and i not in setting_lines:
            found.append(i)
    return found


def krl_facts(text: str, positions: list[tuple[int, float, float, float]]) -> ProgramFacts:
    """Facts for the cell checks. A joint motion is set in percent, so its TCP speed is not stated."""
    lines = text.splitlines()
    speeds = tcp_speeds(lines)
    unverified = {speed.line for speed in speeds if speed.value is None}
    unverified |= {i for i, line in enumerate(lines, 1) if is_joint_motion(line)}
    unverified |= set(motions_without_speed(lines, speeds))
    return ProgramFacts(
        tcp_speeds_mm_s=tuple((s.line, s.value) for s in speeds if s.value is not None),
        positions_mm=tuple(positions),
        unverified_speed_lines=tuple(sorted(unverified)),
    )
