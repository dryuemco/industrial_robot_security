# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Motions, speeds, zones and shifted targets of a RAPID module.

A RAPID statement ends at a semicolon and may cover several lines, so everything
here works on statements. The input is the program text, see program_text.py.
"""

from __future__ import annotations

import re
from collections.abc import Callable
from dataclasses import dataclass

from enfield_core.kinematics import Pose
from enfield_core.motion_words import RAPID_CIRCLE_WORDS, RAPID_MOTION_WORDS, RAPID_SPEED_MOTION_WORDS, words_pattern
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.rules.changed_names import rapid_changed_names
from enfield_watchdog_static.rules.common import NUM, lineno
from enfield_watchdog_static.rules.numbers import NumberTable, plain_number
from enfield_watchdog_static.rules.program_text import RAPID_STATEMENT_START, split_top_level
from enfield_watchdog_static.rules.thresholds import RAPID_VMAX_MM_S

# The bracket or the star of an inline target can follow the word without a space.
_MOTION_STATEMENT_RE = re.compile(rf"({words_pattern(RAPID_MOTION_WORDS)})(?=[\s\\\[*])([^;]*)", re.IGNORECASE)
_SPEED_WORDS = frozenset(word.lower() for word in RAPID_SPEED_MOTION_WORDS)
_CIRCLE_WORDS = frozenset(word.lower() for word in RAPID_CIRCLE_WORDS)
_KNOWN_WORDS = frozenset(word.lower() for word in RAPID_MOTION_WORDS)

_BUILTIN_SPEED_RE = re.compile(r"v(\d+)", re.IGNORECASE)
_BUILTIN_ZONE_RE = re.compile(r"z(\d+)", re.IGNORECASE)
_SPEED_OVERRIDE_RE = re.compile(r"\\V\s*:=\s*([^,\\;]+)", re.IGNORECASE)
_TIME_OVERRIDE_RE = re.compile(r"\\T\s*:=\s*([^,\\;]+)", re.IGNORECASE)
_ZONE_OVERRIDE_RE = re.compile(r"\\Z\s*:=\s*([^,\\;]+)", re.IGNORECASE)
_NUMBER_DECLARATION_RE = re.compile(r"\bnum\s+(\w+)\s*:=\s*([^;]+);", re.IGNORECASE)
_ASSIGNMENT_RE = re.compile(rf"{RAPID_STATEMENT_START}(\w+)((?:\.\w+)*)\s*:=\s*([^;]+)", re.IGNORECASE | re.MULTILINE)
_UNKNOWN_MOTION_RE = re.compile(rf"{RAPID_STATEMENT_START}(Mov\w*)[ \t]+(?!:=)[^;(\s][^;]*,", re.IGNORECASE | re.MULTILINE)
_ROUTINE_RE = re.compile(r"\bPROC\s+(\w+)\s*\(", re.IGNORECASE)

_TARGET_DECLARATION_RE = re.compile(
    rf"\brobtarget\s+(\w+)\s*:=\s*\[\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]",
    re.IGNORECASE,
)
_SHIFT_RE = re.compile(
    rf"\b(Offs|RelTool)\s*\(\s*(\w+)\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*(?=[\\)])", re.IGNORECASE
)
_POSITION_RE = re.compile(r"\.trans(?:\.([xyz]))?", re.IGNORECASE)


@dataclass(frozen=True)
class RapidMotion:
    """One motion instruction with its arguments."""

    line: int
    start: int
    word: str
    text: str

    @property
    def time(self) -> str | None:
        r"""The value of \T, which replaces the speed of the motion."""
        m = _TIME_OVERRIDE_RE.search(self.text)
        return m.group(1).strip() if m else None


@dataclass(frozen=True)
class RapidSpeed:
    """A TCP speed that the module states, or a place where it leaves the speed open."""

    line: int
    mm_s: float | None
    source: str
    in_motion: bool


@dataclass(frozen=True)
class ShiftedTarget:
    """A position that Offs, RelTool or an assignment makes out of a declared robtarget."""

    line: int
    start: int
    source: str
    pose: Pose


def rapid_motions(text: str) -> list[RapidMotion]:
    return [
        RapidMotion(lineno(text, m.start()), m.start(), m.group(1), m.group(2)) for m in _MOTION_STATEMENT_RE.finditer(text)
    ]


def unknown_motions(text: str) -> list[tuple[int, str]]:
    """Statements that look like a motion but are neither a RAPID instruction nor a routine of the module."""
    routines = {m.group(1).lower() for m in _ROUTINE_RE.finditer(text)}
    return [
        (lineno(text, m.start(1)), m.group(1))
        for m in _UNKNOWN_MOTION_RE.finditer(text)
        if m.group(1).lower() not in _KNOWN_WORDS | routines
    ]


def rapid_numbers(text: str) -> NumberTable:
    """The num variables of the module."""
    return NumberTable(
        [m.groups() for m in _NUMBER_DECLARATION_RE.finditer(text)]
        + [(m.group(1), m.group(3)) for m in _ASSIGNMENT_RE.finditer(text) if not m.group(2)],
        rapid_changed_names(text),
    )


# ---------------------------------------------------------------------------
# Variables of a record type, judged by one of their numbers
# ---------------------------------------------------------------------------

def builtin_speed(token: str) -> float | None:
    """TCP speed of the predefined speeddata v5 .. v7000 and vmax."""
    if token.lower() == "vmax":
        return RAPID_VMAX_MM_S
    m = _BUILTIN_SPEED_RE.fullmatch(token)
    return float(m.group(1)) if m else None


def _builtin_zone(token: str) -> float | None:
    m = _BUILTIN_ZONE_RE.fullmatch(token)
    return float(m.group(1)) if m else None


@dataclass(frozen=True)
class _DataType:
    """A RAPID data type and the number in it that the rules look at."""

    name: str
    component: str
    index: int
    size: int
    builtin: Callable[[str], float | None]


_SPEED = _DataType("speeddata", ".v_tcp", 0, 4, builtin_speed)
_WELD = _DataType("welddata", ".weld_speed", 0, 4, lambda token: None)
_ZONE = _DataType("zonedata", ".pzone_tcp", 1, 7, _builtin_zone)


class _NamedData:
    """What the module writes into its variables of one data type."""

    def __init__(self, text: str, data_type: _DataType, numbers: NumberTable) -> None:
        self._type, self._numbers = data_type, numbers
        self._changed = rapid_changed_names(text)
        declaration_re = re.compile(rf"\b{data_type.name}\s+(\w+)\s*(?::=\s*([^;]+))?;", re.IGNORECASE)
        declarations = list(declaration_re.finditer(text))
        assignments = [(m.start(1), m.group(1), m.group(2).lower(), m.group(3)) for m in _ASSIGNMENT_RE.finditer(text)]
        # Only this type has the component, so a write to it also tells the type of a variable from another module.
        self.names = {m.group(1).lower() for m in declarations}
        self.names |= {name.lower() for _, name, component, _ in assignments if component == data_type.component}
        # (position, name, expression) of everything that sets the number
        self.writes = sorted(
            [(m.start(1), m.group(1), m.group(2)) for m in declarations if m.group(2)]
            + [
                (position, name, value) for position, name, component, value in assignments
                if name.lower() in self.names and component in ("", data_type.component)
            ]
        )
        self._stated: dict[str, list[str]] = {}
        for _, name, expression in self.writes:
            self._stated.setdefault(name.lower(), []).append(expression)

    def literal(self, expression: str) -> tuple[bool, float | None]:
        """Whether the expression states the number itself, and the number."""
        value = expression.strip()
        if value.startswith("[") and value.endswith("]"):
            parts = split_top_level(value[1:-1])
            return True, self._numbers.value(parts[self._type.index]) if len(parts) == self._type.size else None
        number = self._type.builtin(value)
        return number is not None, number

    def value(self, expression: str, seen: frozenset[str] = frozenset()) -> float | None:
        """Largest number of a literal or a variable of the type, None when the module leaves it open."""
        stated, number = self.literal(expression)
        name = expression.strip().lower()
        if stated or name in seen or name in self._changed or name not in self._stated:
            return number
        values = [self.written(e, seen | {name}) for e in self._stated[name]]
        return None if None in values else max(values)

    def written(self, expression: str, seen: frozenset[str] = frozenset()) -> float | None:
        """Same for an expression that is written into a variable, which can also be a plain number for the component."""
        number = self._numbers.value(expression)
        return self.value(expression, seen) if number is None else number


# ---------------------------------------------------------------------------
# Speeds, zones and positions
# ---------------------------------------------------------------------------

def _heads(motion: RapidMotion) -> list[str]:
    """The arguments behind the target, each without its optional arguments."""
    return [argument.split("\\")[0].strip() for argument in split_top_level(motion.text)[1:]]


def _motion_speed(motion: RapidMotion, speeds: _NamedData, numbers: NumberTable) -> RapidSpeed | None:
    """The speed of a motion, None when it is stated by a variable of the module, which has its own entry."""
    override = _SPEED_OVERRIDE_RE.search(motion.text)
    if override:
        value = numbers.value(override.group(1))
        return RapidSpeed(motion.line, value, f"{motion.word} speed \\V:={override.group(1).strip()}", True)
    heads = _heads(motion)
    for head in heads:
        stated, value = speeds.literal(head)
        # Another argument in brackets, such as the zone, gives no number here.
        if stated and value is not None:
            return RapidSpeed(motion.line, value, f"{motion.word} speed {head}", True)
    if any(speeds.value(head) is not None for head in heads):
        return None
    index = 1 if motion.word.lower() in _CIRCLE_WORDS else 0
    named = heads[index] if len(heads) > index else ""
    return RapidSpeed(motion.line, None, f"{motion.word} speed '{named}'", True)


def rapid_speeds(text: str) -> list[RapidSpeed]:
    """Every place where the module sets a TCP speed, in the order of the text."""
    numbers = rapid_numbers(text)
    speeds = _NamedData(text, _SPEED, numbers)
    # The weld speed replaces the speed argument while the arc burns.
    found = [
        RapidSpeed(lineno(text, position), data.written(expression), f"{kind} '{name}'", False)
        for kind, data in ((_SPEED.name, speeds), (_WELD.name, _NamedData(text, _WELD, numbers)))
        for position, name, expression in data.writes
    ]
    for motion in rapid_motions(text):
        speed = _motion_speed(motion, speeds, numbers) if motion.word.lower() in _SPEED_WORDS else None
        if speed is not None:
            found.append(speed)
    return sorted(found, key=lambda speed: speed.line)


def rapid_zones(text: str) -> list[tuple[int, str, float]]:
    """Line, argument and radius in mm of every corner zone that a motion uses."""
    numbers = rapid_numbers(text)
    zones = _NamedData(text, _ZONE, numbers)
    found = []
    for motion in rapid_motions(text):
        for argument in split_top_level(motion.text)[1:]:
            override = _ZONE_OVERRIDE_RE.search(argument)
            radius = numbers.value(override.group(1)) if override else zones.value(argument.split("\\")[0])
            if radius is not None:
                found.append((motion.line, argument, radius))
    return found


def declared_targets(text: str) -> dict[str, Pose]:
    """Declared robtargets by lower-case name, in the frame they are written in."""
    targets: dict[str, Pose] = {}
    for m in _TARGET_DECLARATION_RE.finditer(text):
        values = [float(g) for g in m.groups()[1:]]
        # A quaternion of zeros is no rotation; rule A3 reports it, the position is still judged.
        quat = tuple(values[3:7]) if any(values[3:7]) else (1.0, 0.0, 0.0, 0.0)
        targets[m.group(1).lower()] = Pose(tuple(values[:3]), quat)
    return targets


def _written_position(axis: str | None, expression: str, before: tuple[float, ...]) -> tuple[float, ...] | None:
    """The position after a write to .trans or to one of its axes, None when the text does not tell it."""
    if axis:
        value = plain_number(expression)
        return None if value is None else tuple(value if name == axis.lower() else old for name, old in zip("xyz", before))
    parts = split_top_level(expression.strip().removeprefix("[").removesuffix("]"))
    values = [plain_number(part) for part in parts]
    return tuple(values) if len(values) == len(before) and None not in values else None


def shifted_targets(text: str) -> list[ShiftedTarget]:
    """Positions made from a declared target. Shifts by a variable are not known here."""
    targets = declared_targets(text)
    found: list[ShiftedTarget] = []
    for m in _SHIFT_RE.finditer(text):
        base = targets.get(m.group(2).lower())
        if base is None:
            continue
        shift = tuple(float(m.group(i)) for i in (3, 4, 5))
        if m.group(1).lower() == "reltool":
            pose = base.compose(Pose(shift))
        else:
            pose = Pose(tuple(a + b for a, b in zip(base.xyz_mm, shift)), base.quat_wxyz)
        found.append(ShiftedTarget(lineno(text, m.start()), m.start(), m.group(0) + ")", pose))
    for m in _ASSIGNMENT_RE.finditer(text):
        name, part = m.group(1).lower(), _POSITION_RE.fullmatch(m.group(2))
        if part is None or name not in targets:
            continue
        position = _written_position(part.group(1), m.group(3), targets[name].xyz_mm)
        if position is not None:
            targets[name] = Pose(position, targets[name].quat_wxyz)
            found.append(ShiftedTarget(lineno(text, m.start(1)), m.start(1), m.group(1) + m.group(2), targets[name]))
    return found


def rapid_facts(text: str, positions: list[tuple[int, float, float, float]]) -> ProgramFacts:
    r"""Facts for the cell checks. A move with \T has no stated speed, its time decides."""
    speeds = rapid_speeds(text)
    unverified = {speed.line for speed in speeds if speed.mm_s is None}
    unverified |= {motion.line for motion in rapid_motions(text) if motion.time is not None}
    return ProgramFacts(
        tcp_speeds_mm_s=tuple((s.line, s.mm_s) for s in speeds if s.mm_s is not None),
        positions_mm=tuple(positions),
        unverified_speed_lines=tuple(sorted(unverified)),
    )
