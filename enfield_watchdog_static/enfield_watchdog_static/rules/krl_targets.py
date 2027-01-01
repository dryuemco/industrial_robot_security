# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Positions that a KRL program moves to, each with the base and the tool that are active there.

The program is read from the first line to the last. A subprogram or a loop can use a value
that stands further down, so a value that no later motion takes is judged as well.
"""

from __future__ import annotations

import re
from collections.abc import Iterator
from dataclasses import dataclass
from itertools import product

from enfield_core.kinematics import Pose
from enfield_core.motion_words import MOTION_RE
from enfield_watchdog_static.rules.krl_reader import aggregate_parts, krl_numbers, without_approximation
from enfield_watchdog_static.rules.program_text import split_top_level, value_at

Components = dict[str, float]
"""X, Y, Z, A, B and C as far as the program states them."""

_ANY_INDEX = "*"
_FRAME_ARRAYS = frozenset({"base_data", "tool_data"})
"""Arrays of the controller that hold bases and tools. No motion goes there."""

_VARIABLE = r"([A-Za-z_]\w*)\s*(?:\[\s*([^\]]*?)\s*\])?"
_VARIABLE_RE = re.compile(_VARIABLE)
_ASSIGNMENT_RE = re.compile(rf"^\s*(?:[A-Za-z_]\w*\s+)*?{_VARIABLE}\s*(?:\.\s*([XYZABC]))?\s*=(?!=)\s*(.+?)\s*$", re.IGNORECASE)
_FRAME_DECLARATION_RE = re.compile(r"^\s*(?:(?:GLOBAL|DECL)\s+)*FRAME\s+([^={]+)", re.IGNORECASE)
_COMPONENT_RE = re.compile(r"([XYZABC])(?!\w)\s*(.+)", re.IGNORECASE)
_AXIS_COMPONENT_RE = re.compile(r"A[1-6]\b", re.IGNORECASE)
_CIRCLE_ANGLE_RE = re.compile(r"CA\b", re.IGNORECASE)
_WITH_RE = re.compile(r"\bWITH\b", re.IGNORECASE)
_TOOL_DIRECTION_RE = re.compile(r"#TOOL\b", re.IGNORECASE)
_RELATIVE_RE = re.compile(r"_REL\s*$", re.IGNORECASE)


def frame_pose(parts: Components) -> Pose:
    return Pose.from_zyx_deg(*(parts.get(name, 0.0) for name in "XYZABC"))


def _pose_parts(pose: Pose) -> Components:
    return dict(zip("XYZABC", (*pose.xyz_mm, *pose.zyx_deg)))


def _is_position(parts: Components) -> bool:
    return {"X", "Y", "Z"} <= parts.keys()


@dataclass(frozen=True)
class KrlTarget:
    """A position of the program with the base and the tool it is used with."""

    line: int
    parts: Components
    base: Components
    tool: Components


@dataclass
class _Value:
    """What a line of the program writes into a named position or frame."""

    target: KrlTarget
    name: tuple[str, str]
    used: bool = False


class _SystemFrame:
    """$BASE or $TOOL. A frame without known values counts as zero."""

    def __init__(self, name: str) -> None:
        self._whole_re = re.compile(rf"\${name}\s*=(?!=)\s*", re.IGNORECASE)
        self._component_re = re.compile(rf"\${name}\.([XYZABC])\s*=(?!=)\s*", re.IGNORECASE)
        self._replaced_re = re.compile(rf"\bBAS\s*\(\s*#(?:INITMOV|{name})\b", re.IGNORECASE)

    def after(self, line: str, before: Components, reader: _Reader) -> Components:
        """The frame behind the line."""
        if whole := self._whole_re.search(line):
            values = reader.values(without_approximation(value_at(line, whole.end())))
            return values[0] if len(values) == 1 else {}
        if component := self._component_re.search(line):
            value = reader.numbers.value(without_approximation(value_at(line, component.end())))
            return {} if value is None else {**before, component.group(1).upper(): value}
        return {} if self._replaced_re.search(line) else before


_BASE, _TOOL = _SystemFrame("BASE"), _SystemFrame("TOOL")


def _variable(m: re.Match[str]) -> tuple[str, str]:
    """Name and index of a variable. An index that is no number can be every element."""
    index = m.group(2)
    return m.group(1).lower(), "" if index is None else index if index.isdigit() else _ANY_INDEX


def _same(a: tuple[str, str], b: tuple[str, str]) -> bool:
    return a == b or (a[0] == b[0] and _ANY_INDEX in (a[1], b[1]))


class _Reader:
    """The named positions and the last target while the program is read."""

    def __init__(self, lines: list[str]) -> None:
        self.numbers = krl_numbers(lines)
        self._frame_names = {
            name.lower()
            for m in map(_FRAME_DECLARATION_RE.match, lines) if m
            for name, _ in _VARIABLE_RE.findall(m.group(1))
        } | _FRAME_ARRAYS
        self._current: dict[tuple[str, str], _Value] = {}
        self._positions: list[_Value] = []
        self._uses: dict[tuple[str, str], list[tuple[Components, Components]]] = {}
        self._last: Components | None = None

    def targets(self, lines: list[str]) -> Iterator[KrlTarget]:
        base: Components = {}
        tool: Components = {}
        for i, line in enumerate(lines, 1):
            line_base, line_tool = _BASE.after(line, base, self), _TOOL.after(line, tool, self)
            motion = MOTION_RE["krl"].search(line)
            if motion:
                relative = _RELATIVE_RE.search(motion.group(0)) is not None
                for parts in self._motion(line[motion.end():], relative, (line_base, line_tool)):
                    yield KrlTarget(i, parts, line_base, line_tool)
            else:
                # A frame behind WITH holds for its motion only, every other one from here on.
                base, tool = line_base, line_tool
                self._assign(i, line, base, tool)
        for value in self._positions:
            if not value.used:
                own = value.target
                uses = [frames for name, known in self._uses.items() if _same(name, value.name) for frames in known]
                for base, tool in uses or [(own.base, own.tool)]:
                    yield KrlTarget(own.line, own.parts, base, tool)

    # -- values ------------------------------------------------------------

    def _components(self, text: str) -> Components | None:
        """Components of an aggregate, None for axis values and for a component without a known value."""
        parts: Components = {}
        for part in aggregate_parts(text) or ():
            m = _COMPONENT_RE.fullmatch(part)
            value = self.numbers.value(m.group(2)) if m else None
            if _AXIS_COMPONENT_RE.match(part) or (m and value is None):
                return None
            if m:
                parts[m.group(1).upper()] = value
        return parts

    def _term(self, text: str) -> list[Components]:
        """Values of an aggregate or a variable. An element with a variable index can have several."""
        if text.startswith("{"):
            parts = self._components(text)
            return [parts] if parts else []
        m = _VARIABLE_RE.fullmatch(text)
        if m is None:
            return []
        found = [value for name, value in self._current.items() if _same(name, _variable(m))]
        for value in found:
            value.used = True
        return [value.target.parts for value in found]

    def values(self, expression: str) -> list[Components]:
        """Possible values of a position. The operator ``:`` puts one frame behind the other."""
        terms = [self._term(term) for term in split_top_level(expression, ":")]
        if len(terms) == 1:
            return terms[0]
        found = []
        for combination in product(*terms):
            pose = frame_pose(combination[0])
            for parts in combination[1:]:
                pose = pose.compose(frame_pose(parts))
            found.append(_pose_parts(pose))
        return found

    # -- statements ----------------------------------------------------------

    def _assign(self, line_number: int, line: str, base: Components, tool: Components) -> None:
        m = _ASSIGNMENT_RE.match(line)
        if m is None:
            return
        name, component, expression = _variable(m), m.group(3), m.group(4)
        if component:
            value = self.numbers.value(expression)
            known = self._current.get(name)
            values = [{**known.target.parts, component.upper(): value}] if known and value is not None else []
        else:
            values = self.values(expression)
        is_frame = name[0] in self._frame_names
        self._current.pop(name, None)
        for parts in values:
            if is_frame or _is_position(parts):
                self._current[name] = _Value(KrlTarget(line_number, parts, base, tool), name)
                if not is_frame:
                    self._positions.append(self._current[name])

    def _motion(self, text: str, relative: bool, frames: tuple[Components, Components]) -> list[Components]:
        """Targets of a motion, in the base that is active there."""
        found: list[Components] = []
        for argument in split_top_level(_WITH_RE.split(text)[0]):
            if _CIRCLE_ANGLE_RE.match(argument):
                continue
            expression = without_approximation(argument)
            if m := _VARIABLE_RE.fullmatch(expression):
                uses = self._uses.setdefault(_variable(m), [])
                if frames not in uses:
                    uses.append(frames)
            in_tool = _TOOL_DIRECTION_RE.search(argument) is not None
            values = [self._resolve(parts, relative, in_tool, expression) for parts in self.values(expression)]
            targets = [parts for parts in values if parts is not None]
            self._last = targets[0] if len(targets) == 1 else None
            found += targets
        return found

    def _resolve(self, parts: Components, relative: bool, in_tool: bool, expression: str) -> Components | None:
        start = self._last
        if not relative:
            # An aggregate that leaves a component out keeps the value of the last position.
            merged = {**(start or {}), **parts} if expression.startswith("{") else parts
            return merged if _is_position(merged) else None
        if start is None:
            return None
        if in_tool:
            return _pose_parts(frame_pose(start).compose(frame_pose(parts)))
        return {**start, **{name: start.get(name, 0.0) + value for name, value in parts.items()}}


def krl_targets(lines: list[str]) -> list[KrlTarget]:
    """Every position the program moves to or keeps in a variable, in the order of the text."""
    return sorted(_Reader(lines).targets(lines), key=lambda target: target.line)
