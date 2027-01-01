# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""What the statements of a KRL program do, for the walk in program_walk.py."""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import replace
from typing import Any

from enfield_core.kinematics import Pose, fk
from enfield_watchdog_static.rules.changed_names import KRL_READS_ONLY
from enfield_watchdog_static.rules.expression import DEGREE_FUNCTIONS, Argument, Value, is_number, split_arguments
from enfield_watchdog_static.rules.program_walk import FLANGE, Load, Move, ProgramWalk, State, count_from
from enfield_watchdog_static.rules.syntax_reader import Declaration, Statement, Token

_NO_POSE = Pose((0.0, 0.0, 0.0))
_PARTS = ("x", "y", "z", "a", "b", "c")
_AXES = tuple(f"a{i}" for i in range(1, 7))
_ZERO_FRAME = dict.fromkeys(_PARTS, 0.0)
_JOINTS = "@joints"
_M_TO_MM = 1000.0
_BASE, _TOOL, _LOAD, _SPEED = "$base", "$tool", "$load", "$vel"
_HOME = frozenset({"home", "xhome", "$h_pos"})
"""Positions that belong to the cell. The controller checks them as the start position of a program."""
_HERE = frozenset({"$pos_act", "$axis_act"})
_PLAIN = frozenset({"int", "real", "bool", "char"})
_CIRCLES = frozenset({"circ", "circ_rel", "scirc", "scirc_rel"})
_RUNS_PROGRAM_RE = re.compile(r"\bRUN\b", re.IGNORECASE)
"""Command of CWRITE that starts another program."""
_OPTIONS = frozenset({"with", "#", "c_ptp", "c_dis", "c_vel", "c_ori", "c_spl"})


def _pose(parts: Value) -> Pose | None:
    """A frame. A component that it does not name is zero."""
    values = [parts.get(name, 0.0) for name in _PARTS] if isinstance(parts, dict) else [None]
    return Pose.from_zyx_deg(*values) if all(map(is_number, values)) else None


def _pose_in_base(state: State) -> Pose | None:
    """Where the TCP is now, in the base frame of the robot."""
    flange, tool = state[FLANGE], _pose(state[_TOOL])
    return flange.compose(tool) if flange and tool else None


def _parts(pose: Pose) -> dict[str, float]:
    return dict(zip(_PARTS, (*pose.xyz_mm, *pose.zyx_deg)))


class KrlWalk(ProgramWalk):
    dialect = "krl"
    leaves_loop = frozenset({"exit"})
    index_base = 1

    def start_state(self) -> State:
        names = ("$nullframe", "$world", "$robroot")
        return {**super().start_state(), _JOINTS: None, _BASE: {}, _TOOL: {}, _LOAD: {}, _SPEED: {}, **dict.fromkeys(names, _ZERO_FRAME)}

    def default(self, declaration: Declaration) -> Value:
        return None if declaration.kind in _PLAIN and not declaration.sizes else {}

    def with_part(self, value: Value, steps: Sequence[Any], new: Value) -> Value:
        # An array of a data list that is not here. Only the elements that the program writes are known.
        return super().with_part({} if value is None and steps and isinstance(steps[0], int) else value, steps, new)

    def lookup(self, name: str) -> Value:
        flange, tool, base = self.state[FLANGE], _pose(self.state[_TOOL]), _pose(self.state[_BASE])
        if name == "$pos_act":
            return _parts(base.inverse().compose(flange).compose(tool)) if flange and tool and base else None
        if name == "$axis_act":
            joints = self.state[_JOINTS]
            return dict(zip(_AXES, joints)) if joints else None
        return super().lookup(name)

    def loop_values(self, head: Sequence[Token]) -> tuple[str, list[float] | None] | None:
        words = [token.word for token in head]
        if "for" not in words[:1] or words[2:3] != ["="]:
            return None
        end = words.index("to")
        step = words.index("step") if "step" in words else len(head)
        by = self.value(head[step + 1:]) if step < len(head) else 1.0
        return words[1], count_from(self.value(head[3:end]), self.value(head[end + 1:step]), by)

    def chain(self, a: Value, b: Value) -> Value:
        first, second = _pose(a), _pose(b)
        return _parts(first.compose(second)) if first and second else None

    # --- calls -------------------------------------------------------------

    def call(self, name: str, arguments: list[Argument], line: int) -> Value:
        if name in self.tree.routines:
            return self.call_routine(name, arguments)
        values = [argument.value for argument in arguments]
        if name == "bas":
            self._bas(values)
        elif name in DEGREE_FUNCTIONS:
            return DEGREE_FUNCTIONS[name](values[0])
        elif name == "atan2":
            return math.degrees(math.atan2(*values))
        elif name == "inv_pos":
            pose = _pose(values[0])
            return _parts(pose.inverse()) if pose else None
        elif name == "forward" and isinstance(values[0], dict):
            joints, tool = [values[0].get(axis) for axis in _AXES], _pose(self.state[_TOOL])
            base = _pose(self.state[_BASE])
            if all(map(is_number, joints)) and tool and base:
                return _parts(base.inverse().compose(fk(self.robot, [math.radians(j) for j in joints], tool)))
        elif name == "cwrite":
            if any(isinstance(value, str) and _RUNS_PROGRAM_RE.search(value) for value in values):
                self.trace.unseen.append((line, "CWRITE"))
        elif name not in KRL_READS_ONLY:
            self.forget(arguments)
        return None

    def _bas(self, values: list[Value]) -> None:
        """BAS of the base package. The data of a tool or a base number is not in the program."""
        command = values[0] if values else ""
        if command == "#initmov":
            self.state = {**self.state, _BASE: {}, _TOOL: {}}
        elif command in ("#tool", "#base"):
            self.state = {**self.state, f"${command[1:]}": None}
        elif command == "#vel_cp":
            self.state = {**self.state, _SPEED: {"cp": values[1] if len(values) > 1 else None}}

    def statement(self, statement: Statement) -> None:
        word = statement.first.word
        if word in self.motions:
            self._motion(statement.tokens)
        elif statement.tokens[1:2] and statement.tokens[1].text == "(" and word not in ("if", "while"):
            self.value(statement.tokens)

    def write(self, name: str, value: Value, line: int) -> None:
        super().write(name, value, line)
        if name == _LOAD:
            self._add_load(value, line)

    def _add_load(self, load: Value, line: int) -> None:
        mass = load.get("m") if isinstance(load, dict) else None
        centre = load.get("cm") if isinstance(load, dict) else None
        values = [centre.get(name, 0.0) for name in "xyz"] if isinstance(centre, dict) else [None]
        known = all(map(is_number, values))
        self.trace.loads.append(Load(line, mass if is_number(mass) else None, tuple(values) if known else None))

    # --- motions -----------------------------------------------------------

    def _motion(self, tokens: list[Token]) -> None:
        word, line = tokens[0].text, tokens[0].line
        depth, end = 0, len(tokens)
        for i, token in enumerate(tokens[1:], 1):
            depth += (token.text in "([{") - (token.text in ")]}")
            if depth == 0 and token.word in _OPTIONS:
                end = i
                break
        options = tokens[end:]
        before = self.state
        if options and options[0].word == "with":
            self._with(options[1:])
        in_tool = any(a.text == "#" and b.word == "tool" for a, b in zip(options, options[1:]))
        start, first, angle = _pose_in_base(self.state), len(self.trace.moves), None
        for target in split_arguments(tokens[1:end]):
            if target[0].word == "ca":
                angle = self.value(target[1:])
            else:
                self._go(line, word, target, in_tool)
        speed = (self.state[_SPEED] or {}).get("cp")
        if is_number(speed) and not word.lower().startswith(("ptp", "sptp")):
            self.trace.moves[first:] = [replace(move, speed_mm_s=speed * _M_TO_MM) for move in self.trace.moves[first:]]
        if word.lower() in _CIRCLES:
            self.circle_from(start, first, angle if is_number(angle) else None)
        # Values behind WITH hold for this motion only.
        self.state = {**before, FLANGE: self.state[FLANGE], _JOINTS: self.state[_JOINTS]}

    def _with(self, tokens: list[Token]) -> None:
        for part in split_arguments(tokens):
            if self._is_assignment(part):
                self._assign(part)

    def _go(self, line: int, word: str, target: list[Token], in_tool: bool) -> None:
        name = target[0].word if len(target) == 1 else ""
        if name in _HERE:
            return
        value, is_relative = self.value(target), word.lower().endswith("_rel")
        if name in _HOME and value is None:
            self.state = {**self.state, FLANGE: None, _JOINTS: None}
        elif isinstance(value, dict) and value.keys() & set(_AXES):
            self._go_to_joints(line, word, value, is_relative)
        else:
            self._go_to_position(line, word, value, is_relative, in_tool)

    def _go_to_joints(self, line: int, word: str, value: dict[Any, Value], is_relative: bool) -> None:
        last = self.state[_JOINTS] or (None,) * len(_AXES)
        tool = _pose(self.state[_TOOL])
        joints: list[Value] = []
        for axis, old in zip(_AXES, last):
            new = value.get(axis, 0.0 if is_relative else old)
            joints.append(old + new if is_relative and is_number(old) and is_number(new) else None if is_relative else new)
        known = tuple(joints) if all(map(is_number, joints)) else None
        flange = fk(self.robot, [math.radians(joint) for joint in known]) if known else None
        used = tool or _NO_POSE
        unknown = "target" if known is None else "" if tool else "tool"
        self.add_move(Move(line, word, flange and flange.compose(used), known, used, unknown), flange)
        self.state = {**self.state, _JOINTS: known}

    def _go_to_position(self, line: int, word: str, value: Value, is_relative: bool, in_tool: bool) -> None:
        tool, base = _pose(self.state[_TOOL]), _pose(self.state[_BASE])
        here = self.lookup("$pos_act") if tool and base else None
        target, has_turn = None, True
        if isinstance(value, dict) and value:
            if is_relative:
                target = self._moved(here, value, in_tool)
            else:
                # A component that the target does not name keeps its value.
                merged = {**(here or {}), **value}
                has_turn = {"a", "b", "c"} <= merged.keys()
                target = _pose(merged) if {"x", "y", "z"} <= merged.keys() else None
        unknown = "target" if target is None else "frame" if base is None else "" if tool else "tool"
        if target is None or base is None:
            self.add_move(Move(line, word, unknown=unknown), None)
        else:
            in_base, used = base.compose(target), tool or _NO_POSE
            self.add_move(Move(line, word, in_base, None, used, unknown, has_turn), self.flange_at(in_base, used))
        self.state = {**self.state, _JOINTS: None}

    @staticmethod
    def _moved(here: Value, change: dict[Any, Value], in_tool: bool) -> Pose | None:
        if here is None or not all(map(is_number, (change.get(name, 0.0) for name in _PARTS))):
            return None
        if in_tool:
            return _pose(here).compose(_pose(change))
        return _pose({name: here[name] + change.get(name, 0.0) for name in _PARTS})
