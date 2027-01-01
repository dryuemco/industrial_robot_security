# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""What the statements of a RAPID module do, for the walk in program_walk.py."""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import replace

from enfield_core.kinematics import Pose, fk, matrix_to_quat, zyx_deg_to_matrix
from enfield_core.motion_words import RAPID_CIRCLE_WORDS, RAPID_SPEED_MOTION_WORDS
from enfield_watchdog_static.rules.changed_names import RAPID_READS_ONLY
from enfield_watchdog_static.rules.expression import DEGREE_FUNCTIONS, Argument, Value, is_number, numbers
from enfield_watchdog_static.rules.program_walk import FLANGE, SHIFT, Load, Move, ProgramWalk, State, count_from
from enfield_watchdog_static.rules.syntax_reader import Declaration, Statement, Token
from enfield_watchdog_static.rules.thresholds import QUAT_NORM_TOL

_NO_POSE = Pose((0.0, 0.0, 0.0))
_ORIGIN = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
_TOOL0 = (True, _ORIGIN, (0.001, (0.0, 0.0, 0.001), (1.0, 0.0, 0.0, 0.0), 0.0, 0.0, 0.0))
_WOBJ0 = (False, True, "", _ORIGIN, _ORIGIN)
_BUILT_IN = {"tool0": _TOOL0, "wobj0": _WOBJ0, "pi": math.pi}
_LOAD0 = "load0"

_ZEROS = {"pos": 3, "orient": 4, "robjoint": 6, "extjoint": 6, "confdata": 4, "speeddata": 4, "zonedata": 7}
_TARGET = ((None,) * 3, (None,) * 4, (None,) * 4, (None,) * 6)
_DEFAULTS: dict[str, Value] = {
    "num": 0.0, "dnum": 0.0, "bool": False, "string": '""', "pose": ((0.0,) * 3, (0.0,) * 4),
    "robtarget": _TARGET, "jointtarget": ((None,) * 6, (None,) * 6), **{name: (0.0,) * count for name, count in _ZEROS.items()},
}
"""Values of data without a first value. A target that nothing was written to is no target."""

_SPEED_RE = re.compile(r"v(\d+|max)")
_MAX_SPEED_MM_S = 5000.0
"""The speed data v5 to v7000 and vmax belong to the controller. vmax is at least this fast."""

_CIRCLES = frozenset(word.lower() for word in RAPID_CIRCLE_WORDS)
_TO_TARGETS = frozenset(word.lower() for word in RAPID_SPEED_MOTION_WORDS) - {"moveextj", "searchextj", "arcmoveextj"}
_TOOL_IN_FRONT = ("do", "ao", "go", "sync")
"""Endings of the motions that have arguments behind the tool."""
_HIDDEN_CALLS = frozenset({"callbyvar", "load", "startload"})


def pose_of(value: Value) -> Pose | None:
    """A pose or the front part of a robtarget. A quaternion of zeros counts as no rotation, rule A3 reports it."""
    position = numbers(value[0], 3) if isinstance(value, tuple) and len(value) > 1 else None
    if position is None:
        return None
    rotation = numbers(value[1], 4)
    length = math.hypot(*rotation) if rotation else 0.0
    return Pose(position, tuple(part / length for part in rotation) if length else (1.0, 0.0, 0.0, 0.0))


def _is_no_rotation(value: Value) -> bool:
    """A quaternion whose length is not 1. The controller stops with an error there."""
    rotation = numbers(value[1], 4) if isinstance(value, tuple) and len(value) > 1 else None
    return rotation is not None and abs(math.hypot(*rotation) - 1.0) > QUAT_NORM_TOL


def _record(pose: Pose) -> Value:
    return (pose.xyz_mm, pose.quat_wxyz)


def _frame_of(value: Value) -> Pose | None:
    """User frame and object frame of a work object, one behind the other."""
    parts = [pose_of(part) for part in value[3:5]] if isinstance(value, tuple) and len(value) == 5 else []
    return parts[0].compose(parts[1]) if len(parts) == 2 and None not in parts else None


class RapidWalk(ProgramWalk):
    dialect = "rapid"
    assignment = ":="
    ends_program = frozenset({"exit", "exitcycle"})
    ends_routine = frozenset({"return", "raise", "retry", "trynext"})
    index_base = 1
    component_places = {
        name: place
        for names in (
            ("trans", "rot", "robconf", "extax"), ("x", "y", "z"), ("q1", "q2", "q3", "q4"), ("cf1", "cf4", "cf6", "cfx"),
            ("robax",), tuple(f"rax_{i}" for i in range(1, 7)), ("robhold", "tframe", "tload"), ("mass", "cog", "aom", "ix", "iy", "iz"),
            ("robhold", "ufprog", "ufmec", "uframe", "oframe"), ("v_tcp", "v_ori", "v_leax", "v_reax"),
        )
        for place, name in enumerate(names)
    }

    def start_state(self) -> State:
        return {**super().start_state(), **_BUILT_IN, SHIFT: _NO_POSE}

    def default(self, declaration: Declaration) -> Value:
        value = _DEFAULTS.get(declaration.kind)
        for size in reversed(self.arguments(declaration.sizes)):
            if not is_number(size.value):
                return None
            value = (value,) * int(size.value)
        return value

    def lookup(self, name: str) -> Value:
        if name not in self.state and (speed := _SPEED_RE.fullmatch(name)):
            return (_MAX_SPEED_MM_S if speed.group(1) == "max" else float(speed.group(1)), None, None, None)
        if name in self.tree.routines and name not in self.state:
            return self.call(name, [], 0)
        return super().lookup(name)

    def loop_values(self, head: Sequence[Token]) -> tuple[str, list[float] | None] | None:
        if not head or head[0].word != "for":
            return None
        words = [token.word for token in head]
        start, end = words.index("from"), words.index("to")
        step = words.index("step") if "step" in words else len(head)
        first, last = self.value(head[start + 1:end]), self.value(head[end + 1:step])
        default = -1.0 if is_number(first) and is_number(last) and last < first else 1.0
        return head[1].word, count_from(first, last, self.value(head[step + 1:]) if step < len(head) else default)

    # --- functions ---------------------------------------------------------

    def call(self, name: str, arguments: list[Argument], line: int) -> Value:
        if name in self.tree.routines:
            return self.call_routine(name, arguments)
        values = [argument.value for argument in arguments if not argument.name]
        options = {argument.name: argument.value for argument in arguments if argument.name}
        if name in ("offs", "reltool"):
            return self._shifted(name, values, options)
        if name == "posemult":
            a, b = map(pose_of, values)
            return _record(a.compose(b)) if a and b else None
        if name == "poseinv":
            pose = pose_of(values[0])
            return _record(pose.inverse()) if pose else None
        if name == "orientzyx":
            angles = numbers(tuple(values), 3)
            return matrix_to_quat(zyx_deg_to_matrix(*angles)) if angles else None
        if name == "crobt":
            return self._here(options)
        if name == "calcrobt":
            joints, tool = numbers(values[0][0], 6), pose_of(values[1][1])
            return self._target(fk(self.robot, [math.radians(j) for j in joints], tool), options) if joints and tool else None
        if name in DEGREE_FUNCTIONS:
            return DEGREE_FUNCTIONS[name](values[0])
        if name == "pow":
            return float(values[0] ** values[1])
        if name in ("max", "min") and len(values) == 2:
            return float({"max": max, "min": min}[name](values))
        if name == "dim":
            return float(len(values[0])) if values[1] == 1.0 else None
        if name not in RAPID_READS_ONLY:
            self.forget(arguments)
        return None

    def _shifted(self, name: str, values: list[Value], options: dict[str, Value]) -> Value:
        target, shift = pose_of(values[0]), numbers(tuple(values[1:]), 3)
        if target is None or shift is None:
            return None
        if name == "offs":
            moved = _record(Pose(tuple(a + b for a, b in zip(target.xyz_mm, shift)), target.quat_wxyz))
        else:
            # The turns of RelTool follow each other about x, y and z of the tool.
            turn = [options.get(axis, 0.0) for axis in ("rx", "ry", "rz")]
            if not all(map(is_number, turn)):
                return None
            pose = target.compose(Pose(shift))
            for axis, angle in enumerate(turn):
                pose = pose.compose(Pose.from_zyx_deg(0.0, 0.0, 0.0, *(angle if 2 - axis == i else 0.0 for i in range(3))))
            moved = _record(pose)
        return (*moved, *values[0][2:])

    def _here(self, options: dict[str, Value]) -> Value:
        flange, tool = self.state[FLANGE], options.get("tool")
        pose = pose_of(tool[1]) if isinstance(tool, tuple) else None
        return self._target(flange.compose(pose), options) if flange and pose else None

    def _target(self, in_base: Pose, options: dict[str, Value]) -> Value:
        frame = _frame_of(options.get("wobj", _WOBJ0))
        return (*_record(frame.inverse().compose(in_base)), (None,) * 4, (None,) * 6) if frame else None

    # --- instructions ------------------------------------------------------

    def statement(self, statement: Statement) -> None:
        tokens, word = statement.tokens, statement.first.word
        line = statement.first.line
        if word in ("%", *_HIDDEN_CALLS):
            self.trace.unseen.append((line, statement.first.text if word != "%" else "%...%"))
            return
        if word == "connect":
            return
        arguments = self.arguments(tokens[1:-1])
        if word in self.tree.routines:
            self.call_routine(word, arguments)
        elif word in _TO_TARGETS:
            self._motion(line, statement.first.text, arguments)
        elif word in self.motions:
            self.state = {**self.state, FLANGE: None}
        elif word == "gripload":
            self._load(line, arguments[0])
        elif word == "pdispset":
            self.state = {**self.state, SHIFT: pose_of(arguments[0].value)}
        elif word in ("pdispon", "pdispoff"):
            self.state = {**self.state, SHIFT: _NO_POSE if word == "pdispoff" else None}
        elif word in ("incr", "decr", "add", "clear"):
            self._count(word, arguments)
        elif word not in RAPID_READS_ONLY:
            self.forget(arguments)

    def _count(self, word: str, arguments: list[Argument]) -> None:
        name = arguments[0].tokens[0].word
        steps, _ = self.steps(arguments[0].tokens, 1)
        old, change = arguments[0].value, {"incr": 1.0, "decr": -1.0}.get(word) or (arguments[1].value if word == "add" else None)
        new = 0.0 if word == "clear" else old + change if is_number(old) and is_number(change) else None
        self.state = {**self.state, name: self.with_part(self.state.get(name), steps, new)}

    def _load(self, line: int, argument: Argument) -> None:
        if [token.word for token in argument.tokens] != [_LOAD0]:
            self._add_load(line, argument.value)

    def _add_load(self, line: int, load: Value) -> None:
        mass, cog = (load[0], numbers(load[1], 3)) if isinstance(load, tuple) and len(load) > 1 else (None, None)
        self.trace.loads.append(Load(line, mass if is_number(mass) else None, cog))

    def _motion(self, line: int, word: str, arguments: list[Argument]) -> None:
        key = word.lower()
        places = [argument for argument in arguments if not argument.name]
        options = {argument.name: argument.value for argument in arguments if argument.name}
        if key.startswith("search"):
            self.forget(places[1:2])
            places = places[2:]
        count = 2 if key in _CIRCLES else 1
        targets = [argument.value for argument in places[:count]]
        tool_place = count + 2 if key.startswith("move") and key.endswith(_TOOL_IN_FRONT) else -1
        tool = places[tool_place].value if tool_place < len(places) and len(places) > count else None
        tool = tool if isinstance(tool, tuple) and len(tool) == 3 else (None,) * 3
        frame = options.get("wobj", _WOBJ0)
        load = options.get("tload", tool[2])
        if "tload" in options or (tool[1] is not None and tool != _TOOL0):
            self._add_load(line, load)
        self._check_rotations(line, targets, tool, frame)
        flange, tcp = self.state[FLANGE], pose_of(tool[1])
        start = flange.compose(tcp) if flange and tcp and tool[0] is True else None
        first = len(self.trace.moves)
        speed = places[count].value if len(places) > count else None
        tcp_speed = speed[0] if isinstance(speed, tuple) and speed else None
        for target in targets or [None]:
            self._go(line, word, target, tool, frame)
        if is_number(tcp_speed):
            self.trace.moves[first:] = [replace(move, speed_mm_s=tcp_speed) for move in self.trace.moves[first:]]
        if count > 1:
            self.circle_from(start, first)

    def _check_rotations(self, line: int, targets: list[Value], tool: Value, frame: Value) -> None:
        frames = frame[3:5] if isinstance(frame, tuple) else ()
        # A target with two parts holds joint angles.
        poses = [target for target in targets if isinstance(target, tuple) and len(target) > 2]
        for name, values in (("target", poses), ("tool", (tool[1],)), ("work object", frames)):
            if any(map(_is_no_rotation, values)):
                self.trace.bad_rotations.append((line, name))

    def _go(self, line: int, word: str, target: Value, tool: Value, frame: Value) -> None:
        tcp = pose_of(tool[1])
        used = tcp or _NO_POSE
        if isinstance(target, tuple) and len(target) == 2:
            joints = numbers(target[0], 6)
            flange = fk(self.robot, [math.radians(j) for j in joints]) if joints else None
            unknown = "target" if joints is None else "" if tcp else "tool"
            self.add_move(Move(line, word, flange and flange.compose(used), joints, used, unknown), flange)
            return
        pose, shift, in_base = pose_of(target), self.state[SHIFT], _frame_of(frame)
        # The robot holds either the tool or the work object.
        is_valid = in_base is not None and (tool[0] is None or frame[0] is None or tool[0] != frame[0])
        if pose is None or shift is None or not is_valid:
            unknown = "target" if pose is None or shift is None else "frame"
            self.add_move(Move(line, word, tool=used, unknown=unknown), None)
            return
        place = in_base.compose(shift).compose(pose)
        if tool[0] is False:
            # The tool stands in the cell and the robot brings the work object to it.
            flange = used.compose(place.inverse())
            self.add_move(Move(line, word, flange, unknown="" if tcp else "tool"), flange)
        else:
            self.add_move(Move(line, word, place, None, used, "" if tcp else "tool"), self.flange_at(place, used))
