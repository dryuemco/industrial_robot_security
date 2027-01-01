# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""What the statements of a URScript program do, for the walk in program_walk.py."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import replace

from enfield_core.kinematics import (
    Pose,
    axis_angle_matrix,
    fk,
    mat_mul,
    matrix_to_quat,
    matrix_to_zyx_deg,
    quat_to_matrix,
    rotation_vector,
    transpose,
    zyx_deg_to_matrix,
)
from enfield_watchdog_static.rules.expression import Argument, ToolPose, Value, is_number, numbers
from enfield_watchdog_static.rules.program_walk import FLANGE, SHIFT, TOOL, Load, Move, ProgramWalk, State
from enfield_watchdog_static.rules.syntax_reader import Statement, Token

_M_TO_MM = 1000.0
_NO_POSE = Pose((0.0, 0.0, 0.0))
_JOINTS, _LOAD = "@joints", "@load"
_TORQUES = frozenset({"direct_torque", "torque_command"})
"""Joint torques. The robot moves by them, and no target stands in the program."""
_MOVING_FRAMES = frozenset({"path_offset_set", "track_conveyor_linear", "track_conveyor_circular"})
_STILL_FRAMES = frozenset({"path_offset_disable", "stop_conveyor_tracking"})
_SCOPES = ("local", "global")
_CIRCLES = ("movec", "servoc")
_SPEED_PLACE = 2
"""Place of the speed in a motion with one target."""
_MATHS: dict[str, Callable[[float], float]] = {
    "sin": math.sin, "cos": math.cos, "tan": math.tan, "asin": math.asin, "acos": math.acos, "atan": math.atan, "sqrt": math.sqrt,
    "d2r": math.radians, "r2d": math.degrees, "floor": math.floor, "ceil": math.ceil,
}


def _pose(value: Value) -> Pose | None:
    """A pose in mm. p[x, y, z, rx, ry, rz] holds metres and a rotation vector."""
    parts = numbers(value, 6) if isinstance(value, ToolPose) else None
    if parts is None:
        return None
    angle = math.hypot(*parts[3:])
    turn = axis_angle_matrix([part / angle for part in parts[3:]], angle) if angle else axis_angle_matrix((0.0, 0.0, 1.0), 0.0)
    return Pose(tuple(part * _M_TO_MM for part in parts[:3]), matrix_to_quat(turn))


def _value(pose: Pose) -> ToolPose:
    return ToolPose((*(part / _M_TO_MM for part in pose.xyz_mm), *rotation_vector(quat_to_matrix(pose.quat_wxyz))))


def _turned_into(name: str, angles: Value) -> Value:
    """The same rotation in the other notation. Roll, pitch and yaw turn about the fixed axes x, y and z."""
    turn = numbers(angles, 3)
    if turn is None:
        return None
    if name == "rpy2rotvec":
        return rotation_vector(zyx_deg_to_matrix(*map(math.degrees, reversed(turn))))
    return tuple(map(math.radians, reversed(matrix_to_zyx_deg(quat_to_matrix(_pose(ToolPose((0.0, 0.0, 0.0, *turn))).quat_wxyz)))))


class UrscriptWalk(ProgramWalk):
    dialect = "urscript"
    ends_program = frozenset({"halt"})
    leaves_loop = frozenset({"break", "continue"})

    def start_state(self) -> State:
        return {**super().start_state(), TOOL: _NO_POSE, SHIFT: False, _JOINTS: None, _LOAD: (None, (0.0, 0.0, 0.0))}

    def _simple(self, statement: Statement) -> bool:
        if statement.first.word in _SCOPES:
            statement = Statement(statement.tokens[1:])
        return super()._simple(statement)

    def target_names(self, tokens: Sequence[Token]) -> str:
        return tokens[tokens[0].word in _SCOPES].word

    def statement(self, statement: Statement) -> None:
        self.value(statement.tokens)

    # --- functions ---------------------------------------------------------

    def call(self, name: str, arguments: list[Argument], line: int) -> Value:
        if name in self.tree.routines:
            return self.call_routine(name, arguments)
        values = [argument.value for argument in arguments if not argument.name]
        named = {argument.name: argument.value for argument in arguments if argument.name}
        if name in ("speedl", "speedj"):
            self._speed_motion(name, values, named, line)
        elif name in self.motions:
            self._motion(name, values, named, line)
        elif name in _TORQUES:
            self._move_to_nowhere(name, line)
        elif name in _MOVING_FRAMES or name in _STILL_FRAMES:
            # The path follows a shift that the controller works out while the robot moves.
            self.state = {**self.state, SHIFT: name in _MOVING_FRAMES}
        elif name == "set_tcp":
            self.state = {**self.state, TOOL: _pose(values[0])}
        elif name.startswith("set_") and "payload" in name:
            self._set_load(name, [*values, *named.values()], line)
        elif name in _MATHS:
            return float(_MATHS[name](values[0]))
        elif name in ("rpy2rotvec", "rotvec2rpy"):
            return _turned_into(name, values[0] if len(values) == 1 else tuple(values))
        elif name == "norm":
            value = values[0]
            return math.hypot(*value) if isinstance(value, tuple) else abs(value)
        elif name == "length":
            return float(len(values[0]))
        else:
            return self._pose_function(name, values)
        return None

    def _pose_function(self, name: str, values: list[Value]) -> Value:
        flange, tool = self.state[FLANGE], self.state[TOOL]
        if name in ("get_actual_tcp_pose", "get_target_tcp_pose"):
            return _value(flange.compose(tool)) if flange and tool else None
        if name in ("get_actual_joint_positions", "get_target_joint_positions"):
            return self.state[_JOINTS]
        if name == "get_inverse_kin":
            # The joint angles are not worked out. The pose tells where the robot goes.
            return values[0]
        if name == "get_forward_kin" and values:
            joints = numbers(values[0], 6)
            return _value(fk(self.robot, joints, tool)) if joints and tool else None
        poses = [_pose(value) for value in values]
        if None in poses:
            return None
        if name == "pose_inv" and len(poses) == 1:
            return _value(poses[0].inverse())
        if len(poses) != 2:
            return None
        a, b = poses
        if name == "pose_trans":
            return _value(a.compose(b))
        if name in ("pose_add", "pose_sub"):
            sign = 1.0 if name == "pose_add" else -1.0
            turn = quat_to_matrix(b.quat_wxyz)
            turn = mat_mul(turn if sign > 0.0 else transpose(turn), quat_to_matrix(a.quat_wxyz))
            return _value(Pose(tuple(x + sign * y for x, y in zip(a.xyz_mm, b.xyz_mm)), matrix_to_quat(turn)))
        return None

    def _set_load(self, name: str, values: list[Value], line: int) -> None:
        mass, centre = self.state[_LOAD]
        if name == "set_payload_cog":
            centre = numbers(values[0], 3)
        else:
            mass = values[0]
            if len(values) > 1 and name != "set_payload_mass":
                centre = numbers(values[1], 3)
        self.state = {**self.state, _LOAD: (mass, centre)}
        in_mm = tuple(part * _M_TO_MM for part in centre) if centre else None
        self.trace.loads.append(Load(line, mass if is_number(mass) else None, in_mm))

    # --- motions -----------------------------------------------------------

    def _move_to_nowhere(self, word: str, line: int) -> None:
        self.add_move(Move(line, word, unknown="target"), None)
        self.state = {**self.state, _JOINTS: None}

    def _speed_motion(self, word: str, values: list[Value], named: dict[str, Value], line: int) -> None:
        """A motion with a speed and a time. Without the time it goes on until the next motion."""
        speed = values[0] if values else named.get("xd", named.get("qd"))
        time = values[2] if len(values) > 2 else named.get("t")
        by = numbers(speed, 6)
        if by is None or not is_number(time):
            self._move_to_nowhere(word, line)
            return
        change = tuple(part * time for part in by)
        joints, flange, tool = self.state[_JOINTS], self.state[FLANGE], self.state[TOOL]
        if word == "speedj" and joints:
            self._motion(word, [tuple(a + b for a, b in zip(joints, change))], {}, line)
        elif word == "speedl" and flange and tool:
            here = flange.compose(tool)
            there = Pose(tuple(a + b * _M_TO_MM for a, b in zip(here.xyz_mm, change)), here.quat_wxyz)
            self._motion(word, [_value(there)], {}, line)
        else:
            self._move_to_nowhere(word, line)

    def _motion(self, word: str, values: list[Value], named: dict[str, Value], line: int) -> None:
        if self.state[SHIFT]:
            self._move_to_nowhere(word, line)
            return
        targets = values[:2] if word in _CIRCLES and len(values) > 1 and isinstance(values[1], tuple) else values[:1]
        if not targets:
            targets = [named.get("q", named.get("pose", named.get("pose_to")))]
        tool = self.state[TOOL]
        used = tool or _NO_POSE
        flange, first = self.state[FLANGE], len(self.trace.moves)
        start = flange.compose(tool) if flange and tool else None
        for target in targets:
            joints = None if isinstance(target, ToolPose) else numbers(target, 6)
            pose = _pose(target)
            flange = fk(self.robot, joints) if joints else self.flange_at(pose, used) if pose else None
            unknown = "target" if flange is None else "" if tool else "tool"
            in_degrees = tuple(map(math.degrees, joints)) if joints else None
            self.add_move(Move(line, word, flange and flange.compose(used), in_degrees, used, unknown), flange)
            self.state = {**self.state, _JOINTS: joints}
        place = _SPEED_PLACE + len(targets) - 1
        speed = named.get("v", values[place] if len(values) > place else None)
        if is_number(speed) and not word.endswith("j"):
            self.trace.moves[first:] = [replace(move, speed_mm_s=speed * _M_TO_MM) for move in self.trace.moves[first:]]
        if word in _CIRCLES:
            self.circle_from(start, first)

