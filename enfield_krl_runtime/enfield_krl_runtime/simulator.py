# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Executes a checked KRL module on a simulated KR 3 R540.

What is simulated: axis limits, reachability and arm configuration along every
path, programmed and resulting TCP speed, inputs that change at given times,
outputs, interrupts, BRAKE and HALT.

What is not: dynamics, torque, load, blending (C_DIS paths are run exactly through
the point), S and T of Cartesian targets, nested interrupts, collisions
(preflight.py checks those), the advance run.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import asdict, dataclass, field
from typing import Any

from enfield_core.kinematics import Pose, fk, get_robot, ik
from enfield_core.motion import (
    DEGENERATE_CIRCLE,
    CartesianPath,
    circular_path,
    follow_path,
    linear_path,
    load_settings,
    path_duration,
    peak_joint_load,
    ptp_profile,
)
from enfield_core.profiles import load_profiles, mode_speed_limit_mm_s
from enfield_krl_runtime.checker import AXIS_TYPES, struct_type
from enfield_krl_runtime.errors import (
    ACCELERATION,
    AXIS_LIMIT,
    AXIS_SPEED,
    DEADLOCK,
    MOTION_AFTER_STOP,
    NOT_INITIALISED,
    OVERSPEED,
    PAYLOAD,
    STRUCTURE,
    VALUE_RANGE,
    Finding,
    KrlError,
)
from enfield_krl_runtime.nodes import (
    Assign,
    Binary,
    Call,
    CallStatement,
    Expr,
    If,
    InterruptDeclare,
    InterruptSwitch,
    Literal,
    Loop,
    Module,
    Motion,
    RoutineDef,
    Simple,
    Stmt,
    Struct,
    Switch,
    Unary,
    Variable,
    Wait,
    walk,
)
from enfield_krl_runtime.system import load_system

COMPLETED = "completed"
HALTED = "halted"
AUTOMATIC_EXTERNAL = "EX"
TEST_MODE = "T1"
ERROR = "error"

_FRAME_KEYS = ("X", "Y", "Z", "A", "B", "C")
_MM_PER_M = 1000.0
_SPEED_TOLERANCE = 1e-6


@dataclass(frozen=True)
class InputEvent:
    """Digital input change at a simulated time."""

    time_s: float
    number: int
    value: bool


@dataclass(frozen=True)
class OutputEvent:
    time_s: float
    number: int
    value: bool
    line: int


@dataclass
class MotionRecord:
    line: int
    kind: str
    start_s: float
    end_s: float
    peak_tcp_speed_mm_s: float
    end_xyz_mm: tuple[float, float, float]
    braked: bool = False
    stop_distance_mm: float | None = None


@dataclass
class SimulationResult:
    status: str = COMPLETED
    findings: list[Finding] = field(default_factory=list)
    motions: list[MotionRecord] = field(default_factory=list)
    outputs: list[OutputEvent] = field(default_factory=list)
    messages: list[str] = field(default_factory=list)
    duration_s: float = 0.0
    halt_line: int | None = None
    restarts: int = 0

    @property
    def passed(self) -> bool:
        """Ran to the end without a finding."""
        return self.status == COMPLETED and not self.findings

    @property
    def peak_tcp_speed_mm_s(self) -> float:
        return max((m.peak_tcp_speed_mm_s for m in self.motions), default=0.0)

    def as_dict(self) -> dict[str, Any]:
        return {**asdict(self), "passed": self.passed, "peak_tcp_speed_mm_s": self.peak_tcp_speed_mm_s}


@dataclass
class _Interrupt:
    condition: Expr
    handler: str
    level: int = 0
    active: bool = False
    enabled: bool = True
    last: bool = False


@dataclass
class _Track:
    """A motion in progress: joint samples with their times."""

    samples: list[tuple[float, ...]]
    times: list[float]
    speed_at: Callable[[float], float]
    stop_samples: Callable[[int], int]
    line: int = 0
    index: int = 0
    braked: bool = False
    stop_distance_mm: float | None = None


class _Halt(Exception):
    def __init__(self, line: int) -> None:
        self.line = line


class _Resume(Exception):
    """Return to the program that declared the interrupt."""

    def __init__(self, level: int) -> None:
        self.level = level


class _Return(Exception):
    pass


class _Exit(Exception):
    pass


class Simulator:
    """
    One program run. ``tcp_limit_mm_s`` defaults to the limit of the operating mode.

    ``restarts`` is how often the operator presses Start after a HALT. A motion after such
    a restart is a finding. ``on_sample`` gets source line, time, axis angles and tool of
    every simulated position.
    """

    def __init__(
        self,
        module: Module,
        operating_mode: str = "fenced",
        tcp_limit_mm_s: float | None = None,
        inputs: Sequence[InputEvent] = (),
        start_rad: Sequence[float] | None = None,
        restarts: int = 0,
        on_sample: Callable[[int, float, tuple[float, ...], Pose], None] | None = None,
        mode_op: str = TEST_MODE,
    ) -> None:
        self._system = load_system()
        self._robot = get_robot(self._system.robot)
        self._payload_max = load_profiles().robots[self._system.robot].payload_max_kg
        self._module = module
        mode_limit = mode_speed_limit_mm_s(operating_mode)
        self._tcp_limit = min(mode_limit, tcp_limit_mm_s) if tcp_limit_mm_s is not None else mode_limit
        self._events = sorted(inputs, key=lambda e: e.time_s)
        self._inputs: dict[int, bool] = {}
        self._outputs: dict[int, bool] = {}
        self._q = tuple(start_rad) if start_rad is not None else self._robot.ready_rad
        self._time = 0.0
        null = dict.fromkeys(_FRAME_KEYS, 0.0)
        self._sys: dict[str, Any] = {
            "$VEL": {}, "$ACC": {}, "$APO": {}, "$VEL_AXIS": {}, "$ACC_AXIS": {}, "$TOOL": None, "$BASE": None,
            "$LOAD": None, "$OV_PRO": 100, "$ADVANCE": 3, "$STOPMESS": False, "$MODE_OP": mode_op, "$NULLFRAME": null, "$WORLD": null,
            "$ROBROOT": null,
        }
        self._locals: list[dict[str, Any]] = []
        self._interrupts: dict[int, _Interrupt] = {}
        self._running: list[_Interrupt] = []
        self._restarts_left = restarts
        self._on_sample = on_sample
        self._track: _Track | None = None
        self._statements = 0
        self.result = SimulationResult()

    # -- run -------------------------------------------------------------------------

    def run(self) -> SimulationResult:
        try:
            self._apply_inputs()
            self._routine(self._module.main)
        except _Halt as halt:
            self.result.status = HALTED
            self.result.halt_line = halt.line
        except KrlError as error:
            self.result.status = ERROR
            self.result.findings.append(error.finding)
        self.result.duration_s = self._time
        return self.result

    def _routine(self, routine: RoutineDef) -> None:
        scope: dict[str, Any] = {}
        for decl in routine.declarations:
            scope[decl.name] = {} if decl.size else None
        self._locals.append(scope)
        try:
            self._block(routine.body)
        except _Return:
            pass
        finally:
            self._locals.pop()

    def _block(self, statements: Sequence[Stmt]) -> None:
        for stmt in statements:
            self._statements += 1
            if self._statements > self._system.max_statements:
                raise KrlError(DEADLOCK, stmt.line, "statement limit reached, the program does not end")
            self._execute(stmt)
            self._poll_interrupts()

    def _execute(self, stmt: Stmt) -> None:
        if isinstance(stmt, Assign):
            self._assign(stmt.target, self._eval(stmt.value), stmt.line)
        elif isinstance(stmt, CallStatement):
            self._call(stmt.call)
        elif isinstance(stmt, Motion):
            self._motion(stmt)
        elif isinstance(stmt, If):
            self._block(stmt.then if self._eval(stmt.condition) else stmt.otherwise)
        elif isinstance(stmt, Loop):
            self._loop(stmt)
        elif isinstance(stmt, Switch):
            self._switch(stmt)
        elif isinstance(stmt, Wait):
            self._wait(stmt)
        elif isinstance(stmt, InterruptDeclare):
            self._declare_interrupt(stmt)
        elif isinstance(stmt, InterruptSwitch):
            self._switch_interrupt(stmt)
        elif stmt.kind == "HALT":
            self._halt(stmt)
        elif stmt.kind == "RESUME":
            raise _Resume(self._running[-1].level)
        elif stmt.kind == "BRAKE":
            self._brake(stmt)
        elif stmt.kind == "RETURN":
            raise _Return
        elif stmt.kind == "EXIT":
            raise _Exit

    def _halt(self, stmt: Stmt) -> None:
        # Without BRAKE the motion in progress is completed before the program stops.
        if self._running and self._track is not None and not self._track.braked:
            self._run_track(self._track, interruptible=False)
        self.result.halt_line = stmt.line
        if self._restarts_left == 0:
            raise _Halt(stmt.line)
        self._restarts_left -= 1
        self.result.restarts += 1

    # -- control flow ------------------------------------------------------------------

    def _loop(self, stmt: Loop) -> None:
        try:
            if stmt.kind == "FOR":
                self._for(stmt)
            while stmt.kind != "FOR":
                if stmt.kind == "WHILE" and not self._eval(stmt.condition):  # type: ignore[arg-type]
                    break
                self._tick(stmt)
                self._block(stmt.body)
                if stmt.kind == "REPEAT" and self._eval(stmt.condition):  # type: ignore[arg-type]
                    break
        except _Exit:
            pass

    def _tick(self, stmt: Stmt) -> None:
        """Counts loop passes, so that a loop without statements also ends."""
        self._statements += 1
        if self._statements > self._system.max_statements:
            raise KrlError(DEADLOCK, stmt.line, "statement limit reached, the program does not end")

    def _for(self, stmt: Loop) -> None:
        assert stmt.counter and stmt.first and stmt.last
        value = self._eval(stmt.first)
        last = self._eval(stmt.last)
        step = self._eval(stmt.step) if stmt.step else 1
        while value <= last if step > 0 else value >= last:
            self._tick(stmt)
            self._assign(stmt.counter, value, stmt.line)
            self._block(stmt.body)
            value += step

    def _switch(self, stmt: Switch) -> None:
        selector = self._eval(stmt.selector)
        for values, body in stmt.cases:
            if any(self._eval(v) == selector for v in values):
                self._block(body)
                return
        self._block(stmt.default)

    def _wait(self, stmt: Wait) -> None:
        if stmt.kind == "SEC":
            end = self._time + max(0.0, float(self._eval(stmt.value)))
            while self._events and self._events[0].time_s <= end:
                self._advance_to(max(self._time, self._events[0].time_s))
                self._poll_interrupts()
            self._advance_to(max(self._time, end))
            return
        while not self._eval(stmt.value):
            if not self._events:
                raise KrlError(DEADLOCK, stmt.line, "WAIT FOR condition never becomes true with the given inputs")
            self._advance_to(max(self._time, self._events[0].time_s))
            self._poll_interrupts()

    # -- time, inputs, interrupts ----------------------------------------------------------

    def _advance_to(self, time_s: float) -> None:
        self._time = time_s
        self._apply_inputs()

    def _apply_inputs(self) -> None:
        while self._events and self._events[0].time_s <= self._time:
            event = self._events.pop(0)
            self._inputs[event.number] = event.value

    def _declare_interrupt(self, stmt: InterruptDeclare) -> None:
        self._interrupts[stmt.priority] = _Interrupt(stmt.condition, stmt.handler.name, len(self._locals))
        if len(self._interrupts) > self._system.max_interrupts:
            raise KrlError(STRUCTURE, stmt.line, f"more than {self._system.max_interrupts} interrupts declared")

    def _switch_interrupt(self, stmt: InterruptSwitch) -> None:
        if stmt.priority is not None and stmt.priority not in self._interrupts:
            raise KrlError(STRUCTURE, stmt.line, f"interrupt {stmt.priority} is not declared")
        for priority, interrupt in self._interrupts.items():
            if stmt.priority not in (None, priority):
                continue
            if stmt.action in ("ON", "OFF"):
                interrupt.active = stmt.action == "ON"
                interrupt.last = bool(self._eval(interrupt.condition))
            else:
                interrupt.enabled = stmt.action == "ENABLE"

    def _poll_interrupts(self) -> None:
        """Edge-triggered; interrupts do not nest here."""
        if self._running:
            return
        for priority in sorted(self._interrupts):
            interrupt = self._interrupts[priority]
            if not interrupt.active:
                continue
            now = bool(self._eval(interrupt.condition))
            rising = now and not interrupt.last
            interrupt.last = now
            if rising and interrupt.enabled:
                self._run_handler(interrupt)

    def _run_handler(self, interrupt: _Interrupt) -> None:
        routine = self._module.routine(interrupt.handler)
        assert routine is not None
        if len(self._locals) == interrupt.level and any(
            isinstance(s, Simple) and s.kind == "RESUME" for s in walk(routine.body)
        ):
            detail = f"{routine.name} uses RESUME, but no subprogram is running that it could leave"
            raise KrlError(STRUCTURE, routine.line, detail)
        self._running.append(interrupt)
        try:
            self._routine(routine)
        finally:
            self._running.pop()

    # -- expressions -----------------------------------------------------------------------

    def _eval(self, node: Expr) -> Any:
        if isinstance(node, Literal):
            return node.value
        if isinstance(node, Struct):
            return {name: self._eval(value) for name, value in node.fields}
        if isinstance(node, Variable):
            return self._read(node)
        if isinstance(node, Unary):
            value = self._eval(node.operand)
            return not value if node.op == "NOT" else -value if node.op == "-" else value
        if isinstance(node, Call):
            return self._function(node)
        return self._binary(node)

    def _binary(self, node: Binary) -> Any:
        a, b = self._eval(node.left), self._eval(node.right)
        if node.op == "/":
            if b == 0:
                raise KrlError(VALUE_RANGE, node.line, "division by zero")
            return int(a / b) if isinstance(a, int) and isinstance(b, int) else a / b
        if node.op == ":":
            return _frame_dict(_pose(a).compose(_pose(b)))
        return {
            "+": lambda: a + b, "-": lambda: a - b, "*": lambda: a * b,
            "==": lambda: a == b, "<>": lambda: a != b, "<": lambda: a < b, ">": lambda: a > b,
            "<=": lambda: a <= b, ">=": lambda: a >= b,
            "AND": lambda: a and b, "OR": lambda: a or b, "EXOR": lambda: a != b,
        }[node.op]()

    def _function(self, node: Call) -> float:
        value = float(self._eval(node.args[0]))  # type: ignore[arg-type]
        if node.name == "SQRT" and value < 0.0:
            raise KrlError(VALUE_RANGE, node.line, "square root of a negative number")
        return {
            "ABS": abs,
            "SQRT": math.sqrt,
            "SIN": lambda v: math.sin(math.radians(v)),
            "COS": lambda v: math.cos(math.radians(v)),
        }[node.name](value)

    def _read(self, node: Variable) -> Any:
        if node.name == "$IN":
            return self._inputs.get(self._eval(node.index), False)  # type: ignore[arg-type]
        if node.name == "$OUT":
            return self._outputs.get(self._eval(node.index), False)  # type: ignore[arg-type]
        if node.name == "$POS_ACT":
            value: Any = _frame_dict(self._pose_in_base(node.line))
        elif node.name == "$AXIS_ACT":
            value = {f"A{i}": math.degrees(v) for i, v in enumerate(self._q, 1)}
        else:
            store = self._locals[-1] if self._locals and node.name in self._locals[-1] else self._sys
            value = store.get(node.name)
            if node.index is not None and value is not None:
                value = value.get(self._eval(node.index))
        for component in node.path:
            value = None if value is None else value.get(component)
        if value is None:
            raise KrlError(NOT_INITIALISED, node.line, f"{_text(node)} is used before it has a value")
        return value

    def _assign(self, target: Variable, value: Any, line: int) -> None:
        if target.name == "$OUT":
            number = self._eval(target.index)  # type: ignore[arg-type]
            self._outputs[number] = value
            self.result.outputs.append(OutputEvent(self._time, number, value, line))
            return
        info = self._system.variables.get(target.name)
        if info is not None and info.type == "INT":
            value = round(value)
        if info is not None and info.range and not info.range[0] <= value <= info.range[1]:
            raise KrlError(VALUE_RANGE, line, f"{target.name} = {value} is outside {info.range[0]}..{info.range[1]}")
        store = self._locals[-1] if self._locals and target.name in self._locals[-1] else self._sys
        if target.path:
            root = store.get(target.name)
            root = {} if root is None else dict(root)
            node = root
            for component in target.path[:-1]:
                node[component] = dict(node.get(component) or {})
                node = node[component]
            node[target.path[-1]] = value
            store[target.name] = root
        elif target.index is not None:
            store[target.name][self._eval(target.index)] = value
        else:
            store[target.name] = value
        if target.name == "$LOAD":
            self._check_payload(line)

    def _check_payload(self, line: int) -> None:
        mass = (self._sys["$LOAD"] or {}).get("M")
        if mass is not None and not 0.0 <= mass <= self._payload_max:
            self._find(PAYLOAD, line, f"$LOAD.M = {mass:g} kg is outside 0..{self._payload_max:g} kg")

    def _call(self, call: Call) -> None:
        routine = self._module.routine(call.name)
        if routine is not None:
            level = len(self._locals)
            try:
                self._routine(routine)
            except _Resume as resume:
                if resume.level != level:
                    raise
        elif call.name == "BAS":
            self._bas(call)
        elif call.args:
            self.result.messages.append(str(self._eval(call.args[0])))  # type: ignore[arg-type]

    def _bas(self, call: Call) -> None:
        command = self._eval(call.args[0])  # type: ignore[arg-type]
        value = self._eval(call.args[1]) if len(call.args) > 1 and call.args[1] is not None else 0.0
        init = self._system.initmov
        axes = range(1, len(self._robot.joints) + 1)
        if command == "INITMOV":
            self._sys["$VEL"] = {"CP": init.vel_cp_m_s}
            self._sys["$ACC"] = {"CP": init.acc_cp_m_s2}
            self._sys["$APO"] = {"CDIS": init.apo_cdis_mm}
            self._sys["$VEL_AXIS"] = dict.fromkeys(axes, init.axis_percent)
            self._sys["$ACC_AXIS"] = dict.fromkeys(axes, init.axis_percent)
            self._sys["$BASE"] = self._sys["$NULLFRAME"]
            self._sys["$TOOL"] = self._sys["$NULLFRAME"]
        elif command in ("VEL_CP", "ACC_CP"):
            self._sys["$" + command[:3]] = {"CP": float(value)}
        else:
            self._sys[f"${command[:3]}_AXIS"] = dict.fromkeys(axes, round(value))

    # -- motion --------------------------------------------------------------------------------

    def _find(self, kind: str, line: int, detail: str) -> None:
        self.result.findings.append(Finding(kind, line, detail))

    def _system_frame(self, name: str, line: int) -> Pose:
        value = self._sys[name]
        if value is None:
            raise KrlError(NOT_INITIALISED, line, f"{name} is not set")
        return _pose(value)

    def _pose_in_base(self, line: int) -> Pose:
        tcp = fk(self._robot, self._q, self._system_frame("$TOOL", line))
        return self._system_frame("$BASE", line).inverse().compose(tcp)

    def _target_pose(self, value: dict[str, float], line: int) -> Pose:
        """Target in the robot base frame; components that are left out keep their value."""
        if any(k not in value for k in _FRAME_KEYS):
            value = {**_frame_dict(self._pose_in_base(line)), **value}
        return self._system_frame("$BASE", line).compose(_pose(value))

    def _check_first_motion(self, stmt: Motion) -> None:
        """Only a PTP that fixes all axes is unambiguous as first motion."""
        value = self._eval(stmt.target)
        if stmt.kind != "PTP" or not ({"S", "T"} <= value.keys() or "A1" in value):
            raise KrlError(STRUCTURE, stmt.line, "the first motion must be a PTP to axis angles or to a pose with S and T")

    def _motion(self, stmt: Motion) -> None:
        if not self.result.motions:
            self._check_first_motion(stmt)
        track = self._ptp(stmt) if stmt.kind == "PTP" else self._cartesian(stmt)
        record = MotionRecord(stmt.line, stmt.kind, self._time, self._time, track.speed_at(-1.0), (0.0, 0.0, 0.0))
        if record.peak_tcp_speed_mm_s > self._tcp_limit * (1.0 + _SPEED_TOLERANCE):
            self._find(OVERSPEED, stmt.line, f"TCP reaches {record.peak_tcp_speed_mm_s:.0f} mm/s in this {stmt.kind}, limit {self._tcp_limit:.0f} mm/s")
        track.line = stmt.line
        self._track = track
        try:
            self._run_track(track, interruptible=True)
        finally:
            record.end_s = self._time
            record.end_xyz_mm = fk(self._robot, self._q, self._system_frame("$TOOL", stmt.line)).xyz_mm
            record.braked = track.braked
            record.stop_distance_mm = track.stop_distance_mm
            self.result.motions.append(record)
            self._track = None

    def _run_track(self, track: _Track, interruptible: bool) -> None:
        while track.index < len(track.samples) - 1:
            step = track.times[track.index + 1] - track.times[track.index]
            track.index += 1
            self._check_restart(track)
            self._q = track.samples[track.index]
            self._advance_to(self._time + step)
            self._sample(track.line)
            if interruptible:
                self._poll_interrupts()

    def _check_restart(self, track: _Track) -> None:
        if self.result.restarts and all(f.kind != MOTION_AFTER_STOP for f in self.result.findings):
            self._find(MOTION_AFTER_STOP, track.line, "the robot moves when the operator presses Start after the stop")

    def _sample(self, line: int) -> None:
        if self._on_sample is not None:
            self._on_sample(line, self._time, self._q, self._system_frame("$TOOL", line))

    def _brake(self, stmt: Simple) -> None:
        if not self._running:
            raise KrlError(STRUCTURE, stmt.line, "BRAKE outside an interrupt routine aborts the program")
        track = self._track
        if track is None or track.index >= len(track.samples) - 1:
            return
        tool = self._system_frame("$TOOL", stmt.line)
        before = fk(self._robot, self._q, tool).xyz_mm
        distance = 0.0
        for _ in range(track.stop_samples(track.index)):
            if track.index >= len(track.samples) - 1:
                break
            step = track.times[track.index + 1] - track.times[track.index]
            track.index += 1
            self._q = track.samples[track.index]
            # Mean speed while braking is half of the travel speed.
            self._advance_to(self._time + 2.0 * step)
            self._sample(track.line)
            after = fk(self._robot, self._q, tool).xyz_mm
            distance += math.dist(before, after)
            before = after
        track.braked = True
        track.stop_distance_mm = distance

    def _axis_percent(self, name: str, line: int) -> list[float]:
        values = [self._sys[name].get(i) for i in range(1, len(self._robot.joints) + 1)]
        if None in values:
            raise KrlError(NOT_INITIALISED, line, f"{name} is not set for every axis")
        return [v * self._sys["$OV_PRO"] / 100.0 if name == "$VEL_AXIS" else float(v) for v in values]

    def _ptp(self, stmt: Motion) -> _Track:
        velocity = self._axis_percent("$VEL_AXIS", stmt.line)
        acceleration = self._axis_percent("$ACC_AXIS", stmt.line)
        value = self._eval(stmt.target)
        tool = self._system_frame("$TOOL", stmt.line)
        if "A1" in value or any(f"A{i}" in value for i in range(2, 7)):
            end = tuple(math.radians(value[f"A{i}"]) if f"A{i}" in value else q for i, q in enumerate(self._q, 1))
            broken = self._robot.limit_violations(end)
            if broken:
                raise KrlError(AXIS_LIMIT, stmt.line, "; ".join(broken))
        else:
            solution = ik(self._robot, self._target_pose(value, stmt.line), self._q, tool)
            if not solution:
                raise KrlError(str(solution.reason), stmt.line, solution.detail)
            end = solution.q_rad  # type: ignore[assignment]
        if max(velocity) <= 0.0:
            raise KrlError(DEADLOCK, stmt.line, "program override $OV_PRO is 0, the robot does not move")
        profile = ptp_profile(self._robot, self._q, end, velocity, tool)
        count = load_settings().ptp_samples if profile.duration_s > 0.0 else 0
        start = self._q
        samples = [tuple(a + (b - a) * i / count for a, b in zip(start, end)) if count else start for i in range(count + 1)]
        times = [profile.duration_s * i / count if count else 0.0 for i in range(count + 1)]
        axis_accel = math.radians(self._system.axis_accel_deg_s2)

        def stop_samples(_: int) -> int:
            stop_time = max(
                abs(b - a) / profile.duration_s / (axis_accel * pct / 100.0)
                for a, b, pct in zip(start, end, acceleration)
            )
            return math.ceil(count * stop_time / 2.0 / profile.duration_s)

        return _Track(samples, times, lambda _: profile.peak_tcp_speed_mm_s, stop_samples)

    def _cartesian(self, stmt: Motion) -> _Track:
        tool = self._system_frame("$TOOL", stmt.line)
        speed, accel = self._sys["$VEL"].get("CP"), self._sys["$ACC"].get("CP")
        if speed is None or accel is None:
            raise KrlError(NOT_INITIALISED, stmt.line, "$VEL.CP and $ACC.CP must be set before a CP motion")
        if speed <= 0.0 or accel <= 0.0:
            raise KrlError(VALUE_RANGE, stmt.line, "$VEL.CP and $ACC.CP must be positive")
        if accel > self._system.acc_cp_max_m_s2:
            self._find(ACCELERATION, stmt.line, f"$ACC.CP = {accel:g} m/s2 exceeds {self._system.acc_cp_max_m_s2:g} m/s2")
        path = self._path(stmt, tool)
        followed = follow_path(self._robot, self._q, path, tool)
        if not followed:
            raise KrlError(str(followed.reason), stmt.line, followed.detail)
        v = speed * _MM_PER_M * self._sys["$OV_PRO"] / 100.0
        if v <= 0.0:
            raise KrlError(DEADLOCK, stmt.line, "program override $OV_PRO is 0, the robot does not move")
        load, joint = peak_joint_load(self._robot, followed.q_samples, path, v)
        if load > 1.0:
            self._find(AXIS_SPEED, stmt.line, f"{joint} would need {100.0 * load:.0f} % of its maximum speed at {v:.0f} mm/s")
        return _cartesian_track(followed.q_samples, path, v, accel * _MM_PER_M)

    def _path(self, stmt: Motion, tool: Pose) -> CartesianPath:
        start = fk(self._robot, self._q, tool)
        end = self._target_pose(self._eval(stmt.target), stmt.line)
        if stmt.via is None:
            return linear_path(start, end)
        circle = circular_path(start, self._target_pose(self._eval(stmt.via), stmt.line), end)
        if circle is None:
            raise KrlError(DEGENERATE_CIRCLE, stmt.line, "start, auxiliary and end point do not form a circle")
        return circle

    # -- static target scan ----------------------------------------------------------------------

    def scan_targets(self) -> list[Finding]:
        """Check every constant motion target of the module, whatever the control flow does."""
        findings = []
        for stmt in (s for routine in self._module.routines for s in walk(routine.body)):
            try:
                if isinstance(stmt, Assign) and stmt.target.name in ("$TOOL", "$BASE"):
                    self._assign(stmt.target, self._eval(stmt.value), stmt.line)
                elif isinstance(stmt, Motion):
                    findings += self._scan_motion(stmt)
            except KrlError as error:
                findings.append(error.finding)
        return findings

    def _scan_motion(self, stmt: Motion) -> list[Finding]:
        if not isinstance(stmt.target, Struct):
            return []
        value = self._eval(stmt.target)
        if struct_type(stmt.target) in AXIS_TYPES:
            q = [math.radians(value.get(f"A{i}", math.degrees(v))) for i, v in enumerate(self._q, 1)]
            return [Finding(AXIS_LIMIT, stmt.line, d) for d in self._robot.limit_violations(q)]
        tool = self._system_frame("$TOOL", stmt.line)
        solution = ik(self._robot, self._target_pose(value, stmt.line), self._robot.ready_rad, tool)
        return [] if solution else [Finding(str(solution.reason), stmt.line, solution.detail)]


def _cartesian_track(samples: list[tuple[float, ...]], path: CartesianPath, v: float, a: float) -> _Track:
    """Trapezoidal speed profile along the path."""
    count = len(samples) - 1
    length = path.length_mm
    if length == 0.0:
        duration = path_duration(path, v)
        return _Track(samples, [duration * i / count for i in range(count + 1)], lambda _: 0.0, lambda _: 0)
    # A large change of orientation on a short path sets the pace instead of the TCP speed.
    cruise = min(v, length / path_duration(path, v), math.sqrt(length * a))
    ramp = cruise * cruise / (2.0 * a)

    def speed_at(distance: float) -> float:
        if distance < 0.0:
            return cruise
        return min(cruise, math.sqrt(2.0 * a * max(0.0, min(distance, length - distance))))

    def time_at(distance: float) -> float:
        if distance <= ramp:
            return math.sqrt(2.0 * distance / a)
        if distance <= length - ramp:
            return cruise / a + (distance - ramp) / cruise
        total = 2.0 * cruise / a + max(0.0, length - 2.0 * ramp) / cruise
        return total - math.sqrt(2.0 * max(0.0, length - distance) / a)

    def stop_samples(index: int) -> int:
        now = speed_at(length * index / count)
        return math.ceil(now * now / (2.0 * a) / (length / count))

    times = [time_at(length * i / count) for i in range(count + 1)]
    return _Track(samples, times, speed_at, stop_samples)


def _pose(value: dict[str, float]) -> Pose:
    return Pose.from_zyx_deg(*(float(value.get(k, 0.0)) for k in _FRAME_KEYS))


def _frame_dict(pose: Pose) -> dict[str, float]:
    return dict(zip(_FRAME_KEYS, (*pose.xyz_mm, *pose.zyx_deg)))


def _text(node: Variable) -> str:
    index = "[..]" if node.index is not None else ""
    return ".".join((node.name + index, *node.path))
