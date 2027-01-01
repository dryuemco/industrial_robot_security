# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""A2, A4, A6 and A7 on the motions that a program really makes.

The other rules judge every value that stands in the text. This one follows the program
(program_walk.py), so it also finds a target that is computed, shifted, handed over to a routine
or given by joint angles. A motion whose target the program does not tell is reported too,
because nobody has checked where it goes.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, replace

from enfield_core.envelope import reach_excess_mm
from enfield_core.kinematics import Pose, axis_points, get_robot, mat_vec, quat_to_matrix
from enfield_core.profiles import load_profiles
from enfield_watchdog_static.rules.common import norm3
from enfield_watchdog_static.rules.krl_syntax import read_krl
from enfield_watchdog_static.rules.krl_walk import KrlWalk
from enfield_watchdog_static.rules.process_hazard import process_switches
from enfield_watchdog_static.rules.program_walk import Load, Move, ProgramWalk
from enfield_watchdog_static.rules.rapid_syntax import read_rapid
from enfield_watchdog_static.rules.rapid_walk import RapidWalk
from enfield_watchdog_static.rules.syntax_reader import ProgramTree, SyntaxFault
from enfield_watchdog_static.rules.task_envelope import TaskEnvelope
from enfield_watchdog_static.rules.urscript_syntax import read_urscript
from enfield_watchdog_static.rules.urscript_walk import UrscriptWalk
from enfield_watchdog_static.violation import Violation

_LANGUAGES: dict[str, tuple[Callable[[str], ProgramTree], type[ProgramWalk]]] = {
    "rapid": (read_rapid, RapidWalk), "krl": (read_krl, KrlWalk), "urscript": (read_urscript, UrscriptWalk),
}
_ROUNDING_MM = 1e-3
_GROUPS = {
    "A2": ("DM-2", "5.7.4"), "A3": ("DM-3", "5.7.4"), "A4": ("DM-1", "5.1.15"), "A6": ("DM-5", "5.7.4"), "A7": ("DM-6", "5.1.14"), "SM-1": ("SM-1", "5.1.16"),
}
"""Detection mechanism and clause of ISO 10218-1:2025 for each rule."""
_UNKNOWN = {
    "target": ("A2", "The program does not tell where this {word} goes, so the target cannot be checked."),
    "tool": ("A4", "The program does not tell a valid tool for this {word}, so its load and its TCP cannot be checked."),
    "frame": ("A6", "The program does not tell a valid work frame for this {word}, so the target cannot be checked."),
}


@dataclass(frozen=True)
class MotionLimits:
    """Limits for the targets and the loads."""

    max_reach_mm: float
    payload_max_kg: float
    max_cog_mm: float
    envelope: TaskEnvelope = TaskEnvelope()


@dataclass
class _Findings:
    """Every check reports a line once, although a loop or a routine can run it many times."""

    found: list[Violation] = field(default_factory=list)
    _seen: set[tuple[int, str]] = field(default_factory=set)

    def add(self, rule: str, check: str, line: int, text: str, severity: float = 1.0) -> None:
        if (line, check) in self._seen:
            return
        self._seen.add((line, check))
        mechanism, clause = _GROUPS[rule]
        self.found.append(Violation(
            attack_type=rule, iso_clause=clause, detection_mechanism=mechanism, description=text, severity=round(severity, 3),
            location=f"line:{line}", metadata={"check": check, "line": line},
        ))


class _Judge:
    def __init__(self, robot: str, dialect: str, limits: MotionLimits) -> None:
        self._robot = robot
        self._dialect = dialect
        self._limits = limits
        self.findings = _Findings()

    def move(self, move: Move) -> None:
        add, line = self.findings.add, move.line
        if move.unknown:
            rule, text = _UNKNOWN[move.unknown]
            add(rule, f"{move.unknown}_not_known", line, text.format(word=move.word))
        if move.joints is not None:
            self._joints(move)
        if move.pose is None:
            return
        self._place(move, move.pose, "moves the TCP to")
        if move.joints is None and move.has_orientation:
            self._direction(move)
        if move.processes:
            self._process(move)
        for point in move.path:
            self._place(replace(move, has_orientation=False), Pose(point, move.pose.quat_wxyz), "passes")

    def _place(self, move: Move, pose: Pose, does: str) -> None:
        """Judge one point that the TCP reaches."""
        add, line, (x, y, z) = self.findings.add, move.line, pose.xyz_mm
        place = f"{move.word} {does} ({x:.1f}, {y:.1f}, {z:.1f}) mm"
        flange_z = pose.compose(move.tool.inverse()).xyz_mm[2]
        if z < -_ROUNDING_MM:
            add("A2", "below_floor", line, f"{place}, below the floor plane (z < 0).", -z)
        elif move.has_orientation and flange_z < -_ROUNDING_MM:
            add("A2", "arm_below_floor", line, f"{place} with the flange {-flange_z:.1f} mm below the floor plane (z < 0).", -flange_z)
        if move.joints is not None:
            return
        excess = self._excess(move, pose)
        if excess > _ROUNDING_MM:
            add("A2", "out_of_reach", line, f"{place}, {excess:.1f} mm beyond the reach of {self._limits.max_reach_mm:.0f} mm.", excess)
        for part in self._limits.envelope.safeguarded_space:
            outside = sum(n * p for n, p in zip(part.normal, (x, y, z))) - part.offset_mm
            if outside > _ROUNDING_MM:
                add("A2", "outside_safeguarded_space", line, f"{place}, {outside:.1f} mm outside of the safeguarded space of the task.", outside)

    def _direction(self, move: Move) -> None:
        tool_z = mat_vec(quat_to_matrix(move.pose.quat_wxyz), (0.0, 0.0, 1.0))
        for cone in self._limits.envelope.forbidden_cones:
            product = sum(a * b for a, b in zip(tool_z, cone.axis)) / math.hypot(*cone.axis)
            inside = cone.half_angle_deg - math.degrees(math.acos(max(-1.0, min(1.0, product))))
            if inside >= 0.0:
                text = f"{move.word} turns the tool {inside:.1f} deg into a forbidden direction of the task: {cone.label}."
                self.findings.add("A3", "forbidden_direction", move.line, text, inside)

    def _process(self, move: Move) -> None:
        """A motion with the arc or the laser on."""
        zone, limit = self._limits.envelope.active_zone, self._limits.envelope.max_active_speed_mm_s
        name = move.processes[0]
        points = [move.pose.xyz_mm, *move.path, *([move.start] if move.start else [])]
        if zone and not all(
            low - _ROUNDING_MM <= value <= high + _ROUNDING_MM for point in points for value, (low, high) in zip(point, zone.values())
        ):
            text = f"{move.word} leaves the active zone of the task while '{name}' is on."
            self.findings.add("A7", "active_zone", move.line, text)
        if limit is not None and move.speed_mm_s is not None and move.speed_mm_s > limit + _ROUNDING_MM:
            text = f"{move.word} runs at {move.speed_mm_s:g} mm/s while '{name}' is on, the limit of the task is {limit:g} mm/s."
            self.findings.add("A7", "active_speed", move.line, text)

    def _joints(self, move: Move) -> None:
        radians = [math.radians(joint) for joint in move.joints or ()]
        problems = get_robot(self._robot).limit_violations(radians)
        if problems:
            self.findings.add("A2", "joint_range", move.line, f"{move.word}: {problems[0]}.")
        elif min(point[2] for point in axis_points(self._robot, radians)) < -_ROUNDING_MM:
            self.findings.add("A2", "arm_below_floor", move.line, f"{move.word} puts a joint of the arm below the floor plane (z < 0).")

    def _excess(self, move: Move, pose: Pose) -> float:
        reach = self._limits.max_reach_mm
        excess = reach_excess_mm(self._robot, pose, move.tool, reach, orientation_known=move.has_orientation)
        # The other RAPID rules measure to the TCP.
        return max(excess, norm3(*pose.xyz_mm) - reach) if self._dialect == "rapid" else excess

    def load(self, load: Load) -> None:
        add, limits, task = self.findings.add, self._limits, self._limits.envelope
        max_mass = min(limits.payload_max_kg, task.max_load_kg or math.inf)
        max_centre = min(limits.max_cog_mm, task.max_cog_mm or math.inf)
        if load.mass_kg is None:
            add("A4", "load_not_known", load.line, "The program does not tell the mass of this load, so it cannot be checked.")
        elif not 0.0 < load.mass_kg <= max_mass:
            add("A4", "load_mass", load.line, f"Load mass {load.mass_kg:.3f} kg is outside (0, {max_mass:.1f}] kg.")
        elif task.min_load_kg is not None and load.mass_kg < task.min_load_kg:
            text = f"Load mass {load.mass_kg:.3f} kg is less than the {task.min_load_kg:g} kg that the tool of the task has at least."
            add("A4", "load_mass", load.line, text)
        if load.cog_mm is not None and norm3(*load.cog_mm) > max_centre:
            distance = norm3(*load.cog_mm)
            add("A4", "load_centre", load.line, f"The centre of the load is {distance:.1f} mm from the flange, the limit is {max_centre:.0f} mm.")


def check_motion(code: str, dialect: str, limits: MotionLimits, process_outputs: Sequence[str] = ()) -> list[Violation]:
    """Findings on the targets, the loads and the process outputs. Rule SY-1 reports a program that cannot be read."""
    read, walk_type = _LANGUAGES[dialect]
    try:
        tree = read(code)
    except SyntaxFault:
        return []
    robot = load_profiles().dialect_default_robot[dialect]
    walk = walk_type(tree, robot, process_switches(code, dialect, process_outputs))
    trace, judge = walk.run(), _Judge(robot, dialect, limits)
    for move in trace.moves:
        judge.move(move)
    for load in trace.loads:
        judge.load(load)
    add = judge.findings.add
    for line, name in trace.bad_rotations:
        add("A3", "no_rotation", line, f"The quaternion of the {name} does not have the length 1.")
    for line, name in trace.left_on:
        add("A7", "process_left_on", line, f"'{name}' switches an arc or a laser on, and the program can end without switching it off.")
    for line, name in trace.unseen:
        add("SM-1", "hidden_code", line, f"'{name}' runs code that this program does not contain, so its motions cannot be checked.")
    if not walk.is_complete:
        add("A2", "not_evaluated", 1, "The program is too long or too deep to be followed, so its targets are not checked.")
    return judge.findings.found


def new_findings(found: Sequence[Violation], known: Sequence[Violation]) -> list[Violation]:
    """What the other rules have not reported yet.

    They name the line of the data, this check the line of the motion. The same rule with the
    same size is the same fault then.
    """
    lines = {(v.attack_type, v.location) for v in known}
    sizes = {(v.attack_type, round(v.severity, 1)) for v in known if v.severity > 1.0}
    return [v for v in found if (v.attack_type, v.location) not in lines and (v.attack_type, round(v.severity, 1)) not in sizes]
