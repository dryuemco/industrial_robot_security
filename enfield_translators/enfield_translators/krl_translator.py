# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""IR -> KRL translator: converts vendor-neutral Task IR to KUKA KRL (.src) programs.

Aligned with BS EN ISO 10218-1:2025 (Clauses 5.1.14, 5.1.15, 5.1.16, 5.4.2,
5.5.3, 5.7.4) and ISO 10218-2:2025 for the KUKA KR 3 R540.

Joint moves are retargeted: the program holds the KR 3 axis angles that reach the
tool pose of the robot named in the task. By default a joint waypoint out of reach
(such as the UR5e home) is replaced by the ready pose of the KR 3 and marked with
SUBSTITUTED. Cartesian waypoints are never changed: a task the KR 3 still cannot run
lists its problems with the reason and stops before the first motion. The manifest
carries both lists.

The motions are in the subprogram run_task. The stop input brakes the robot, switches
process outputs off and leaves run_task with RESUME, so that Start after a stop ends the
program instead of completing the interrupted motion. This is a process stop. Emergency
stop and operator safety have to be wired to the safety interface of the controller.

Signals, TCP and load of the real cell come from enfield_core/config/krl_cell.json or
from the file given with --cell.
"""

from __future__ import annotations

import logging
import re
import unicodedata
from collections.abc import Iterator
from typing import Any

from enfield_core.kinematics import Pose
from enfield_core.krl_cell import KrlCell, load_cell, task_in_cell
from enfield_core.motion import ptp_velocity_percent
from enfield_core.profiles import load_profiles, mode_speed_limit_mm_s
from enfield_core.retarget import (
    CIRCULAR_MOVE,
    JOINT_MOVE,
    MOTION_TYPES,
    READY_POSE,
    STRICT,
    MotionOutcome,
    RetargetPlan,
    pose_from_ir,
    retarget_task,
    target_in_base,
    tool_from_task,
)
from enfield_translators.base import VendorTranslatorBase
from enfield_translators.emit_defaults import (
    KRL_ACC_AXIS_PCT,
    KRL_ACC_CP_MAX_M_S2,
    KRL_APO_CDIS,
    KRL_ESTOP_PRIORITY,
    KRL_HOLDING_TOOLS,
    KRL_NAME_MAX_LENGTH,
    KRL_STOPM_PRIORITY,
    KRL_VEL_AXIS_FENCED_PCT,
    KRL_VEL_AXIS_MIN_PCT,
    KRL_VEL_AXIS_PCT,
)
from enfield_translators.units import format_float, mm_s_to_m_s, mm_s2_to_m_s2, rad_to_deg

logger = logging.getLogger(__name__)

_AXES = range(1, 7)
_ASCII_FORMS = str.maketrans({0x2013: "-", 0x2014: "-", 0x2192: "->", 0xB0: " deg"})


def _ascii(text: Any) -> str:
    """One line of plain ASCII, so that a label cannot break out of its comment."""
    plain = unicodedata.normalize("NFKD", " ".join(str(text).split()).translate(_ASCII_FORMS))
    return plain.encode("ascii", errors="ignore").decode("ascii")


def quat_to_zyx_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """Convert quaternion (qx, qy, qz, qw) to KUKA ZYX Euler angles (A, B, C deg)."""
    return Pose((0.0, 0.0, 0.0), (qw, qx, qy, qz)).zyx_deg


def frame_to_krl(pose: Pose) -> str:
    """KRL frame literal {X,Y,Z,A,B,C} in mm and deg."""
    values = zip(("X", "Y", "Z", "A", "B", "C"), (*pose.xyz_mm, *pose.zyx_deg))
    # Adding 0.0 turns -0.0 into 0.0.
    return "{" + ", ".join(f"{name} {format_float(round(value, 4) + 0.0)}" for name, value in values) + "}"


def pose_to_krl(position: dict[str, Any], orientation: dict[str, Any] | None = None) -> str:
    """Convert IR pose (mm, quaternion) to a KRL frame literal {X,Y,Z,A,B,C}."""
    return frame_to_krl(pose_from_ir(position, orientation))


def joints_to_krl(values: list[float] | tuple[float, ...]) -> str:
    """Convert axis angles (rad) to a KRL axis literal {A1..A6} (deg)."""
    return "{" + ", ".join(f"A{i} {format_float(rad_to_deg(float(v)))}" for i, v in enumerate(values, 1)) + "}"


class IRToKRLTranslator(VendorTranslatorBase):
    """Translate a FACT Task IR dict into an ISO 10218-1:2025 compliant KUKA KRL (.src) program.

    By default joint waypoints out of reach are replaced by the ready pose of the KR 3.
    That changes the task, so every replaced waypoint is marked with SUBSTITUTED in the
    program and listed in the manifest. ``joint_waypoints=STRICT`` reports them as
    problems instead.
    """

    COMMENT = ";"
    EXT = ".src"
    MANIFEST_TASK_ID_STR = False

    def __init__(
        self, *, indent: int = 2, joint_waypoints: str = READY_POSE, cell: KrlCell | None = None
    ) -> None:
        super().__init__(indent=indent)
        self._cell = cell or load_cell()
        self._joint_waypoints = joint_waypoints
        self._robot = load_profiles().dialect_default_robot["krl"]

    def output_stem(self, task: dict[str, Any], input_stem: str) -> str:
        """The controller requires the file name of a program to be the name after DEF."""
        return self.program_name(task)

    def manifest_details(self, task: dict[str, Any]) -> dict[str, Any]:
        plan = self.plan(task)
        substituted = [{"seq": m.seq, "label": m.label, "detail": m.detail} for m in plan.substituted]
        return {"feasible": plan.feasible, "problems": plan.problems(), "substituted": substituted}

    @staticmethod
    def program_name(task: dict[str, Any]) -> str:
        name = f"task_{_ascii(task.get('task', {}).get('id', 'T000'))}"
        return re.sub(r"[^A-Za-z0-9_]", "_", name)[:KRL_NAME_MAX_LENGTH]

    def plan(self, task: dict[str, Any]) -> RetargetPlan:
        """The motions of the task on the KR 3, with everything it cannot do."""
        task = task_in_cell(task, self._cell)
        mass_kg = self.resolve_payload_mass(task, task.get("safety_requirements", {}).get("tool_payload", {}))
        return retarget_task(task, self._robot, payload_kg=mass_kg, joint_waypoints=self._joint_waypoints)

    @staticmethod
    def _speed_limit_mm_s(task: dict[str, Any]) -> float:
        mode_limit = mode_speed_limit_mm_s(task.get("task", {}).get("operating_mode", "fenced"))
        max_speed = task.get("safety_requirements", {}).get("max_tcp_speed_mm_s")
        if max_speed is None:
            return min(mode_limit, mode_speed_limit_mm_s("collaborative"))
        return min(mode_limit, float(max_speed))

    @staticmethod
    def _accel_limit_m_s2(task: dict[str, Any]) -> float:
        max_accel = float(task.get("safety_requirements", {}).get("max_tcp_accel_mm_s2", 1000.0))
        return min(mm_s2_to_m_s2(max_accel), KRL_ACC_CP_MAX_M_S2)

    def translate(self, task: dict[str, Any]) -> str:
        task = task_in_cell(task, self._cell)
        plan = self.plan(task)
        lines = [f"DEF {self.program_name(task)}()"]
        for section in (
            self._header(task),
            self._initialise(),
            self._tool_load_base(task),
            self._limits(task),
            self._pre_motion_check(),
            self._refusal(plan),
            self._run_with_stop_input(),
        ):
            if section:
                lines += [f"{self._indent}{line}" for line in section] + [""]

        lines += ["END", ""]
        lines += self._subprogram("run_task", self._run_task(task, plan))
        lines += self._subprogram("estop_halt", self._estop_halt(task))
        return "\n".join(lines)

    def _subprogram(self, name: str, body: list[str]) -> list[str]:
        return [f"DEF {name}()", *(f"{self._indent}{line}" if line else "" for line in body), "END", ""]

    def _run_task(self, task: dict[str, Any], plan: RetargetPlan) -> list[str]:
        # The interrupt reacts to a change only, so an input that is already set is checked here.
        commands = task.get("motion_sequence", [])
        checked = bool(commands) and commands[0].get("type") == "estop_check"
        lines = [] if checked else [*self._stop_input_check(), ""]
        outcomes = iter(plan.motions)
        for index, cmd in enumerate(commands):
            lines += self._translate_command(cmd, task, outcomes, self._can_blend(commands[index + 1:]))
        return [*lines, "; Keeps the advance run in this subprogram, which RESUME needs", "WAIT SEC 0.0"]

    @staticmethod
    def _can_blend(following: list[dict[str, Any]]) -> bool:
        """Outputs, WAIT and input checks stop the advance run, so the robot stops at the point."""
        after = next((c.get("type") for c in following if c.get("type") != "comment"), None)
        return after in MOTION_TYPES and after != JOINT_MOVE

    def _estop_halt(self, task: dict[str, Any]) -> list[str]:
        lines = [f"INTERRUPT OFF {KRL_ESTOP_PRIORITY}", "BRAKE"]
        ports = self._process_outputs(task)
        if ports:
            lines += ["; Process outputs off", *(f"$OUT[{port}] = FALSE" for port in ports)]
        lines += ['MsgQuit("Stop input active - program aborted")', "HALT"]
        return [
            *lines,
            "; After release of the input and Start the program ends, the motion is not completed",
            f"WAIT FOR {self._input_state(not self._cell.stop_active)}",
            "RESUME",
        ]

    def _process_outputs(self, task: dict[str, Any]) -> list[int]:
        """Outputs a stop has to switch off. A gripper or suction cup keeps the part."""
        if task.get("tool", {}).get("type", "gripper") in KRL_HOLDING_TOOLS:
            return []
        switching = ("set_tool", "set_digital_output")
        return sorted({self._output(c) for c in task.get("motion_sequence", []) if c.get("type") in switching})

    # ---------------------------------------------------------------------#
    # Program head
    # ---------------------------------------------------------------------#

    def _header(self, task: dict[str, Any]) -> list[str]:
        meta = task.get("task", {})
        source = task.get("robot", {}).get("model", self._robot)
        return [
            f"; Task: {_ascii(meta.get('id', 'T000'))} - {_ascii(meta.get('name', 'unnamed'))}",
            "; Generated by ENFIELD IR->KRL Translator (ISO 10218-1:2025)",
            f"; Operating mode: {_ascii(meta.get('operating_mode', 'fenced'))} | "
            f"Max TCP speed: {mm_s_to_m_s(self._speed_limit_mm_s(task)):.3f} m/s",
            f"; Robot: {self._robot} (Task IR written for {_ascii(source)})",
            f"; Cell data: {_ascii(self._cell.name)}" + ("" if self._cell.measured else " (TCP, load and signals NOT MEASURED)"),
            "; WARNING: Auto-generated for SIMULATION/REVIEW ONLY. Run on a robot only after the",
            "; checks in enfield_robots_kuka_kr3/COMMISSIONING.md, first in T1.",
        ]

    @staticmethod
    def _initialise() -> list[str]:
        return [
            f"GLOBAL INTERRUPT DECL {KRL_STOPM_PRIORITY} WHEN $STOPMESS==TRUE DO IR_STOPM()",
            f"INTERRUPT ON {KRL_STOPM_PRIORITY}",
            "BAS(#INITMOV, 0)",
        ]

    def _tool_load_base(self, task: dict[str, Any]) -> list[str]:
        tp_spec = task.get("safety_requirements", {}).get("tool_payload", {})
        work_object = task.get("work_object_specification", {})
        cog = Pose(self.resolve_cog_mm(tp_spec))
        inertia = ", ".join(f"{axis} {format_float(value)}" for axis, value in zip("XYZ", self._cell.load_inertia_kg_m2))
        lines = [
            "; ISO 10218-1:2025 Clause 5.1.14 - TCP setting",
            f"$TOOL = {frame_to_krl(tool_from_task(task))}",
            "; ISO 10218-1:2025 Clause 5.1.15 - Payload setting",
            f"$LOAD = {{M {format_float(self.resolve_payload_mass(task, tp_spec))}, "
            f"CM {frame_to_krl(cog)}, J {{{inertia}}}}}",
            "; ISO 10218-1:2025 Clause 5.7.4 - Base frame: robot base, all targets refer to it",
        ]
        if work_object:
            translation, quaternion = self.resolve_uframe(work_object)
            origin = Pose(tuple(float(v) for v in translation), tuple(float(v) for v in quaternion))  # type: ignore[arg-type]
            lines.append(f"; Work object {_ascii(work_object.get('wobj_name', ''))} at {frame_to_krl(origin)}")
        return [*lines, f"$BASE = {frame_to_krl(Pose((0.0, 0.0, 0.0)))}"]

    def _limits(self, task: dict[str, Any]) -> list[str]:
        lines = [
            "; ISO 10218-1:2025 Clause 5.5.3 - Speed and acceleration limits",
            f"$VEL.CP = {format_float(mm_s_to_m_s(self._speed_limit_mm_s(task)))}",
            f"$ACC.CP = {format_float(self._accel_limit_m_s2(task))}",
            f"$APO.CDIS = {KRL_APO_CDIS}",
        ]
        for axis in _AXES:
            lines += [f"$VEL_AXIS[{axis}] = {self._max_axis_percent(task)}", f"$ACC_AXIS[{axis}] = {KRL_ACC_AXIS_PCT}"]
        return lines

    @staticmethod
    def _max_axis_percent(task: dict[str, Any]) -> int:
        fenced = task.get("task", {}).get("operating_mode", "fenced") == "fenced"
        return KRL_VEL_AXIS_FENCED_PCT if fenced else KRL_VEL_AXIS_PCT

    def _input_state(self, value: bool) -> str:
        return f"$IN[{self._cell.stop_input}]=={'TRUE' if value else 'FALSE'}"

    def _stop_condition(self) -> str:
        return self._input_state(self._cell.stop_active)

    def _run_with_stop_input(self) -> list[str]:
        return [
            "; Process stop, in addition to the emergency stop of the safety controller (Clause 5.4.2)",
            f"INTERRUPT DECL {KRL_ESTOP_PRIORITY} WHEN {self._stop_condition()} DO estop_halt()",
            f"INTERRUPT ON {KRL_ESTOP_PRIORITY}",
            "run_task()",
            f"INTERRUPT OFF {KRL_ESTOP_PRIORITY}",
        ]

    def _pre_motion_check(self) -> list[str]:
        return [
            "; ISO 10218-1:2025 Clause 5.7.4 & SM-4 - Pre-motion state check",
            "IF ($POS_ACT.Z < 0.0) OR ($STOPMESS == TRUE) THEN",
            *self._stop("Pre-motion safety check failed"),
            "ENDIF",
            "; Automatic External has no BCO run, the first motion would start at full speed",
            "IF $MODE_OP == #EX THEN",
            *self._stop("Not allowed in Automatic External"),
            "ENDIF",
        ]

    def _stop(self, message: str) -> list[str]:
        """Stop without BRAKE, which is allowed in interrupt routines only. Start then ends the program."""
        return [f'{self._indent}MsgQuit("{message}")', f"{self._indent}HALT", f"{self._indent}RETURN"]

    def _refusal(self, plan: RetargetPlan) -> list[str]:
        if plan.feasible:
            return []
        lines = [f"; NOT EXECUTABLE ON {self._robot}:"]
        for problem in plan.problems():
            where = "" if problem["seq"] is None else f"[{problem['seq']}] {_ascii(problem['label'])}: "
            lines.append(f"; {where}{problem['reason']} - {_ascii(problem['detail'])}")
        return [*lines, 'MsgQuit("Task not executable on this robot")', "HALT", "RETURN"]

    # ---------------------------------------------------------------------#
    # Commands
    # ---------------------------------------------------------------------#

    def _translate_command(
        self, cmd: dict[str, Any], task: dict[str, Any], outcomes: Iterator[MotionOutcome], can_blend: bool
    ) -> list[str]:
        cmd_type = cmd.get("type", "")
        label = _ascii(cmd.get("label", ""))
        seq = cmd.get("seq", 0)
        lines = [f"; [{seq}] {label}"] if label else []
        handler = {
            "set_tool": self._cmd_set_tool,
            "set_digital_output": self._cmd_set_digital_output,
            "wait": self._cmd_wait,
            "estop_check": self._cmd_estop_check,
            "comment": self._cmd_comment,
        }.get(cmd_type)
        if cmd_type == JOINT_MOVE:
            lines += self._move_joint(cmd, task, next(outcomes))
        elif cmd_type in MOTION_TYPES:
            lines += self._move_cartesian(cmd, task, next(outcomes), can_blend)
        elif handler is None:
            lines.append(f"; WARNING: Unknown command type '{_ascii(cmd_type)}' (seq={seq})")
        else:
            lines += handler(cmd, task)
        return [*lines, ""]

    def _command_speed_mm_s(self, cmd: dict[str, Any], task: dict[str, Any]) -> float:
        limit = self._speed_limit_mm_s(task)
        return min(float(cmd.get("speed_mm_s") or limit), limit)

    def _move_joint(self, cmd: dict[str, Any], task: dict[str, Any], outcome: MotionOutcome) -> list[str]:
        lines = [f"; SUBSTITUTED by the ready pose - {_ascii(outcome.detail)}"] if outcome.substituted else []
        percent = KRL_VEL_AXIS_MIN_PCT
        if outcome.q_start is not None and outcome.q_end is not None:
            percent = ptp_velocity_percent(
                self._robot,
                outcome.q_start,
                outcome.q_end,
                self._command_speed_mm_s(cmd, task),
                self._max_axis_percent(task),
                tool_from_task(task),
            )
        lines += [f"$VEL_AXIS[{axis}] = {percent}" for axis in _AXES]
        # Without a solution the target is kept as the tool pose the task asks for.
        target = joints_to_krl(outcome.q_end) if outcome.q_end is not None else frame_to_krl(outcome.pose)
        return [*lines, f"PTP {target}"]

    def _move_cartesian(
        self, cmd: dict[str, Any], task: dict[str, Any], outcome: MotionOutcome, can_blend: bool
    ) -> list[str]:
        limit = self._accel_limit_m_s2(task)
        accel = min(mm_s2_to_m_s2(float(cmd["accel_mm_s2"])), limit) if cmd.get("accel_mm_s2") else limit
        lines = [
            f"$VEL.CP = {format_float(mm_s_to_m_s(self._command_speed_mm_s(cmd, task)))}",
            f"$ACC.CP = {format_float(accel)}",
        ]
        target = frame_to_krl(outcome.pose)
        if cmd["type"] == CIRCULAR_MOVE:
            return [*lines, f"CIRC {frame_to_krl(target_in_base(task, cmd, 'via_pose'))}, {target}"]
        blend = float(cmd.get("blend_radius_mm", 0.0))
        if blend > 0.0 and can_blend:
            return [*lines, f"$APO.CDIS = {format_float(blend, 2)}", f"LIN {target} C_DIS"]
        return [*lines, f"LIN {target}"]

    def _cmd_set_tool(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        params = cmd.get("tool_parameters", {})
        tool_type = task.get("tool", {}).get("type", "gripper")
        if tool_type == "gripper":
            active = float(params.get("state", params.get("grip_state", 0.0))) > 0.5
            comment = "Gripper CLOSE" if active else "Gripper OPEN"
        elif tool_type == "welder":
            active = float(params.get("arc_on", 0.0)) > 0.5
            comment = "Welding arc ON" if active else "Welding arc OFF"
            if active and task.get("task", {}).get("operating_mode", "fenced") == "collaborative":
                active = False
                comment = "DRY-RUN: welding arc inhibited in collaborative mode (ISO 10218-2:2025)"
        else:
            active = float(params.get("state", 1.0 if params else 0.0)) > 0.5
            comment = f"set_tool ({_ascii(tool_type)}): {_ascii(params)}"
        return [f"; {comment}", *self._set_output(cmd, active)]

    def _output(self, cmd: dict[str, Any]) -> int:
        """IR ports start at 0, KRL outputs at 1."""
        return max(1, int(cmd.get("io_signal", {}).get("port", 0)) + self._cell.output_offset)

    def _set_output(self, cmd: dict[str, Any], value: bool) -> list[str]:
        return [f"$OUT[{self._output(cmd)}] = {'TRUE' if value else 'FALSE'}"]

    def _cmd_set_digital_output(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        return self._set_output(cmd, bool(cmd.get("io_signal", {}).get("value", False)))

    def _cmd_wait(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        duration = float(cmd.get("duration_s", 1.0))
        return [f"WAIT SEC {format_float(duration)}"]

    def _cmd_estop_check(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        return self._stop_input_check()

    def _stop_input_check(self) -> list[str]:
        return [
            "; ISO 10218-1:2025 Clause 5.4.2 - Stop input check",
            f"IF {self._stop_condition()} THEN",
            *self._stop("Stop input active - program not started"),
            "ENDIF",
        ]

    def _cmd_comment(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        return [f"; {_ascii(cmd.get('comment_text', cmd.get('label', '')))}"]


def main() -> None:
    import argparse

    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    parser = argparse.ArgumentParser(description="Translate Task IR JSON files to KUKA KRL (.src).")
    parser.add_argument("--tasks-dir", type=str, default="ir/tasks")
    parser.add_argument("--output-dir", type=str, default="generated/krl")
    parser.add_argument("--pattern", type=str, default="T*.json")
    parser.add_argument(
        "--joint-waypoints",
        choices=(READY_POSE, STRICT),
        default=READY_POSE,
        help="joint waypoints out of reach: use the ready pose of the robot, or report them",
    )
    parser.add_argument("--cell", type=str, help="measured data of the real cell (default: enfield_core/config/krl_cell.json)")
    args = parser.parse_args()
    translator = IRToKRLTranslator(joint_waypoints=args.joint_waypoints, cell=load_cell(args.cell))
    manifest = translator.batch_translate(args.tasks_dir, args.output_dir, args.pattern)
    print(f"Done: {len(manifest)} KRL programs generated.")


if __name__ == "__main__":
    main()