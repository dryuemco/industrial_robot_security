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
"""

from __future__ import annotations

import logging
import re
import unicodedata
from collections.abc import Iterator
from typing import Any

from enfield_core.kinematics import Pose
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
    KRL_ESTOP_INPUT,
    KRL_ESTOP_PRIORITY,
    KRL_INERTIA_KG_M2,
    KRL_NAME_MAX_LENGTH,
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

    def __init__(self, *, indent: int = 2, joint_waypoints: str = READY_POSE) -> None:
        super().__init__(indent=indent)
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
        plan = self.plan(task)
        lines = [f"DEF {self.program_name(task)}()"]
        for section in (
            self._header(task),
            ["BAS(#INITMOV, 0)"],
            self._tool_load_base(task),
            self._limits(task),
            self._estop_interrupt(),
            self._pre_motion_check(),
            self._refusal(plan),
        ):
            if section:
                lines += [f"{self._indent}{line}" for line in section] + [""]

        outcomes = iter(plan.motions)
        for cmd in task.get("motion_sequence", []):
            lines += [f"{self._indent}{line}" if line else "" for line in self._translate_command(cmd, task, outcomes)]
        lines += ["END", ""]

        lines += [
            "DEF estop_halt()",
            f"{self._indent}BRAKE",
            f'{self._indent}MsgQuit("E-Stop active - aborting program")',
            f"{self._indent}HALT",
            "END",
            "",
        ]
        return "\n".join(lines)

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
            "; WARNING: Auto-generated for SIMULATION/REVIEW ONLY.",
        ]

    def _tool_load_base(self, task: dict[str, Any]) -> list[str]:
        tp_spec = task.get("safety_requirements", {}).get("tool_payload", {})
        work_object = task.get("work_object_specification", {})
        cog = Pose(self.resolve_cog_mm(tp_spec))
        inertia = ", ".join(f"{axis} {format_float(KRL_INERTIA_KG_M2)}" for axis in "XYZ")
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

    @staticmethod
    def _estop_interrupt() -> list[str]:
        return [
            "; ISO 10218-1:2025 Clause 5.4.2 - E-Stop interrupt",
            f"INTERRUPT DECL {KRL_ESTOP_PRIORITY} WHEN $IN[{KRL_ESTOP_INPUT}]==TRUE DO estop_halt()",
            f"INTERRUPT ON {KRL_ESTOP_PRIORITY}",
        ]

    def _pre_motion_check(self) -> list[str]:
        return [
            "; ISO 10218-1:2025 Clause 5.7.4 & SM-4 - Pre-motion state check",
            "IF ($POS_ACT.Z < 0.0) OR ($STOPMESS == TRUE) THEN",
            *self._stop("Pre-motion safety check failed"),
            "ENDIF",
        ]

    def _stop(self, message: str) -> list[str]:
        """Stop in the main program. BRAKE is allowed in interrupt routines only."""
        return [f'{self._indent}MsgQuit("{message}")', f"{self._indent}HALT"]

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
        self, cmd: dict[str, Any], task: dict[str, Any], outcomes: Iterator[MotionOutcome]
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
            lines += self._move_cartesian(cmd, task, next(outcomes))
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

    def _move_cartesian(self, cmd: dict[str, Any], task: dict[str, Any], outcome: MotionOutcome) -> list[str]:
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
        if blend > 0.0:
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

    @staticmethod
    def _set_output(cmd: dict[str, Any], value: bool) -> list[str]:
        """IR ports start at 0, KRL outputs at 1."""
        port = max(1, int(cmd.get("io_signal", {}).get("port", 0)) + 1)
        return [f"$OUT[{port}] = {'TRUE' if value else 'FALSE'}"]

    def _cmd_set_digital_output(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        return self._set_output(cmd, bool(cmd.get("io_signal", {}).get("value", False)))

    def _cmd_wait(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        duration = float(cmd.get("duration_s", 1.0))
        return [f"WAIT SEC {format_float(duration)}"]

    def _cmd_estop_check(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        return [
            "; ISO 10218-1:2025 Clause 5.4.2 - E-Stop check",
            f"IF $IN[{KRL_ESTOP_INPUT}] == TRUE THEN",
            *self._stop("E-Stop active - aborting"),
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
    args = parser.parse_args()
    manifest = IRToKRLTranslator(joint_waypoints=args.joint_waypoints).batch_translate(args.tasks_dir, args.output_dir, args.pattern)
    print(f"Done: {len(manifest)} KRL programs generated.")


if __name__ == "__main__":
    main()