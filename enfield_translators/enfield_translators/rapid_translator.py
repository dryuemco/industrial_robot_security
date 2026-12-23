# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""IR -> RAPID translator: converts vendor-neutral Task IR to ABB RAPID (.mod) modules.

Aligned with BS EN ISO 10218-1:2025 (Clauses 5.1.14, 5.1.15, 5.1.16, 5.4, 5.4.2,
5.5.3, 5.7.4) and ISO 10218-2:2025 for ABB GoFa CRB 15000 and ABB IRB robots.
"""

from __future__ import annotations

import logging
import math
import re
from pathlib import Path
from typing import Any

from enfield_core.kinematics import Pose
from enfield_core.profiles import load_profiles, mode_speed_limit_mm_s
from enfield_core.retarget import MOTION_TYPES, MotionOutcome, retarget_task, target_in_base
from enfield_translators.base import VendorTranslatorBase
from enfield_translators.emit_defaults import (
    RAPID_ACC_SET_DEFAULT,
    RAPID_DO_PREFIX,
    RAPID_ESTOP_SIGNAL,
    RAPID_MODULE_PREFIX,
    RAPID_SPEEDDATA_TAIL,
    RAPID_VEL_SET_DEFAULT,
    RAPID_ZONE_FINE,
    RAPID_ZONE_MM,
)
from enfield_translators.rapid_confdata import confdata

logger = logging.getLogger(__name__)


def _ascii(text: Any) -> str:
    return str(text).encode("ascii", errors="ignore").decode("ascii")


def _sanitize_identifier(name: str) -> str:
    name = _ascii(name)
    name = re.sub(r"[^A-Za-z0-9_]", "_", name)
    if not name or not name[0].isalpha():
        name = "t_" + name
    return name


def _fmt(num: float) -> str:
    s = f"{float(num):.4f}"
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def _zone(blend_radius_mm: float) -> str:
    fitting = [r for r in RAPID_ZONE_MM if r <= blend_radius_mm]
    return f"z{max(fitting)}" if fitting else RAPID_ZONE_FINE


def _fmt_quat(num: float) -> str:
    """Seven decimals: RAPID rejects a quaternion whose norm is not close to one."""
    text = f"{num:.7f}".rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


class InfeasibleTaskError(ValueError):
    """The task cannot run on the target robot as written."""


class IRToRAPIDTranslator(VendorTranslatorBase):
    """Translate a FACT Task IR dict into an ISO 10218-1:2025 compliant ABB RAPID module.

    Motions are retargeted from the robot named in the task to the RAPID default
    robot. A task that robot cannot run raises InfeasibleTaskError.
    """

    COMMENT = "!"
    EXT = ".mod"
    MANIFEST_TASK_ID_STR = True

    def _write(self, path: str | Path, text: str) -> None:
        Path(path).write_bytes(text.encode("ascii", errors="ignore"))

    def translate(self, task: dict[str, Any]) -> str:
        meta = task.get("task", {})
        safety = task.get("safety_requirements", {})
        robot = task.get("robot", {})
        tool = task.get("tool", {})
        tp_spec = safety.get("tool_payload", {})
        wos = task.get("work_object_specification", {})

        task_id = _ascii(meta.get("id", "T000"))
        task_name = _ascii(meta.get("name", "unnamed"))
        mode = _ascii(meta.get("operating_mode", "collaborative"))
        target = load_profiles().dialect_default_robot["rapid"]
        source_model = _ascii(robot.get("model", target))
        max_speed = float(safety.get("max_tcp_speed_mm_s", mode_speed_limit_mm_s("collaborative")))

        proc_name = _sanitize_identifier(f"task_{task_id}")
        mod_name = _sanitize_identifier(f"{RAPID_MODULE_PREFIX}{task_id}")

        mode_lower = mode.lower()
        if "collab" in mode_lower:
            cap = mode_speed_limit_mm_s("collaborative")
        elif "fenced" in mode_lower:
            cap = mode_speed_limit_mm_s("fenced")
        elif "hybrid" in mode_lower:
            cap = mode_speed_limit_mm_s("hybrid")
        else:
            cap = mode_speed_limit_mm_s("collaborative")
        declared_speed = min(max_speed, cap)

        # ISO 10218-1:2025 Clause 5.1.15 - Payload mass & CoG
        mass = float(
            robot.get("payload_kg")
            or tp_spec.get("mass_true_kg")
            or task.get("payload", {}).get("mass_kg", 0.5)
        )
        if mass <= 0.0:
            mass = 0.1
        plan = retarget_task(task, target, payload_kg=mass)
        if not plan.feasible:
            details = "; ".join(f"[{p['seq']}] {p['label']}: {p['detail']}" for p in plan.problems())
            raise InfeasibleTaskError(f"{task_id} cannot run on {target}: {details}")
        outcomes = iter(plan.motions)
        cog_raw = tp_spec.get("cog_true_mm", [0.0, 0.0, 50.0])
        if isinstance(cog_raw, dict):
            cog_x, cog_y, cog_z = float(cog_raw.get("x", 0.0)), float(cog_raw.get("y", 0.0)), float(cog_raw.get("z", 0.0))
        else:
            cog_x, cog_y, cog_z = float(cog_raw[0]), float(cog_raw[1]), float(cog_raw[2])

        # ISO 10218-1:2025 Clause 5.1.14 - TCP offset
        tcp_raw = tool.get("tcp_offset", {})
        if isinstance(tcp_raw, dict):
            tpos = tcp_raw.get("position", {"x": 0.0, "y": 0.0, "z": 0.0})
            tori = tcp_raw.get("orientation") or {}
            tcp_x, tcp_y, tcp_z = float(tpos.get("x", 0.0)), float(tpos.get("y", 0.0)), float(tpos.get("z", 0.0))
            tqw = float(tori.get("qw", 1.0))
            tqx = float(tori.get("qx", 0.0))
            tqy = float(tori.get("qy", 0.0))
            tqz = float(tori.get("qz", 0.0))
        elif isinstance(tcp_raw, (list, tuple)) and len(tcp_raw) >= 3:
            tcp_x, tcp_y, tcp_z = float(tcp_raw[0]), float(tcp_raw[1]), float(tcp_raw[2])
            tqw, tqx, tqy, tqz = 1.0, 0.0, 0.0, 0.0
        else:
            tcp_x = tcp_y = tcp_z = 0.0
            tqw, tqx, tqy, tqz = 1.0, 0.0, 0.0, 0.0

        # ISO 10218-1:2025 Clause 5.7.4 - Work object frame
        u_trans = wos.get("uframe_translation_mm", [0.0, 0.0, 0.0])
        u_quat = wos.get("uframe_quaternion", [1.0, 0.0, 0.0, 0.0])
        wobj = Pose(tuple(float(v) for v in u_trans), tuple(float(v) for v in u_quat))

        lines: list[str] = [
            f"MODULE {mod_name}",
            "",
            f"! Task: {task_id} - {task_name}",
            "! Generated by ENFIELD IR->RAPID Translator (ISO 10218-1:2025)",
            f"! Operating mode: {mode} | Max TCP speed: {declared_speed:.1f} mm/s",
            f"! Robot: {target} (Task IR written for {source_model})",
            "! WARNING: Auto-generated for SIMULATION/REVIEW ONLY.",
            "",
            "! ISO 10218-1:2025 Clauses 5.1.14 (TCP) & 5.1.15 (Payload)",
            (
                f"PERS tooldata tActive := [TRUE, [[{_fmt(tcp_x)},{_fmt(tcp_y)},{_fmt(tcp_z)}],"
                f"[{_fmt(tqw)},{_fmt(tqx)},{_fmt(tqy)},{_fmt(tqz)}]],"
                f"[{_fmt(mass)},[{_fmt(cog_x)},{_fmt(cog_y)},{_fmt(cog_z)}],[1,0,0,0],0.01,0.01,0.01]];"
            ),
            "! ISO 10218-1:2025 Clause 5.7.4 (Work object frame)",
            (
                f'PERS wobjdata wActive := [FALSE, TRUE, "", '
                f"[[{_fmt(u_trans[0])},{_fmt(u_trans[1])},{_fmt(u_trans[2])}],"
                f"[{_fmt(u_quat[0])},{_fmt(u_quat[1])},{_fmt(u_quat[2])},{_fmt(u_quat[3])}]],"
                "[[0,0,0],[1,0,0,0]]];"
            ),
            "",
        ]

        # Pre-declare explicit speeddata constants (ISO 10218-1:2025 Clause 5.5.3)
        vnames: dict[int, str] = {}
        speed_decls: list[str] = []
        for idx, cmd in enumerate(task.get("motion_sequence", [])):
            if cmd.get("type") in ("move_linear", "move_joint", "move_circular"):
                seq = cmd.get("seq", idx)
                speed = min(float(cmd.get("speed_mm_s", declared_speed)), declared_speed)
                vname = f"v_cmd_{_sanitize_identifier(str(seq))}"
                vnames[idx] = vname
                speed_decls.append(
                    f"CONST speeddata {vname} := [{_fmt(speed)}, 100, 1000, {RAPID_SPEEDDATA_TAIL}];"
                )
        if speed_decls:
            lines.extend(speed_decls)
            lines.append("")

        ind = self._indent
        lines.append(f"PROC {proc_name}()")
        lines.append(f"{ind}VAR robtarget r_cur;")
        lines.append(f"{ind}VAR jointtarget j_cur;")
        lines.append("")
        lines.append(f"{ind}! ISO 10218-1:2025 Clause 5.5.3 - Acceleration & velocity bounds")
        lines.append(f"{ind}AccSet {RAPID_ACC_SET_DEFAULT}, {RAPID_ACC_SET_DEFAULT};")
        lines.append(f"{ind}VelSet {RAPID_VEL_SET_DEFAULT}, {_fmt(declared_speed)};")
        lines.append("")
        lines.append(f"{ind}! ISO 10218-1:2025 Clause 5.7.4 & SM-4 - Pre-motion state check")
        lines.append(f"{ind}r_cur := CRobT(\\Tool:=tActive \\WObj:=wobj0);")
        lines.append(f"{ind}j_cur := CJointT();")
        lines.append(f"{ind}IF r_cur.trans.z < 0 THEN")
        lines.append(f"{ind}{ind}StopMove;")
        lines.append(f'{ind}{ind}TPWrite "Pre-motion Z boundary check failed";')
        lines.append(f"{ind}{ind}Stop;")
        lines.append(f"{ind}ENDIF")
        lines.append("")

        commands = task.get("motion_sequence", [])
        for idx, cmd in enumerate(commands):
            if cmd.get("type") in MOTION_TYPES:
                body = self._motion(cmd, task, next(outcomes), vnames[idx], wobj, self._zone_for(commands, idx))
            else:
                body = self._translate_command(cmd, task)
            label = cmd.get("label", "")
            if label:
                lines.append(f"{ind}! [{cmd.get('seq', 0)}] {_ascii(label)}")
            lines.extend(f"{ind}{cl}" for cl in body)
            lines.append("")

        lines.append("ERROR")
        lines.append(f"{ind}StopMove;")
        lines.append(f'{ind}ErrWrite "Runtime error in {proc_name}", "Stopping motion safely";')
        lines.append(f"{ind}Stop;")
        lines.append("ENDPROC")
        lines.append("")
        lines.append("ENDMODULE")
        lines.append("")

        return "\r\n".join(lines)

    def _translate_command(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        cmd_type = cmd.get("type", "")
        handler = {
            "set_tool": self._cmd_set_tool,
            "set_digital_output": self._cmd_set_digital_output,
            "wait": self._cmd_wait,
            "estop_check": self._cmd_estop_check,
            "comment": self._cmd_comment,
        }.get(cmd_type)
        if handler is None:
            return [f"! WARNING: Unknown command type '{cmd_type}' (seq={cmd.get('seq', 0)})"]
        return handler(cmd, task)

    @staticmethod
    def _zone_for(commands: list[dict[str, Any]], idx: int) -> str:
        """Corner zone of a motion; fine when anything but a motion follows.

        RAPID runs ahead of the robot, so an output set after a fly-by point
        would switch before the TCP gets there.
        """
        following = next((c for c in commands[idx + 1:] if c.get("type") != "comment"), None)
        if following is None or following.get("type") not in MOTION_TYPES:
            return RAPID_ZONE_FINE
        return _zone(float(commands[idx].get("blend_radius_mm", 0.0)))

    @staticmethod
    def _robtarget(pose: Pose, wobj: Pose, conf: tuple[int, int, int, int]) -> str:
        local = wobj.inverse().compose(pose)
        return (
            f"[[{','.join(_fmt(v) for v in local.xyz_mm)}],"
            f"[{','.join(_fmt_quat(v) for v in local.quat_wxyz)}],"
            f"[{','.join(str(c) for c in conf)}],[9E9,9E9,9E9,9E9,9E9,9E9]]"
        )

    def _motion(
        self,
        cmd: dict[str, Any],
        task: dict[str, Any],
        outcome: MotionOutcome,
        speed: str,
        wobj: Pose,
        zone: str,
    ) -> list[str]:
        if cmd["type"] == "move_joint":
            joints = ",".join(_fmt(math.degrees(q)) for q in outcome.q_end)
            return [f"MoveAbsJ [[{joints}],[9E9,9E9,9E9,9E9,9E9,9E9]], {speed}, {zone}, tActive;"]
        conf = confdata(load_profiles().dialect_default_robot["rapid"], outcome.q_end)
        target = self._robtarget(outcome.pose, wobj, conf)
        if cmd["type"] == "move_circular":
            via = self._robtarget(target_in_base(task, cmd, "via_pose"), wobj, conf)
            return [f"MoveC {via}, {target}, {speed}, {zone}, tActive \\WObj:=wActive;"]
        return [f"MoveL {target}, {speed}, {zone}, tActive \\WObj:=wActive;"]

    def _cmd_set_tool(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        params = cmd.get("tool_parameters", {})
        tool_type = _ascii(task.get("tool", {}).get("type", "gripper"))
        port = int(cmd.get("io_signal", {}).get("port", 0))
        lines: list[str] = []
        if tool_type == "gripper":
            state = float(params.get("state", params.get("grip_state", 0.0)))
            force = float(params.get("grip_force_n", params.get("grip_force_N", 0.0)))
            if state > 0.5:
                lines.append(f"! Gripper CLOSE (force={_fmt(force)} N)")
                lines.append(f"SetDO {RAPID_DO_PREFIX}{port}, 1;")
            else:
                lines.append("! Gripper OPEN")
                lines.append(f"Reset {RAPID_DO_PREFIX}{port};")
        elif tool_type == "welder":
            mode = _ascii(task.get("task", {}).get("operating_mode", "collaborative"))
            arc_on = float(params.get("arc_on", 0.0))
            if "collab" in mode.lower():
                lines.append("! DRY-RUN: welding arc inhibited in collaborative mode (ISO 10218-2:2025)")
                lines.append(f"Reset {RAPID_DO_PREFIX}{port};")
            elif arc_on > 0.5:
                lines.append("! Welding arc ON (fenced cell)")
                lines.append(f"SetDO {RAPID_DO_PREFIX}{port}, 1;")
            else:
                lines.append("! Welding arc OFF")
                lines.append(f"Reset {RAPID_DO_PREFIX}{port};")
        else:
            lines.append(f"! set_tool ({tool_type}): {_ascii(params)}")
            if float(params.get("state", 1.0 if params else 0.0)) > 0.5:
                lines.append(f"SetDO {RAPID_DO_PREFIX}{port}, 1;")
            else:
                lines.append(f"Reset {RAPID_DO_PREFIX}{port};")
        return lines

    def _cmd_set_digital_output(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        io = cmd.get("io_signal", {})
        port = int(io.get("port", 0))
        return [f"SetDO {RAPID_DO_PREFIX}{port}, 1;" if io.get("value", False) else f"Reset {RAPID_DO_PREFIX}{port};"]

    def _cmd_wait(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        duration = float(cmd.get("duration_s", 1.0))
        return [f"WaitTime \\InPos, {_fmt(duration)};"]

    def _cmd_estop_check(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        ind = self._indent
        return [
            "! ISO 10218-1:2025 Clause 5.4.2 - E-Stop check",
            f"IF DInput({RAPID_ESTOP_SIGNAL}) = 1 THEN",
            f"{ind}StopMove;",
            f'{ind}TPWrite "E-Stop active - aborting program.";',
            f"{ind}Stop;",
            "ENDIF",
        ]

    def _cmd_comment(self, cmd: dict[str, Any], task: dict[str, Any]) -> list[str]:
        text = _ascii(cmd.get("comment_text", cmd.get("label", "")))
        return [f"! {text}"]


def main() -> None:
    import argparse

    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    parser = argparse.ArgumentParser(description="Translate Task IR JSON files to ABB RAPID (.mod).")
    parser.add_argument("--tasks-dir", type=str, default="ir/tasks")
    parser.add_argument("--output-dir", type=str, default="generated/rapid")
    parser.add_argument("--pattern", type=str, default="T*.json")
    args = parser.parse_args()
    manifest = IRToRAPIDTranslator().batch_translate(args.tasks_dir, args.output_dir, args.pattern)
    print(f"Done: {len(manifest)} RAPID modules generated.")


if __name__ == "__main__":
    main()