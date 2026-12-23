# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""KRL translator: program structure, speed limits and retargeting to the KR 3 R540."""

from __future__ import annotations

import json
import math
import re
from dataclasses import replace
from pathlib import Path

import pytest

from enfield_core.kinematics import Pose, fk, get_robot, ik
from enfield_core.krl_cell import load_cell
from enfield_core.motion import ptp_profile
from enfield_core.retarget import STRICT
from enfield_translators.krl_translator import IRToKRLTranslator

KR3 = "kuka_kr3_r540"
TASKS_DIR = Path(__file__).resolve().parents[2] / "enfield_tasks" / "ir" / "tasks"
GENERATED_DIR = Path(__file__).resolve().parents[1] / "generated" / "krl"
KR3_TASK_FILES = sorted((TASKS_DIR.parent / "tasks_kr3").glob("T*.json"))
KR3_GENERATED_DIR = GENERATED_DIR.parent / "krl_kr3"
TASK_IDS = [f"T{i:03d}" for i in range(1, 16)]
DOWN = {"qx": 0.0, "qy": 1.0, "qz": 0.0, "qw": 0.0}
TOOL_MM = 120.0
TOOL = Pose((0.0, 0.0, TOOL_MM))
EM_DASH, DEGREE = chr(0x2014), chr(0xB0)
NUMBER = r"(-?\d+\.\d+)"
FRAME = re.compile(r"\{X " + NUMBER + ", Y " + NUMBER + ", Z " + NUMBER)


def _load(task_id):
    return json.loads(next(TASKS_DIR.glob(f"{task_id}_*.json")).read_text(encoding="utf-8"))


def _lin(x, y, z, **extra):
    pose = {"position": {"x": x, "y": y, "z": z}, "orientation": DOWN}
    return {"type": "move_linear", "target_pose": pose, "speed_mm_s": 100.0, "accel_mm_s2": 500.0, **extra}


def _ur_joints(x, y, z):
    """UR5e joint values that put the tool on a point both robots reach."""
    pose = Pose((x, y, z), (0.0, 0.0, 1.0, 0.0))
    return list(ik("ur5e", pose, get_robot("ur5e").ready_rad, TOOL).q_rad)


def _joint(values, speed=200.0):
    return {"type": "move_joint", "target_joints": {"values": values}, "speed_mm_s": speed}


def _task(*cmds, mode="collaborative", max_speed=250.0, tool="gripper", payload=0.5, name="demo"):
    return {
        "task": {"id": "T900", "name": name, "operating_mode": mode},
        "robot": {"model": "ur5e", "payload_kg": payload},
        "tool": {"type": tool, "tcp_offset": {"position": {"x": 0.0, "y": 0.0, "z": TOOL_MM}}},
        "safety_requirements": {"max_tcp_speed_mm_s": max_speed, "max_tcp_accel_mm_s2": 1000.0},
        "motion_sequence": [{"seq": i, "label": f"step {i}", **c} for i, c in enumerate(cmds, 1)],
    }


def _feasible_task(**options):
    return _task(_joint(_ur_joints(300.0, 0.0, 400.0)), _lin(300.0, 100.0, 400.0), _lin(300.0, 100.0, 300.0), **options)


def _translate(task, **options):
    return IRToKRLTranslator(**options).translate(task)


def _ptp_axes(code):
    return [
        [math.radians(float(v)) for v in re.findall(r"A[1-6] " + NUMBER, line)]
        for line in code.splitlines() if re.match(r"\s*PTP \{A1", line)
    ]


# ---------------------------------------------------------------------------
# Program structure
# ---------------------------------------------------------------------------

def test_nothing_but_header_lines_comes_before_def():
    lines = _translate(_feasible_task()).splitlines()
    first = next(i for i, line in enumerate(lines) if not line.startswith("&"))
    assert lines[first] == "DEF task_T900()"


def test_program_is_ascii():
    code = _translate(_feasible_task(name=f"Weld {EM_DASH} fenced, 90{DEGREE}"))
    assert code.isascii()
    assert "Weld - fenced" in code


def test_file_name_is_the_program_name_and_fits_24_characters(tmp_path):
    manifest = IRToKRLTranslator().batch_translate(TASKS_DIR, tmp_path, "T001*.json")
    path = tmp_path / manifest[0]["output"]
    assert re.search(r"^DEF (\w+)\(\)", path.read_text(encoding="utf-8"), re.M).group(1) == path.stem
    assert len(path.stem) <= 24


def test_brake_is_used_only_in_the_interrupt_routine():
    task = _feasible_task()
    task["motion_sequence"].insert(0, {"seq": 0, "type": "estop_check"})
    main = _translate(task).split("\nEND\n")[0]
    assert "HALT" in main
    assert "BRAKE" not in main


def _routine(code, name):
    return code.split(f"DEF {name}()\n")[1].split("\nEND\n")[0]


def test_every_halt_is_followed_by_an_exit():
    lines = [line.strip() for line in _translate(_feasible_task()).splitlines() if not line.strip().startswith(";")]
    after = {lines[i + 1] for i, line in enumerate(lines) if line == "HALT"}
    assert after == {"RETURN", "WAIT FOR $IN[1]==FALSE"}
    assert _routine("\n".join(lines), "estop_halt").endswith("WAIT FOR $IN[1]==FALSE\nRESUME\nEND")


def test_motions_are_in_a_subprogram_that_holds_the_advance_run():
    code = _translate(_feasible_task())
    assert not re.search(r"^\s*(PTP|LIN) ", code.split("\nEND\n")[0], re.M)
    assert _routine(code, "run_task").rstrip().endswith("WAIT SEC 0.0")


@pytest.mark.parametrize(("tool", "expected"), [("welder", ["1"]), ("laser", ["1"]), ("gripper", []), ("suction", [])])
def test_stop_switches_process_outputs_off_but_keeps_the_part(tool, expected):
    task = _feasible_task(tool=tool)
    task["motion_sequence"].append({"seq": 9, "type": "set_tool", "tool_parameters": {"state": 1.0}})
    assert re.findall(r"\$OUT\[(\d+)\] = FALSE", _routine(_translate(task), "estop_halt")) == expected


def test_blending_ends_where_the_advance_run_stops():
    moves = [_lin(300.0, y, 400.0, blend_radius_mm=10.0) for y in (50.0, 100.0)]
    task = _task(_joint(_ur_joints(300.0, 0.0, 400.0)), *moves, {"type": "wait", "duration_s": 0.5})
    lines = [line for line in _translate(task).splitlines() if line.strip().startswith("LIN")]
    assert [line.endswith("C_DIS") for line in lines] == [True, False]


def test_measured_cell_data_are_used():
    cell = replace(load_cell(), name="lab", measured=True, stop_input=7, stop_active=False, output_offset=17,
                   tcp_mm_deg=(0.0, 0.0, 140.0, 0.0, 0.0, 0.0), load_mass_kg=1.4, load_cog_mm=(0.0, 0.0, 45.0))
    task = _feasible_task(tool="welder")
    task["motion_sequence"].append({"seq": 9, "type": "set_tool", "tool_parameters": {"arc_on": 0.0}})
    code = _translate(task, cell=cell)
    assert "; Cell data: lab\n" in code
    assert "WHEN $IN[7]==FALSE DO" in code
    assert "$OUT[17] = FALSE" in code
    assert "Z 140.0000" in code
    assert "$LOAD = {M 1.4000, CM {X 0.0000, Y 0.0000, Z 45.0000" in code


# ---------------------------------------------------------------------------
# Frames, speeds, outputs
# ---------------------------------------------------------------------------

def test_base_link_targets_are_not_shifted_by_the_work_object():
    task = _feasible_task()
    task["work_object_specification"] = {"uframe_translation_mm": [500.0, 100.0, 0.0]}
    code = _translate(task)
    base = FRAME.search(next(line for line in code.splitlines() if line.strip().startswith("$BASE")))
    target = FRAME.search(next(line for line in code.splitlines() if line.strip().startswith("LIN")))
    assert [float(b) for b in base.groups()] == [0.0, 0.0, 0.0]  # $POS_ACT.Z is then the height above the robot base
    absolute = [float(b) + float(t) for b, t in zip(base.groups(), target.groups())]
    assert absolute == pytest.approx([300.0, 100.0, 400.0])


@pytest.mark.parametrize(("mode", "max_speed", "expected"), [
    ("collaborative", 1000.0, 0.25), ("hybrid", 1000.0, 0.3), ("fenced", 1000.0, 0.5), ("fenced", 200.0, 0.2),
])
def test_commanded_speed_is_limited_by_mode_and_task(mode, max_speed, expected):
    task = _task(_joint(_ur_joints(300.0, 0.0, 400.0)), _lin(300.0, 100.0, 400.0, speed_mm_s=900.0, accel_mm_s2=9000.0),
                 mode=mode, max_speed=max_speed)
    code = _translate(task)
    speeds = [float(v) for v in re.findall(r"\$VEL\.CP = " + NUMBER, code)]
    assert max(speeds) == pytest.approx(expected)
    assert max(float(v) for v in re.findall(r"\$ACC\.CP = " + NUMBER, code)) <= 1.0


def test_joint_moves_respect_the_tcp_speed_limit():
    task = _task(_joint(_ur_joints(300.0, 0.0, 400.0)), _joint(_ur_joints(0.0, 300.0, 400.0)))
    code = _translate(task)
    start, end = _ptp_axes(code)
    percent = int(re.findall(r"\$VEL_AXIS\[1\] = (\d+)", code)[-1])
    assert ptp_profile(KR3, start, end, [percent] * 6, TOOL).peak_tcp_speed_mm_s <= 200.0


@pytest.mark.parametrize(("tool", "params"), [
    ("suction", {"vacuum_kpa": 0.0, "state": 0.0}), ("screwdriver", {"rpm": 0.0, "state": 0.0}),
])
def test_switching_a_tool_off_clears_the_output(tool, params):
    task = _feasible_task(tool=tool)
    task["motion_sequence"].append({"seq": 9, "type": "set_tool", "tool_parameters": params})
    assert re.findall(r"\$OUT\[1\] = (\w+)", _routine(_translate(task), "run_task")) == ["FALSE"]


# ---------------------------------------------------------------------------
# Retargeting and infeasible tasks
# ---------------------------------------------------------------------------

def test_joint_move_reaches_the_pose_of_the_ur5e():
    q_ur = _ur_joints(300.0, 0.0, 400.0)
    axes = _ptp_axes(_translate(_task(_joint(q_ur))))[0]
    assert fk(KR3, axes, TOOL).xyz_mm == pytest.approx(fk("ur5e", q_ur, TOOL).xyz_mm, abs=0.01)


def test_feasible_task_has_no_refusal():
    code = _translate(_feasible_task())
    assert "NOT EXECUTABLE" not in code


def test_unreachable_waypoint_is_named_kept_and_blocks_the_program():
    code = _translate(_task(_joint(_ur_joints(300.0, 0.0, 400.0)), _lin(900.0, 0.0, 400.0)))
    assert "; NOT EXECUTABLE ON kuka_kr3_r540" in code
    assert re.search(r"; \[2\] step 2: unreachable", code)
    assert "LIN {X 900.0000, Y 0.0000, Z 400.0000" in code
    lines = [line.strip() for line in code.splitlines()]
    assert lines.index("HALT") < lines.index("RETURN") < next(i for i, t in enumerate(lines) if t.startswith("PTP"))


def test_payload_above_the_robot_maximum_blocks_the_program():
    code = _translate(_feasible_task(payload=3.5))
    assert "payload 3.5 kg exceeds the 3 kg maximum" in code
    assert "$LOAD = {M 3.5000" in code


def test_manifest_lists_the_substituted_waypoints(tmp_path):
    entry = IRToKRLTranslator().batch_translate(TASKS_DIR, tmp_path, "T001*.json")[0]
    assert entry["feasible"] is True
    assert entry["problems"] == []
    assert [s["seq"] for s in entry["substituted"]] == [1, 2, 13]


def test_strict_reports_joint_waypoints_out_of_reach(tmp_path):
    entry = IRToKRLTranslator(joint_waypoints=STRICT).batch_translate(TASKS_DIR, tmp_path, "T001*.json")[0]
    assert entry["feasible"] is False
    assert [p["seq"] for p in entry["problems"]] == [1, 2, 13]
    assert entry["substituted"] == []


def test_ready_pose_is_the_default_and_is_marked():
    code = _translate(_load("T001"))
    assert "NOT EXECUTABLE" not in code
    assert code.count("; SUBSTITUTED") == 3
    assert "PTP {A1 0.0000, A2 -90.0000, A3 90.0000, A4 0.0000, A5 90.0000, A6 0.0000}" in code


@pytest.mark.parametrize("task_id", TASK_IDS)
def test_generated_files_are_up_to_date(task_id):
    path = GENERATED_DIR / f"task_{task_id}.src"
    assert path.read_text(encoding="utf-8") == _translate(_load(task_id))


@pytest.mark.parametrize("path", KR3_TASK_FILES, ids=lambda p: p.stem)
def test_kr3_tasks_run_without_substitution_and_are_up_to_date(path):
    task = json.loads(path.read_text(encoding="utf-8"))
    code = _translate(task)
    assert "NOT EXECUTABLE" not in code
    assert "SUBSTITUTED" not in code
    generated = KR3_GENERATED_DIR / f"task_{task['task']['id']}.src"
    assert generated.read_text(encoding="utf-8") == code
