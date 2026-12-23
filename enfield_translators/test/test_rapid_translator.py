# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""RAPID translator: every rule here comes from a fault seen on a RobotWare 7.12 controller."""

from __future__ import annotations

import copy
import json
import math
import re
from pathlib import Path

import pytest

from enfield_core.kinematics import Pose, fk, get_robot
from enfield_core.retarget import tool_from_task
from enfield_translators.rapid_confdata import confdata
from enfield_translators.rapid_translator import InfeasibleTaskError, IRToRAPIDTranslator

REPO = Path(__file__).resolve().parents[2]
TASK_FILES = sorted((REPO / "enfield_tasks" / "ir" / "tasks").glob("T[0-9][0-9][0-9]_*.json"))
GENERATED = REPO / "enfield_translators" / "generated" / "rapid"
IO_CONFIG = REPO / "enfield_robots_abb_gofa" / "config" / "fact_io_signals.cfg"
CONTROLLER = REPO / "enfield_core" / "test" / "fixtures" / "abb_gofa_controller_kinematics.json"
GOFA = "abb_gofa_crb15000_5_95"
NUMBERS = re.compile(r"-?\d+(?:\.\d+)?")


def _load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _task(prefix: str) -> dict:
    return _load(next(p for p in TASK_FILES if p.name.startswith(prefix)))


def _code_lines(code: str) -> list[str]:
    return [ln.strip() for ln in code.splitlines() if ln.strip() and not ln.strip().startswith("!")]


@pytest.fixture(params=TASK_FILES, ids=lambda p: p.stem[:4])
def task(request) -> dict:
    return _load(request.param)


@pytest.fixture
def code(task) -> str:
    return IRToRAPIDTranslator().translate(task)


def test_all_tasks_are_covered():
    assert len(TASK_FILES) == 15


def test_module_and_routine_names_differ(code):
    module = re.search(r"^MODULE (\w+)", code, re.M).group(1)
    routines = re.findall(r"^PROC (\w+)", code, re.M)
    assert module.lower() not in [r.lower() for r in routines]


def test_errwrite_has_no_error_switch(code):
    assert "ErrWrite" in code
    assert "ErrWrite \\Error" not in code


def test_joint_targets_are_inside_the_gofa_limits(code):
    robot = get_robot(GOFA)
    moves = re.findall(r"MoveAbsJ \[\[([^\]]+)\]", code)
    assert moves
    for values in moves:
        assert not robot.limit_violations([math.radians(float(v)) for v in values.split(",")])


def test_joint_moves_keep_the_tcp_pose_of_the_source_robot(task, code):
    tool = tool_from_task(task)
    joint_cmds = [c for c in task["motion_sequence"] if c["type"] == "move_joint"]
    moves = re.findall(r"MoveAbsJ \[\[([^\]]+)\]", code)
    assert len(moves) == len(joint_cmds)
    for cmd, values in zip(joint_cmds, moves):
        want = fk("ur5e", cmd["target_joints"]["values"], tool)
        got = fk(GOFA, [math.radians(float(v)) for v in values.split(",")], tool)
        assert math.dist(want.xyz_mm, got.xyz_mm) < 0.01


def test_the_same_joint_waypoint_keeps_the_same_posture(task, code):
    joint_cmds = [tuple(c["target_joints"]["values"]) for c in task["motion_sequence"] if c["type"] == "move_joint"]
    postures: dict[tuple, str] = {}
    for source, values in zip(joint_cmds, re.findall(r"MoveAbsJ \[\[([^\]]+)\]", code)):
        assert postures.setdefault(source, values) == values


def test_linear_targets_are_not_offset_by_the_work_object(task, code):
    wobj_text = re.search(r'wActive := \[FALSE, TRUE, "", \[\[([^\]]+)\],\[([^\]]+)\]', code)
    wobj = Pose(*(tuple(float(v) for v in g.split(",")) for g in wobj_text.groups()))
    cmds = [c for c in task["motion_sequence"] if c["type"] == "move_linear"]
    moves = re.findall(r"MoveL \[\[([^\]]+)\],\[([^\]]+)\]", code)
    assert len(moves) == len(cmds)
    for cmd, groups in zip(cmds, moves):
        local = Pose(*(tuple(float(v) for v in g.split(",")) for g in groups))
        position = cmd["target_pose"]["position"]
        assert wobj.compose(local).xyz_mm == pytest.approx([position[k] for k in "xyz"], abs=1e-3)


def test_motion_before_an_output_or_wait_stops_at_the_point(code):
    lines = _code_lines(code)
    for current, following in zip(lines, lines[1:]):
        if current.startswith("Move") and not following.startswith("Move"):
            assert ", fine, " in current


def test_height_check_is_made_in_the_robot_base_frame(code):
    assert "r_cur := CRobT(\\Tool:=tActive \\WObj:=wobj0);" in code


def test_signals_are_defined_in_the_controller_configuration(code):
    defined = set(re.findall(r'-Name "(\w+)"', IO_CONFIG.read_text(encoding="ascii")))
    used = set(re.findall(r"\b(?:di|do)_\w+", "\n".join(_code_lines(code))))
    assert used and used <= defined


@pytest.mark.parametrize("prefix, on, off", [
    ("T006", "Suction ON", "Suction OFF"),
    ("T010", "Screwdriver ON", "Screwdriver OFF"),
    ("T013", "Suction ON", "Suction OFF"),
])
def test_switching_a_tool_off_resets_its_output(prefix, on, off):
    text = IRToRAPIDTranslator().translate(_task(prefix))
    assert "SetDO do_0, 1;" in text.split(on, 1)[1].split("! [", 1)[0]
    assert "Reset do_0;" in text.split(off, 1)[1].split("! [", 1)[0]


def test_payload_above_the_robot_limit_is_an_error_not_a_smaller_mass():
    heavy = copy.deepcopy(_task("T008"))
    heavy["robot"]["payload_kg"] = 8.0
    with pytest.raises(InfeasibleTaskError, match="payload"):
        IRToRAPIDTranslator().translate(heavy)


def test_unreachable_target_is_an_error():
    far = copy.deepcopy(_task("T001"))
    move = next(c for c in far["motion_sequence"] if c["type"] == "move_linear")
    move["target_pose"]["position"]["x"] = 1500.0
    with pytest.raises(InfeasibleTaskError, match="T001"):
        IRToRAPIDTranslator().translate(far)


def test_generated_files_are_up_to_date(tmp_path):
    IRToRAPIDTranslator().batch_translate(TASK_FILES[0].parent, tmp_path)
    produced = sorted(p.name for p in tmp_path.iterdir())
    assert produced == sorted(p.name for p in GENERATED.iterdir())
    for name in produced:
        assert (tmp_path / name).read_text() == (GENERATED / name).read_text(), name


@pytest.mark.parametrize("case", _load(CONTROLLER)["cases"], ids=lambda c: str(c["q_deg"]))
def test_confdata_matches_the_controller(case):
    assert list(confdata(GOFA, [math.radians(v) for v in case["q_deg"]])) == case["confdata"]


@pytest.mark.parametrize("case", _load(CONTROLLER)["cases"], ids=lambda c: str(c["q_deg"]))
def test_gofa_kinematics_match_the_controller(case):
    pose = fk(GOFA, [math.radians(v) for v in case["q_deg"]])
    assert pose.xyz_mm == pytest.approx(case["xyz_mm"], abs=0.01)
    sign = math.copysign(1.0, sum(a * b for a, b in zip(pose.quat_wxyz, case["quat_wxyz"])))
    assert [sign * v for v in pose.quat_wxyz] == pytest.approx(case["quat_wxyz"], abs=1e-4)


def test_gofa_limits_match_the_controller():
    limits = [(math.degrees(j.min_rad), math.degrees(j.max_rad)) for j in get_robot(GOFA).joints]
    assert limits == [pytest.approx(pair) for pair in _load(CONTROLLER)["joint_limits_deg"]]
