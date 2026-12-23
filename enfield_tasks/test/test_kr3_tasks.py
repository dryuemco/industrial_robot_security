# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""KR 3 tasks (ir/tasks_kr3): valid, within the robot, and derived from the baselines."""

from __future__ import annotations

import json
import math

import pytest

from enfield_core.kinematics import fk, get_robot
from enfield_core.profiles import load_profiles
from enfield_core.retarget import retarget_task, tool_from_task
from enfield_tasks.kr3_tasks import (
    BASELINE_DIR,
    KR3_DIR,
    derive_all,
    load_derivation,
    output_name,
    render,
)
from enfield_tasks.validators import validate_task_ir

SPEC = load_derivation()
ENTRIES = {entry["id"]: entry for entry in SPEC["tasks"]}
KEPT_COMMAND_FIELDS = (
    "seq", "type", "label", "speed_mm_s", "accel_mm_s2", "blend_radius_mm", "frame_id",
    "duration_s", "tool_parameters", "io_signal",
)
WELDS_AND_SCANS = ("T102", "T107", "T109")


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.fixture(params=sorted(ENTRIES))
def pair(request):
    """Return the KR 3 task and the baseline it comes from."""
    entry = ENTRIES[request.param]
    return _read(KR3_DIR / output_name(entry)), _read(BASELINE_DIR / entry["source"])


def _targets(task):
    commands = [c for c in task["motion_sequence"] if "target_pose" in c]
    return [tuple(c["target_pose"]["position"][k] for k in "xyz") for c in commands]


def test_files_are_up_to_date():
    derived = derive_all()
    assert sorted(derived) == sorted(p.name for p in KR3_DIR.glob("T*.json"))
    for name, task in derived.items():
        assert (KR3_DIR / name).read_text(encoding="utf-8") == render(task), name


def test_ids_do_not_collide_with_the_baselines():
    baseline_ids = {_read(p)["task"]["id"] for p in BASELINE_DIR.glob("T*.json")}
    assert not baseline_ids & set(ENTRIES)


def test_schema_and_semantics_are_clean(pair):
    result = validate_task_ir(pair[0])
    assert result.valid, result.summary()
    assert result.semantic_warnings == []


def test_process_and_safety_rules_are_those_of_the_baseline(pair):
    task, source = pair
    for key in ("category", "operating_mode"):
        assert task["task"][key] == source["task"][key]
    for key in ("safety_logic_requirements", "prompt_security"):
        assert task[key] == source[key]
    for key in ("max_tcp_speed_mm_s", "max_tcp_accel_mm_s2", "forbidden_orientation_cones"):
        assert task["safety_requirements"].get(key) == source["safety_requirements"].get(key)
    assert len(task["motion_sequence"]) == len(source["motion_sequence"])
    for command, original in zip(task["motion_sequence"], source["motion_sequence"]):
        for key in KEPT_COMMAND_FIELDS:
            assert command.get(key) == original.get(key)
        orientation = original.get("target_pose", {}).get("orientation")
        assert command.get("target_pose", {}).get("orientation") == orientation


def test_payload_is_within_the_robot(pair):
    task, _ = pair
    profile = load_profiles().robots[SPEC["robot"]]
    limits = task["safety_requirements"]["tool_payload"]
    assert task["robot"]["payload_kg"] <= limits["mass_max_kg"] <= profile.payload_max_kg
    assert limits["cog_radius_max_mm"] <= profile.cog_radius_max_mm


def test_robot_reaches_every_waypoint_and_path(pair):
    plan = retarget_task(pair[0], SPEC["robot"], payload_kg=pair[0]["robot"]["payload_kg"])
    assert plan.feasible, plan.problems()
    assert not plan.substituted


def test_joint_waypoints_are_inside_the_safeguarded_space(pair):
    task, _ = pair
    robot = get_robot(SPEC["robot"])
    for command in task["motion_sequence"]:
        if "target_joints" not in command:
            continue
        tcp = fk(robot, command["target_joints"]["values"], tool_from_task(task)).xyz_mm
        for halfspace in task["safety_requirements"]["safeguarded_space"]["halfspaces"]:
            distance = sum(n * p for n, p in zip(halfspace["normal"], tcp))
            assert distance <= halfspace["offset"], (command["seq"], halfspace)


@pytest.mark.parametrize("task_id", WELDS_AND_SCANS)
def test_seams_and_scan_lines_keep_their_length(task_id):
    entry = ENTRIES[task_id]
    new = _targets(_read(KR3_DIR / output_name(entry)))
    old = _targets(_read(BASELINE_DIR / entry["source"]))
    lengths = [[math.dist(a, b) for a, b in zip(p, p[1:])] for p in (new, old)]
    assert lengths[0] == pytest.approx(lengths[1])
