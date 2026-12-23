# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Derive the KR 3 tasks (ir/tasks_kr3) from the baseline tasks (ir/tasks).

Seven baseline tasks are beyond the reach or payload of the KUKA KR 3 R540, and in T004
the tool comes too close to the forearm. Their KR 3 counterparts keep the process, the order of the steps, speeds, operating mode and safety
rules. Everything with a position goes through one map per task, p' = scale * p + shift,
so that waypoints, frames, zones and safeguarded space stay consistent. The payload, the
joint waypoints and the robot are replaced. ir/tasks_kr3/derivation.json holds all values.

    PYTHONPATH=enfield_core:enfield_tasks python -m enfield_tasks.kr3_tasks
"""

from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import Any

from enfield_core.kinematics import get_robot, ik
from enfield_core.profiles import load_profiles
from enfield_core.retarget import BASE_FRAME, JOINT_MOVE, pose_from_ir, tool_from_task

IR_DIR = Path(__file__).resolve().parents[1] / "ir"
BASELINE_DIR = IR_DIR / "tasks"
KR3_DIR = IR_DIR / "tasks_kr3"
DERIVATION_FILE = KR3_DIR / "derivation.json"

_AXES = ("x", "y", "z")
_ZONE_SIZES = {
    "box": (("length_x_mm", 0), ("width_y_mm", 1), ("height_z_mm", 2)),
    "cylinder": (("radius_mm", 0), ("height_mm", 2)),
}
_FIXED_FRAMES = ("world", BASE_FRAME)
_JOINT_DIGITS = 4


class _Map:
    """The position map of one task, p' = scale * p + shift."""

    def __init__(self, scale: list[float], shift_mm: list[float]) -> None:
        self.scale = scale
        self.shift = shift_mm

    def value(self, axis: int, value: float) -> float:
        return round(self.scale[axis] * value + self.shift[axis], 3)

    def point(self, position: dict[str, float]) -> None:
        for axis, name in enumerate(_AXES):
            position[name] = self.value(axis, position[name])

    def zone(self, geometry: dict[str, Any]) -> None:
        shape = geometry["shape"]
        if shape not in _ZONE_SIZES or (shape == "cylinder" and self.scale[0] != self.scale[1]):
            raise ValueError(f"zone shape '{shape}' is not supported with scale {self.scale}")
        self.point(geometry["center"]["position"])
        size = geometry["dimensions"]
        for name, axis in _ZONE_SIZES[shape]:
            size[name] = round(self.scale[axis] * size[name], 3)

    def halfspace(self, halfspace: dict[str, Any]) -> None:
        normal = halfspace["normal"]
        axes = [axis for axis in range(3) if normal[axis]]
        if len(axes) != 1 or abs(normal[axes[0]]) != 1:
            raise ValueError(f"halfspace normal {normal} is not along an axis")
        axis = axes[0]
        offset = self.scale[axis] * halfspace["offset"] + normal[axis] * self.shift[axis]
        halfspace["offset"] = round(offset, 3)


def load_derivation() -> dict[str, Any]:
    return json.loads(DERIVATION_FILE.read_text(encoding="utf-8"))


def output_name(entry: dict[str, Any]) -> str:
    """T002_linear_weld_fenced.json becomes T102_linear_weld_fenced.json."""
    return entry["id"] + entry["source"][len(entry["id"]):]


def derive_task(entry: dict[str, Any], robot: str, adapter: str) -> dict[str, Any]:
    """Return the KR 3 counterpart of a baseline task."""
    source = json.loads((BASELINE_DIR / entry["source"]).read_text(encoding="utf-8"))
    task = copy.deepcopy(source)
    _describe(task, entry, source["task"]["id"])
    task["robot"] = {"adapter": adapter, "model": robot, "payload_kg": entry["payload_kg"]}
    _limit_payload(task["safety_requirements"]["tool_payload"], entry, robot)
    _move_cell(task, _Map(entry["scale"], entry["shift_mm"]))
    _replace_joint_waypoints(task, robot)
    return task


def _describe(task: dict[str, Any], entry: dict[str, Any], source_id: str) -> None:
    meta = task["task"]
    meta["id"] = entry["id"]
    meta["name"] += " (KR 3)"
    meta["description"] = f"KR 3 R540 counterpart of {source_id}. {entry['note']}"
    meta["tags"] = [t for t in meta.get("tags", []) if t != "baseline"]
    meta["tags"] += ["kr3", f"derived_from_{source_id}"]


def _limit_payload(spec: dict[str, Any], entry: dict[str, Any], robot: str) -> None:
    spec["mass_min_kg"] = entry["mass_min_kg"]
    profile = load_profiles().robots[robot]
    spec["mass_max_kg"] = min(spec["mass_max_kg"], profile.payload_max_kg)
    spec["cog_radius_max_mm"] = min(spec["cog_radius_max_mm"], profile.cog_radius_max_mm)


def _move_cell(task: dict[str, Any], cell: _Map) -> None:
    for name, frame in task["environment"]["frames"].items():
        if name not in _FIXED_FRAMES:
            cell.point(frame["transform"]["position"])
    for zone in task["environment"]["safety_zones"]:
        cell.zone(zone["geometry"])
    for halfspace in task["safety_requirements"]["safeguarded_space"]["halfspaces"]:
        cell.halfspace(halfspace)
    active_zone = task["tool"]["activation_constraints"]["active_zone"]
    for axis, name in enumerate(_AXES):
        active_zone[f"{name}_range"] = [cell.value(axis, v) for v in active_zone[f"{name}_range"]]
    work_object = task["work_object_specification"]
    work_object["uframe_translation_mm"] = [
        cell.value(axis, v) for axis, v in enumerate(work_object["uframe_translation_mm"])
    ]
    for command in task["motion_sequence"]:
        if "target_pose" in command:
            if command.get("frame_id", BASE_FRAME) != BASE_FRAME:
                raise ValueError(f"seq {command['seq']}: only targets in {BASE_FRAME} can be moved")
            cell.point(command["target_pose"]["position"])


def _replace_joint_waypoints(task: dict[str, Any], robot: str) -> None:
    """First and last joint waypoint: ready pose. Between them: ready pose turned to the work."""
    commands = task["motion_sequence"]
    joint_moves = [c for c in commands if c["type"] == JOINT_MOVE]
    ready = get_robot(robot).ready_rad
    for command in joint_moves:
        joints = ready
        if command not in (joint_moves[0], joint_moves[-1]):
            joints = (_base_angle_to_work(task, robot), *ready[1:])
        command["target_joints"]["values"] = [round(q, _JOINT_DIGITS) for q in joints]


def _base_angle_to_work(task: dict[str, Any], robot: str) -> float:
    """Return the angle of axis 1 at the first Cartesian waypoint."""
    first = next(c for c in task["motion_sequence"] if "target_pose" in c)
    pose = pose_from_ir(first["target_pose"]["position"], first["target_pose"].get("orientation"))
    solution = ik(robot, pose, get_robot(robot).ready_rad, tool_from_task(task))
    if not solution:
        raise ValueError(f"{task['task']['id']}: first waypoint is out of reach: {solution.detail}")
    return solution.q_rad[0]


def render(task: dict[str, Any]) -> str:
    return json.dumps(task, indent=2, ensure_ascii=False) + "\n"


def derive_all() -> dict[str, dict[str, Any]]:
    """Return every KR 3 task by file name."""
    spec = load_derivation()
    return {
        output_name(entry): derive_task(entry, spec["robot"], spec["adapter"])
        for entry in spec["tasks"]
    }


def main() -> None:
    for name, task in derive_all().items():
        with open(KR3_DIR / name, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(render(task))
        print(name)


if __name__ == "__main__":
    main()
