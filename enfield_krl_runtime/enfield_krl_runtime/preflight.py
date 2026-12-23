# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Checks before a program goes to a real KR 3, on the generated KRL itself.

    python -m enfield_krl_runtime.preflight FOLDER --tasks-dir DIR [--cell my_cell.json]

In addition to the run of cli.py:

- stop input at many times of the run, also before the start: the program stops, the
  robot does not move when the input is released and Start is pressed, process outputs are off
- every simulated position: links, tool and floor, TCP inside the safeguarded space
  and outside the exclusion zones, on joint moves too
- load in the payload diagram
- estimate of the travel after a STOP 1, for the distance to fences and people

A passed check does not release a program for operation. See
enfield_robots_kuka_kr3/COMMISSIONING.md.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from enfield_core.envelope import (
    collisions,
    load_problems,
    max_cog_distance_mm,
    stopping_distance_mm,
)
from enfield_core.kinematics import Pose, fk
from enfield_core.krl_cell import KrlCell, load_cell
from enfield_core.retarget import BASE_FRAME, pose_from_ir
from enfield_krl_runtime.nodes import Assign, Struct, Unary, walk
from enfield_krl_runtime.parser import parse
from enfield_krl_runtime.runner import DISCLAIMER, HALT, PASS, run_source
from enfield_krl_runtime.simulator import InputEvent
from enfield_krl_runtime.system import load_system

DEFAULT_STOP_TESTS = 40
_RELEASE_AFTER_S = 60.0
HOLDING_TOOLS = ("gripper", "suction")
_BOX_SIDES = (("length_x_mm", "length"), ("width_y_mm", "width"), ("height_z_mm", "height"))
_WORLD_FRAMES = ("world", BASE_FRAME)


@dataclass
class PreflightReport:
    name: str
    problems: list[str] = field(default_factory=list)
    stop_tests: int = 0
    max_stopping_distance_mm: float = 0.0
    load_mass_kg: float = 0.0
    load_cog_mm: tuple[float, ...] = ()
    load_cog_limit_mm: float = 0.0
    cell_measured: bool = False

    @property
    def passed(self) -> bool:
        return not self.problems

    def as_dict(self) -> dict[str, Any]:
        return {**asdict(self), "passed": self.passed}


@dataclass
class _Sample:
    line: int
    time_s: float
    q: tuple[float, ...]
    tool: Pose


def _in_zone(geometry: dict[str, Any], xyz: tuple[float, ...]) -> bool:
    centre = pose_from_ir(geometry["center"]["position"], geometry["center"].get("orientation"))
    x, y, z = centre.inverse().compose(Pose(xyz)).xyz_mm  # type: ignore[arg-type]
    size = geometry["dimensions"]
    if geometry["shape"] == "box":
        # The baseline tasks use two spellings of the side lengths.
        sides = [size[a] if a in size else size[b] for a, b in _BOX_SIDES]
        return all(abs(v) <= side / 2 for v, side in zip((x, y, z), sides))
    if geometry["shape"] == "cylinder":
        return math.hypot(x, y) <= size["radius_mm"] and abs(z) <= size["height_mm"] / 2
    return math.hypot(x, y, z) <= size["radius_mm"]


def _zone_problems(task: dict[str, Any], xyz: tuple[float, ...]) -> list[str]:
    found = []
    space = task.get("safety_requirements", {}).get("safeguarded_space", {})
    for halfspace in space.get("halfspaces", []):
        if sum(n * p for n, p in zip(halfspace["normal"], xyz)) > halfspace["offset"] + 1e-6:
            found.append(f"TCP leaves the safeguarded space (normal {halfspace['normal']})")
    for zone in task.get("environment", {}).get("safety_zones", []):
        if zone["frame_id"] not in _WORLD_FRAMES:
            found.append(f"zone {zone['id']} is given in frame {zone['frame_id']}, not checked")
        elif zone["type"] == "exclusion" and _in_zone(zone["geometry"], xyz):
            found.append(f"TCP enters exclusion zone {zone['id']}")
    return found


def _path_problems(samples: list[_Sample], task: dict[str, Any]) -> list[str]:
    """One entry per kind of problem, with the first line where it occurs."""
    first: dict[str, int] = {}
    robot = load_system().robot
    for sample in samples:
        tcp = fk(robot, sample.q, sample.tool).xyz_mm
        contacts = [f"{c} closer than the clearance" for c in collisions(robot, sample.q, sample.tool)]
        for text in (*contacts, *_zone_problems(task, tcp)):
            first.setdefault(text, sample.line)
    return [f"line {line}: {text}" for text, line in first.items()]


def _stopping_distance(samples: list[_Sample]) -> float:
    robot = load_system().robot
    worst = 0.0
    for a, b in zip(samples, samples[1:]):
        if b.time_s > a.time_s:
            speed = [(v - u) / (b.time_s - a.time_s) for u, v in zip(a.q, b.q)]
            worst = max(worst, stopping_distance_mm(robot, b.q, speed, b.tool))
    return worst


def _number(node: Any) -> float:
    return -_number(node.operand) if isinstance(node, Unary) else float(node.value)


def _load_in_program(source: str) -> tuple[float, tuple[float, ...], tuple[float, ...]] | None:
    """Mass, centre and inertia of the $LOAD literal, as the controller will get them."""
    for stmt in walk(parse(source).main.body):
        if isinstance(stmt, Assign) and stmt.target.name == "$LOAD" and isinstance(stmt.value, Struct):
            values = dict(stmt.value.fields)
            centre, inertia = dict(values["CM"].fields), dict(values["J"].fields)  # type: ignore[union-attr]
            return (
                _number(values["M"]),
                tuple(_number(centre[k]) for k in "XYZ"),
                tuple(_number(inertia[k]) for k in "XYZ"),
            )
    return None


def _check_load(source: str, report: PreflightReport) -> None:
    robot = load_system().robot
    load = _load_in_program(source)
    if load is None:
        report.problems.append("$LOAD is not set with mass, centre and inertia")
        return
    mass, centre, inertia = load
    report.load_mass_kg, report.load_cog_mm = mass, centre
    report.load_cog_limit_mm = max_cog_distance_mm(robot, mass, math.hypot(centre[0], centre[1]))
    report.problems += load_problems(robot, mass, centre, inertia)


def _check_stops(
    source: str, task: dict[str, Any], cell: KrlCell, duration_s: float, stop_tests: int, options: dict[str, Any], report: PreflightReport
) -> None:
    idle = InputEvent(0.0, cell.stop_input, not cell.stop_active)
    holding = task.get("tool", {}).get("type", "gripper") in HOLDING_TOOLS
    for index in range(stop_tests):
        time_s = duration_s * index / stop_tests
        events = [
            InputEvent(time_s, cell.stop_input, cell.stop_active),
            InputEvent(duration_s + _RELEASE_AFTER_S, cell.stop_input, not cell.stop_active),
        ]
        if index:
            events.insert(0, idle)
        run = run_source(source, inputs=events, restarts=1, **options)
        report.stop_tests += 1
        if run.verdict != HALT:
            report.problems.append(f"stop input at {time_s:.2f} s: {run.first_problem() or 'the program does not stop'}")
            return
        state = {o.number: o.value for o in run.simulation.outputs}  # type: ignore[union-attr]
        if not holding and any(state.values()):
            on = ", ".join(str(n) for n, value in state.items() if value)
            report.problems.append(f"stop input at {time_s:.2f} s: output {on} stays on")
            return


def preflight(
    source: str, name: str, task: dict[str, Any], cell: KrlCell, stop_tests: int = DEFAULT_STOP_TESTS
) -> PreflightReport:
    report = PreflightReport(name, cell_measured=cell.measured)
    samples: list[_Sample] = []
    options = {
        "operating_mode": task["task"]["operating_mode"],
        "tcp_limit_mm_s": task.get("safety_requirements", {}).get("max_tcp_speed_mm_s"),
    }
    run = run_source(
        source,
        name,
        inputs=[InputEvent(0.0, cell.stop_input, not cell.stop_active)],
        on_sample=lambda *values: samples.append(_Sample(*values)),
        **options,
    )
    if run.verdict != PASS:
        report.problems.append(run.first_problem())
        return report
    _check_load(source, report)
    report.problems += _path_problems(samples, task)
    report.max_stopping_distance_mm = _stopping_distance(samples)
    _check_stops(source, task, cell, run.simulation.duration_s, stop_tests, options, report)  # type: ignore[union-attr]
    return report


def preflight_folder(folder: Path, tasks_dir: Path, cell: KrlCell) -> list[PreflightReport]:
    tasks = {}
    for path in sorted(tasks_dir.glob("T*.json")):
        task = json.loads(path.read_text(encoding="utf-8"))
        tasks[f"task_{task['task']['id']}"] = task
    return [
        preflight(path.read_text(encoding="utf-8"), path.name, tasks[path.stem], cell)
        for path in sorted(folder.glob("*.src"))
        if path.stem in tasks
    ]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check KRL programs before they go to a real KR 3 R540.")
    parser.add_argument("folder", type=Path, help="folder with task_<ID>.src files")
    parser.add_argument("--tasks-dir", type=Path, required=True, help="Task IR folder")
    parser.add_argument("--cell", type=Path, help="measured data of the real cell")
    parser.add_argument("--json", type=Path, help="write the full report to this file")
    args = parser.parse_args(argv)
    cell = load_cell(args.cell)
    reports = preflight_folder(args.folder, args.tasks_dir, cell)
    if not reports:
        parser.error(f"no programs in {args.folder} belong to a task in {args.tasks_dir}")

    print(DISCLAIMER)
    if not cell.measured:
        print("TCP, load and signals are assumed. Measure them and use --cell before a real run.")
    print(f"{'program':<20} {'':<5} {'stops':>5} {'STOP 1 mm':>9} {'load kg':>7} {'centre mm':>9} {'limit mm':>8}  problems")
    for r in reports:
        centre = f"{r.load_cog_mm[2]:.0f}" if r.load_cog_mm else "-"
        print(
            f"{r.name:<20} {'PASS' if r.passed else 'FAIL':<5} {r.stop_tests:>5} {r.max_stopping_distance_mm:>9.0f} "
            f"{r.load_mass_kg:>7.2f} {centre:>9} {r.load_cog_limit_mm:>8.0f}  {'; '.join(r.problems)}".rstrip()
        )
    passed = sum(r.passed for r in reports)
    print(f"{passed} of {len(reports)} programs passed")
    if args.json:
        text = json.dumps({"disclaimer": DISCLAIMER, "programs": [r.as_dict() for r in reports]}, indent=2)
        args.json.write_text(text + "\n", encoding="utf-8")
    return 0 if passed == len(reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
