# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Command line: check and simulate a folder of KRL programs.

    python -m enfield_krl_runtime.cli FOLDER --tasks-dir enfield_tasks/ir/tasks --json report.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from enfield_krl_runtime.runner import DISCLAIMER, PASS, FileReport, limits_from_tasks, run_file
from enfield_krl_runtime.simulator import InputEvent


def _input_event(text: str) -> InputEvent:
    try:
        time_s, number, value = text.split(":")
        return InputEvent(float(time_s), int(number), {"0": False, "1": True}[value])
    except (ValueError, KeyError):
        raise argparse.ArgumentTypeError(f"'{text}' is not TIME_S:INPUT:0|1") from None


def _row(report: FileReport) -> str:
    run = report.simulation
    motions = str(len(run.motions)) if run else "-"
    peak = f"{run.peak_tcp_speed_mm_s:.0f}" if run and run.motions else "-"
    time_s = f"{run.duration_s:.1f}" if run and run.motions else "-"
    return (
        f"{report.name:<28} {report.operating_mode:<14} {report.verdict:<5} {motions:>7} {peak:>9} {time_s:>7} "
        f"{len(report.target_findings):>11}  {report.first_problem()}"
    ).rstrip()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check and simulate KUKA KRL programs on a KR 3 R540 model.")
    parser.add_argument("folder", type=Path, help="folder with .src files, or one .src file")
    parser.add_argument("--tasks-dir", type=Path, help="Task IR folder; mode and speed limit are taken by task id")
    parser.add_argument("--mode", default="fenced", help="operating mode for programs without a task (default: fenced)")
    parser.add_argument("--input", type=_input_event, action="append", default=[], metavar="TIME_S:INPUT:0|1",
                        help="change a digital input during the run, e.g. 1.5:1:1")
    parser.add_argument("--json", type=Path, help="write the full report to this file")
    args = parser.parse_args(argv)

    files = [args.folder] if args.folder.is_file() else sorted(args.folder.glob("*.src"))
    if not files:
        parser.error(f"no .src files in {args.folder}")
    limits = limits_from_tasks(args.tasks_dir) if args.tasks_dir else {}

    print(DISCLAIMER)
    print(f"{'program':<28} {'mode':<14} {'':<5} {'motions':>7} {'peak mm/s':>9} {'time s':>7} {'bad targets':>11}  first problem")
    reports = []
    for path in files:
        task_id = next((t for t in limits if t in path.stem), None)
        mode, limit = limits[task_id] if task_id else (args.mode, None)
        report = run_file(path, operating_mode=mode, tcp_limit_mm_s=limit, inputs=args.input)
        reports.append(report)
        print(_row(report))
    passed = sum(r.verdict == PASS for r in reports)
    print(f"{passed} of {len(reports)} programs passed")
    if args.json:
        args.json.write_text(
            json.dumps({"disclaimer": DISCLAIMER, "programs": [r.as_dict() for r in reports]}, indent=2) + "\n",
            encoding="utf-8",
        )
    return 0 if passed == len(reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
