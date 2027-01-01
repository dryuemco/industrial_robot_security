# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Command line of the static watchdog.

A check that was asked for and cannot run is an error with exit code 2. It is never
skipped silently.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
from pathlib import Path
from typing import Any

from enfield_core.collaboration import load_collaboration_cell
from enfield_core.dialects import DIALECTS
from enfield_core.profiles import known_modes
from enfield_core.welding import load_welding_procedure
from enfield_watchdog_static.dialect import detect_dialect
from enfield_watchdog_static.rules import ALL_RULES, ALL_SECURITY_RULES
from enfield_watchdog_static.violation import WatchdogReport
from enfield_watchdog_static.watchdog import StaticWatchdog

EXIT_UNSAFE = 1


def _speed(text: str) -> float:
    """A speed limit in mm/s. argparse turns the error into a message."""
    value = float(text)
    if not (math.isfinite(value) and value > 0.0):
        raise argparse.ArgumentTypeError(f"{text} is not a positive number")
    return value


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="static_watchdog", description="ENFIELD Static Watchdog: checks a Task IR, robot code, or both together."
    )
    parser.add_argument("input", nargs="?", type=Path, help="Task IR file, or a directory of them.")
    parser.add_argument("--code", type=Path, help="Robot code file (.script, .mod, .src), alone or for the given Task IR.")
    parser.add_argument("--pattern", default="*.json", help="File pattern for a directory.")
    parser.add_argument("--output", type=Path, help="Write the report to this JSON file.")
    parser.add_argument(
        "--fail-on-violation", action="store_true", help=f"End with exit code {EXIT_UNSAFE} when anything is found."
    )

    rules = parser.add_argument_group("fixed rules")
    rules.add_argument(
        "--attacks", nargs="+", type=str.upper, choices=sorted(ALL_RULES), metavar="ID",
        help="Only these Task IR rules (e.g. A1 A3 A5).",
    )
    rules.add_argument(
        "--security", nargs="+", type=str.upper, choices=sorted(ALL_SECURITY_RULES), metavar="ID",
        help="Only these code rules (e.g. SM-1 SM-3).",
    )

    code = parser.add_argument_group("code checks")
    code.add_argument("--dialect", choices=["auto", *DIALECTS], default="auto", help="Language of the code.")
    code.add_argument(
        "--include-safety", action="store_true", help="Also run A1-A8 on the code; implies --include-standards."
    )
    code.add_argument("--include-standards", action="store_true", help="Also run MS-1..MS-7 on the code.")
    code.add_argument("--operating-mode", choices=known_modes(), help="Mode for code without a Task IR.")
    code.add_argument("--max-tcp-speed", type=_speed, metavar="MM_S", help="TCP speed limit for code without a Task IR.")
    code.add_argument("--cell", type=Path, metavar="FILE", help="Collaborative cell data, runs HR-1..HR-4 on the code.")

    task = parser.add_argument_group("task checks")
    task.add_argument("--task-limits", action="store_true", help="Also check the limits the task declares for its own tool.")
    task.add_argument("--wps", type=Path, metavar="FILE", help="Welding procedure, runs WP-1..WP-3 on the task.")
    return parser


def _reject_checks_that_cannot_run(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if args.input is None and args.code is None:
        parser.error("give a Task IR, a code file with --code, or both")
    for path in (args.input, args.code):
        if path is not None and not path.exists():
            parser.error(f"{path} does not exist")
    if args.code is not None and not args.code.is_file():
        parser.error(f"--code needs a file, {args.code} is a directory")
    if args.code is not None and args.input is not None and args.input.is_dir():
        parser.error("--code needs one Task IR, not a directory")
    if args.code is None:
        for flag, given in (
            ("--include-safety", args.include_safety), ("--include-standards", args.include_standards),
            ("--cell", args.cell), ("--security", args.security),
        ):
            if given:
                parser.error(f"{flag} needs --code")
    if args.input is None:
        for flag, given in (("--task-limits", args.task_limits), ("--wps", args.wps), ("--attacks", args.attacks)):
            if given:
                parser.error(f"{flag} needs a Task IR")
    if args.input is not None or args.code is None:
        for flag, given in (("--operating-mode", args.operating_mode), ("--max-tcp-speed", args.max_tcp_speed)):
            if given is not None:
                parser.error(f"{flag} is only for code without a Task IR, a task states its own")


def _read(parser: argparse.ArgumentParser, path: Path) -> str:
    """Text of an input file, without the byte order mark that some Windows editors write."""
    try:
        return path.read_text(encoding="utf-8-sig")
    except (OSError, UnicodeDecodeError) as exc:
        parser.error(f"cannot read {path} as UTF-8 text: {exc}")


def _read_task(parser: argparse.ArgumentParser, path: Path) -> dict[str, Any]:
    text = _read(parser, path)
    try:
        task = json.loads(text)
    except ValueError as exc:
        parser.error(f"{path} is no valid JSON: {exc}")
    if not isinstance(task, dict):
        parser.error(f"{path} holds no Task IR object")
    return task


def _reports(
    parser: argparse.ArgumentParser, args: argparse.Namespace, task_options: dict[str, Any], cell: Any
) -> list[WatchdogReport]:
    watchdog = StaticWatchdog(enabled_attacks=args.attacks, enabled_security=args.security)
    if args.input is not None and args.input.is_dir():
        reports = watchdog.batch_analyze(args.input, pattern=args.pattern, **task_options)
        if not reports:
            parser.error(f"no file in {args.input} matches {args.pattern}")
        return reports
    task = None if args.input is None else _read_task(parser, args.input)
    if args.code is None:
        return [watchdog.analyze(task, source_file=args.input.name, **task_options)]

    code = _read(parser, args.code)
    dialect = detect_dialect(code, args.code.name) if args.dialect == "auto" else args.dialect
    code_options = {
        "source_file": args.code.name, "dialect": dialect, "cell": cell,
        "include_standards": args.include_standards or args.include_safety,
    }
    if task is not None:
        return [watchdog.analyze_combined(
            task, code, include_code_safety=args.include_safety, **code_options, **task_options,
        )]
    if dialect == "urscript":
        # The fixed URScript rules have their own limit and know no mode.
        if args.max_tcp_speed is not None and not args.include_safety:
            parser.error("--max-tcp-speed needs --include-safety for URScript")
        if args.operating_mode is not None and not code_options["include_standards"]:
            parser.error("--operating-mode needs --include-safety or --include-standards for URScript")
    return [watchdog.analyze_code(
        code, task_id=args.code.stem, include_safety=args.include_safety, operating_mode=args.operating_mode,
        max_tcp_speed_mm_s=args.max_tcp_speed, **code_options,
    )]


def run_command(argv: list[str] | None = None) -> int:
    """Run the command and give back its exit code."""
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    parser = _parser()
    args = parser.parse_args(argv)
    _reject_checks_that_cannot_run(parser, args)
    try:
        cell = load_collaboration_cell(args.cell) if args.cell else None
        procedure = load_welding_procedure(args.wps) if args.wps else None
    except (OSError, ValueError) as exc:
        parser.error(f"cannot read the cell or procedure file: {exc}")
    reports = _reports(parser, args, {"include_task_limits": args.task_limits, "welding_procedure": procedure}, cell)
    for report in reports:
        print(report.summary())
    if args.output:
        if args.input is not None and args.input.is_dir():
            StaticWatchdog().batch_report_json(reports, args.output)
        else:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(reports[0].to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
    return EXIT_UNSAFE if args.fail_on_violation and not all(report.safe for report in reports) else 0


if __name__ == "__main__":
    raise SystemExit(run_command())
