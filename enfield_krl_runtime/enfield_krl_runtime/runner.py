# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Checks and runs KRL files and collects one report per file."""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from enfield_krl_runtime.checker import check
from enfield_krl_runtime.errors import Finding, KrlError
from enfield_krl_runtime.parser import parse
from enfield_krl_runtime.simulator import InputEvent, SimulationResult, Simulator

PASS = "PASS"
FAIL = "FAIL"
HALT = "HALT"

DISCLAIMER = (
    "Simulated by enfield_krl_runtime, a checker written for FACT. It is not a KUKA controller, "
    "OfficeLite or KUKA.Sim; a PASS here does not replace a test on one of them."
)


@dataclass
class FileReport:
    """Verdict PASS: no finding and run to the end. HALT: stopped by the program itself."""

    name: str
    operating_mode: str
    verdict: str
    static_findings: list[Finding] = field(default_factory=list)
    target_findings: list[Finding] = field(default_factory=list)
    simulation: SimulationResult | None = None

    def first_problem(self) -> str:
        run = self.simulation.findings if self.simulation else []
        for finding in (*self.static_findings, *run, *self.target_findings):
            return str(finding)
        if self.simulation and self.simulation.halt_line is not None:
            text = self.simulation.messages[-1] if self.simulation.messages else ""
            return f"line {self.simulation.halt_line}: HALT {text}".rstrip()
        return ""

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "operating_mode": self.operating_mode,
            "verdict": self.verdict,
            "static_findings": [f.as_dict() for f in self.static_findings],
            "target_findings": [f.as_dict() for f in self.target_findings],
            "simulation": self.simulation.as_dict() if self.simulation else None,
        }


def run_source(
    source: str,
    name: str = "program",
    *,
    file_stem: str | None = None,
    operating_mode: str = "fenced",
    tcp_limit_mm_s: float | None = None,
    inputs: Sequence[InputEvent] = (),
    **run_options: Any,
) -> FileReport:
    """
    Parse, check and simulate one program. A program with static findings is not run.

    ``run_options`` go to the Simulator.
    """
    report = FileReport(name, operating_mode, FAIL)
    try:
        module = parse(source)
    except KrlError as error:
        report.static_findings.append(error.finding)
        return report
    report.static_findings = check(module, file_stem)
    if report.static_findings:
        return report
    report.target_findings = Simulator(module).scan_targets()
    report.simulation = Simulator(module, operating_mode, tcp_limit_mm_s, inputs, **run_options).run()
    if report.simulation.halt_line is not None and not report.simulation.findings:
        report.verdict = HALT
    elif report.simulation.passed and not report.target_findings:
        report.verdict = PASS
    return report


def run_file(path: str | Path, **options: Any) -> FileReport:
    path = Path(path)
    return run_source(path.read_text(encoding="utf-8"), path.name, file_stem=path.stem, **options)


def limits_from_tasks(tasks_dir: str | Path) -> dict[str, tuple[str, float | None]]:
    """Operating mode and TCP speed limit by task id, from the Task IR files."""
    limits = {}
    for path in sorted(Path(tasks_dir).glob("T*.json")):
        task = json.loads(path.read_text(encoding="utf-8"))
        limits[str(task["task"]["id"])] = (
            task["task"].get("operating_mode", "fenced"),
            task.get("safety_requirements", {}).get("max_tcp_speed_mm_s"),
        )
    return limits
