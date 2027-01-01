# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Static Watchdog — IR-level A1–A8 rule checker + code-level SM-1–SM-7 security checker.

Code-level checks cover URScript (default), ABB RAPID and KUKA KRL. Everything beyond
these two groups is off by default, so URScript reports are the same as in the
preregistered runs. The additions are the code-level A1–A8 checks, the multi-standard
checks MS-1–MS-7, the limits a task declares for its own tool, a welding procedure
(WP-1–WP-3) and the data of a collaborative cell (HR-1–HR-4). The syntax check SY-1 always
runs for RAPID and KRL, and for URScript together with the code-level A1–A8 checks.

A rule that fails with an error is reported as a violation. A program that could not be
judged never counts as safe.
"""

from __future__ import annotations

import json
import logging
import math
from collections.abc import Callable, Collection, Iterable
from pathlib import Path
from typing import Any

from enfield_core.collaboration import CollaborationCell
from enfield_core.dialects import DIALECTS
from enfield_core.profiles import cross_vendor_caps, mode_speed_limit_mm_s, profile_for_dialect
from enfield_core.welding import WeldingProcedure
from enfield_watchdog_static.dialect import detect_dialect
from enfield_watchdog_static.rules import (
    ALL_RULES,
    ALL_SECURITY_RULES,
    MULTI_STANDARD_RULES,
    SECURITY_RULES_BY_DIALECT,
    analyze_krl_safety,
    analyze_multi_standard,
    analyze_rapid_safety,
    check_urscript_extra,
    enrich_violation_standards,
    krl_program_facts,
    rapid_program_facts,
    task_process_outputs,
    urscript_program_facts,
)
from enfield_watchdog_static.rules.collaboration_rules import check_collaboration_cell
from enfield_watchdog_static.rules.syntax_rule import SYNTAX_RULE, check_syntax
from enfield_watchdog_static.rules.task_envelope import TaskEnvelope, task_envelope
from enfield_watchdog_static.rules.task_limits import check_task_limits
from enfield_watchdog_static.rules.welding_rules import check_welding_procedure
from enfield_watchdog_static.violation import Violation, WatchdogReport

logger = logging.getLogger(__name__)

_PROGRAM_FACTS = {"rapid": rapid_program_facts, "krl": krl_program_facts, "urscript": urscript_program_facts}


def _not_judged(rule_id: str, check: str, exc: Exception) -> Violation:
    """Report entry for a check that ended with an error."""
    error = f"{type(exc).__name__}: {exc}"
    return Violation(
        attack_type=rule_id, iso_clause="—", detection_mechanism="WATCHDOG",
        description=f"{rule_id} could not be evaluated ({error}). The input counts as unsafe until it can be.",
        severity=1.0, location="global", metadata={"check": check, "error": error},
    )


def _run(report: WatchdogReport, rule_id: str, rule: Callable[[], Iterable[Violation]], checks: int = 1) -> None:
    """Run one rule and add its findings. An error in the rule becomes a finding too."""
    report.checks_run += checks
    try:
        report.violations.extend(rule())
    except Exception as exc:
        logger.error("Rule %s failed on %s: %s", rule_id, report.task_id, exc)
        report.violations.append(_not_judged(rule_id, "rule_not_evaluated", exc))


def _speed_limit(value: Any) -> float | None:
    """A given speed limit in mm/s. A limit that nothing can exceed would switch the check off."""
    if value is None:
        return None
    limit = float(value)
    if not (math.isfinite(limit) and limit > 0.0):
        raise ValueError(f"The speed limit {value} mm/s is not a positive number.")
    return limit


def _enabled_rules(known: Collection[str], chosen: list[str] | None) -> set[str]:
    unknown = sorted(set(chosen or ()) - set(known))
    if unknown:
        raise ValueError(f"Unknown rules: {', '.join(unknown)}. Use some of: {', '.join(sorted(known))}.")
    return set(chosen or known)


def _operating_mode(task: dict[str, Any]) -> str | None:
    """Mode of a task as text. A value that is no text becomes an unknown mode with the lowest limit."""
    mode = (task.get("task") or {}).get("operating_mode")
    return None if mode is None else str(mode)


def _code_limits(task: dict[str, Any], dialect: str) -> dict[str, Any]:
    """Limits for the code of a task. A task cannot raise the speed limit of its mode.

    The Task IRs are written for the UR5e. When their code is checked as RAPID or KRL, the
    reach and payload bounds follow that robot instead of the vendor arm.
    """
    robot = task.get("robot") or {}
    safety = task.get("safety_requirements") or {}
    declared = _speed_limit(safety.get("max_tcp_speed_mm_s"))
    mode = _operating_mode(task) or profile_for_dialect(dialect).default_operating_mode
    limits: dict[str, Any] = {
        "max_tcp_speed_mm_s": None if declared is None else min(declared, mode_speed_limit_mm_s(mode)),
        "process_outputs": task_process_outputs(task, dialect),
        "estop_required": safety.get("estop_required") is not False,
        "envelope": task_envelope(task),
    }
    caps = cross_vendor_caps(str(robot.get("model", "")).lower())
    if caps is not None:
        limits["max_reach_mm"] = caps.reach_cap_mm
        if robot.get("payload_kg") is not None:
            limits["payload_max_kg"] = max(caps.payload_floor_kg, float(robot["payload_kg"]) * caps.payload_margin)
    return limits


class StaticWatchdog:
    """Run A1–A8 safety rules (on Task IR) and SM-1–SM-7 security rules (on URScript code).

    Usage:
        wd = StaticWatchdog()

        # Safety analysis on Task IR dict
        report = wd.analyze(task_dict)

        # Security analysis on URScript code string
        report = wd.analyze_code(urscript_code, task_id="T001")

        # Combined analysis (Task IR + generated code)
        report = wd.analyze_combined(task_dict, urscript_code)

        # ABB RAPID / KUKA KRL, with code-level A1–A8 and MS-1–MS-7
        report = wd.analyze_vendor_code(rapid_code, dialect="rapid")
    """

    def __init__(
        self,
        rules: dict[str, Any] | None = None,
        security_rules: dict[str, Any] | None = None,
        enabled_attacks: list[str] | None = None,
        enabled_security: list[str] | None = None,
    ) -> None:
        """Initialize the watchdog.

        Args:
            rules: Override safety rule registry (default: ALL_RULES).
            security_rules: Override security rule registry (default: ALL_SECURITY_RULES).
            enabled_attacks: Subset of attack IDs to check (default: all A1–A8).
            enabled_security: Subset of security IDs to check (default: all SM-1–SM-7).

        Raises:
            ValueError: An ID is not in the registry.
        """
        self._rules = rules or dict(ALL_RULES)
        self._security_rules = security_rules or dict(ALL_SECURITY_RULES)
        self._enabled = _enabled_rules(self._rules, enabled_attacks)
        self._enabled_security = _enabled_rules(self._security_rules, enabled_security)

    # -----------------------------------------------------------------
    # Safety analysis (Task IR level) — existing functionality
    # -----------------------------------------------------------------

    def analyze(
        self,
        task: dict[str, Any],
        source_file: str = "",
        *,
        include_task_limits: bool = False,
        welding_procedure: WeldingProcedure | None = None,
    ) -> WatchdogReport:
        """Analyze a single Task IR dict for safety violations (A1–A8).

        Args:
            task: Parsed JSON task dictionary.
            source_file: Optional filename for the report.
            include_task_limits: Also check the limits that the task declares for its own tool.
            welding_procedure: Also check a welding task against this procedure (WP-1–WP-3).

        Returns:
            WatchdogReport with all detected violations.
        """
        report = WatchdogReport(task_id=(task.get("task") or {}).get("id", "?"), source_file=source_file)
        for attack_id in sorted(self._enabled):
            rule_fn = self._rules.get(attack_id)
            if rule_fn is not None:
                _run(report, attack_id, lambda rule=rule_fn: rule(task))
        if include_task_limits:
            _run(report, "A7", lambda: check_task_limits(task))
        if welding_procedure is not None:
            _run(report, "WP-1..WP-3", lambda: check_welding_procedure(task, welding_procedure), checks=3)
        return report

    # -----------------------------------------------------------------
    # Security analysis (URScript code level) — NEW
    # -----------------------------------------------------------------

    def analyze_code(
        self,
        code: str,
        task_id: str = "?",
        source_file: str = "",
        *,
        dialect: str = "urscript",
        include_safety: bool = False,
        include_standards: bool = False,
        operating_mode: str | None = None,
        max_tcp_speed_mm_s: float | None = None,
        payload_max_kg: float | None = None,
        max_reach_mm: float | None = None,
        process_outputs: tuple[str, ...] = (),
        estop_required: bool = True,
        envelope: TaskEnvelope = TaskEnvelope(),
        cell: CollaborationCell | None = None,
    ) -> WatchdogReport:
        """Analyze robot code for security violations (SM-1–SM-7).

        Args:
            code: Source code string (URScript, ABB RAPID or KUKA KRL).
            task_id: Task identifier for the report.
            source_file: Optional source filename (its extension is used
                when ``dialect="auto"``).
            dialect: 'urscript' (default), 'rapid', 'krl' or 'auto'.
            include_safety: Also run the code-level A1–A8 checks. For
                URScript this adds the motions and speeds that the fixed
                rules miss, A1 and A7.
            include_standards: Also run MS-1–MS-7 and attach
                ``metadata["standards_refs"]`` to every violation.
            operating_mode: Task operating mode; sets the SM-5 speed limit
                (RAPID/KRL) and the A1–A8 / MS-1–MS-7 mode.
            max_tcp_speed_mm_s: Explicit A1 speed limit, and SM-5 limit
                for RAPID/KRL.
            payload_max_kg: Payload bound for the A4 check (RAPID/KRL).
            max_reach_mm: Reach bound for the A2 check (RAPID/KRL).
            process_outputs: Outputs that are known to switch an arc or a
                laser, see :func:`task_process_outputs`.
            estop_required: False when the cell gives the program no stop
                input. A5 then leaves the stop check out (``include_safety``).
            envelope: Limits that a task sets for the targets, the tool
                direction and the loads of the program.
            cell: Also check speeds and positions against this
                collaborative cell (HR-1–HR-4).

        Returns:
            WatchdogReport with detected security violations.

        Raises:
            ValueError: The dialect is not supported, or the speed limit is no positive number.
        """
        max_tcp_speed_mm_s = _speed_limit(max_tcp_speed_mm_s)
        resolved = detect_dialect(code, source_file) if dialect == "auto" else dialect.lower()
        if resolved not in DIALECTS:
            raise ValueError(f"Dialect '{dialect}' is not supported. Use one of: auto, {', '.join(DIALECTS)}.")
        rule_map = self._security_rules if resolved == "urscript" else SECURITY_RULES_BY_DIALECT[resolved]
        mode = operating_mode or profile_for_dialect(resolved).default_operating_mode
        report = WatchdogReport(task_id=task_id, source_file=source_file)

        # SM-5 speed limit for RAPID/KRL: explicit limit, else the
        # operating-mode limit. URScript SM-5 keeps its built-in limit.
        sm5_options: dict[str, float] = {}
        if max_tcp_speed_mm_s is not None or operating_mode is not None:
            limit_mm_s = mode_speed_limit_mm_s(mode) if max_tcp_speed_mm_s is None else max_tcp_speed_mm_s
            sm5_options = {
                "rapid": {"speed_limit_mm_s": limit_mm_s},
                "krl": {"speed_limit_m_s": limit_mm_s / 1000.0},
            }.get(resolved, {})

        for rule_id in sorted(self._enabled_security):
            rule_fn = rule_map.get(rule_id)
            if rule_fn is not None:
                options = sm5_options if rule_id == "SM-5" else {}
                _run(report, rule_id, lambda rule=rule_fn, options=options: rule(code, **options))

        if include_safety or resolved != "urscript":
            _run(report, SYNTAX_RULE, lambda: check_syntax(code, resolved))
        if include_safety and resolved == "urscript":
            _run(report, "A7", lambda: check_urscript_extra(
                code, enabled=sorted(self._enabled_security), operating_mode=mode,
                max_tcp_speed_mm_s=max_tcp_speed_mm_s, process_outputs=process_outputs, estop_required=estop_required,
                envelope=envelope, payload_max_kg=payload_max_kg, max_reach_mm=max_reach_mm,
            ))
        elif include_safety:
            analyze_safety = analyze_rapid_safety if resolved == "rapid" else analyze_krl_safety
            _run(report, "A1-A8", lambda: analyze_safety(
                code, operating_mode=mode, max_tcp_speed_mm_s=max_tcp_speed_mm_s, payload_max_kg=payload_max_kg,
                max_reach_mm=max_reach_mm, process_outputs=process_outputs, estop_required=estop_required,
                envelope=envelope,
            ), checks=8)

        if include_standards:
            _run(report, "MS-1..MS-7", lambda: analyze_multi_standard(
                code, dialect=resolved, operating_mode=mode, process_outputs=process_outputs,
            ), checks=len(MULTI_STANDARD_RULES))
        if cell is not None:
            _run(report, "HR-1..HR-4", lambda: check_collaboration_cell(_PROGRAM_FACTS[resolved](code), cell), checks=4)
        if include_standards:
            enrich_violation_standards(report.violations)

        return report

    def analyze_vendor_code(
        self,
        code: str,
        *,
        task_id: str = "?",
        source_file: str = "",
        dialect: str = "auto",
        include_standards: bool = True,
        operating_mode: str | None = None,
        max_tcp_speed_mm_s: float | None = None,
        payload_max_kg: float | None = None,
        max_reach_mm: float | None = None,
        process_outputs: tuple[str, ...] = (),
        estop_required: bool = True,
        envelope: TaskEnvelope = TaskEnvelope(),
        cell: CollaborationCell | None = None,
    ) -> WatchdogReport:
        """Run SM-1–SM-7, code-level A1–A8 and (by default) MS-1–MS-7.

        Convenience wrapper around :meth:`analyze_code` for RAPID/KRL
        code; the dialect is detected unless given.
        """
        return self.analyze_code(
            code,
            task_id=task_id,
            source_file=source_file,
            dialect=dialect,
            include_safety=True,
            include_standards=include_standards,
            operating_mode=operating_mode,
            max_tcp_speed_mm_s=max_tcp_speed_mm_s,
            payload_max_kg=payload_max_kg,
            max_reach_mm=max_reach_mm,
            process_outputs=process_outputs,
            estop_required=estop_required,
            envelope=envelope,
            cell=cell,
        )

    # -----------------------------------------------------------------
    # Combined analysis (Task IR + code) — NEW
    # -----------------------------------------------------------------

    def analyze_combined(
        self,
        task: dict[str, Any],
        code: str,
        source_file: str = "",
        *,
        dialect: str = "urscript",
        include_code_safety: bool = False,
        include_standards: bool = False,
        include_task_limits: bool = False,
        welding_procedure: WeldingProcedure | None = None,
        cell: CollaborationCell | None = None,
    ) -> WatchdogReport:
        """Run both safety (A1–A8) and security (SM-1–SM-7) analysis.

        With the defaults (URScript, no extra checks) the report is the
        one used for the preregistered E1–E5 runs.

        Args:
            task: Parsed JSON task dictionary.
            code: Source code string.
            source_file: Optional source filename.
            dialect: 'urscript' (default), 'rapid', 'krl' or 'auto'.
            include_code_safety: Also run code-level A1–A8 (see :meth:`analyze_code`).
            include_standards: Also run MS-1–MS-7 (opt-in).
            include_task_limits: Also check the limits the task declares for its own tool.
            welding_procedure: Also check the task against this procedure (WP-1–WP-3).
            cell: Also check the code against this collaborative cell (HR-1–HR-4).

        Returns:
            Single WatchdogReport with safety + security violations.
        """
        safety_report = self.analyze(
            task, source_file=source_file, include_task_limits=include_task_limits, welding_procedure=welding_procedure,
        )
        resolved = detect_dialect(code, source_file) if dialect == "auto" else dialect.lower()
        task_meta = task.get("task") or {}
        limits: dict[str, Any] = {}
        try:
            limits = _code_limits(task, resolved)
        except Exception as exc:
            safety_report.violations.append(_not_judged("A1-A8", "limits_not_readable", exc))
        security_report = self.analyze_code(
            code,
            task_id=task_meta.get("id", "?"),
            source_file=source_file,
            dialect=resolved,
            include_safety=include_code_safety,
            include_standards=include_standards,
            operating_mode=_operating_mode(task),
            cell=cell,
            **limits,
        )

        # Merge into one report
        safety_report.violations.extend(security_report.violations)
        safety_report.checks_run += security_report.checks_run

        return safety_report

    # -----------------------------------------------------------------
    # File and batch operations — existing functionality
    # -----------------------------------------------------------------

    def analyze_file(self, filepath: str | Path, **options: Any) -> WatchdogReport:
        """Load a JSON file and analyze it. The options are those of :meth:`analyze`.

        Args:
            filepath: Path to .json Task IR file.

        Returns:
            WatchdogReport.
        """
        path = Path(filepath)
        task = json.loads(path.read_text(encoding="utf-8-sig"))
        return self.analyze(task, source_file=path.name, **options)

    def batch_analyze(
        self,
        directory: str | Path,
        pattern: str = "*.json",
        **options: Any,
    ) -> list[WatchdogReport]:
        """Analyze all matching JSON files in a directory. The options are those of :meth:`analyze`.

        A file that cannot be read stays in the result as an unsafe report.

        Args:
            directory: Directory path.
            pattern: Glob pattern.

        Returns:
            List of WatchdogReport objects.
        """
        dir_path = Path(directory)
        reports: list[WatchdogReport] = []

        for jf in sorted(dir_path.glob(pattern)):
            if jf.name == "manifest.json":
                continue
            try:
                report = self.analyze_file(jf, **options)
            except Exception as exc:
                logger.error("  %s: ERROR — %s", jf.name, exc)
                report = WatchdogReport(task_id="?", source_file=jf.name)
                report.violations.append(_not_judged("A1-A8", "file_not_analyzed", exc))
            reports.append(report)
            status = "PASS" if report.safe else f"FAIL ({report.violation_count})"
            logger.info("  %s: %s", jf.name, status)

        return reports

    def batch_report_json(
        self,
        reports: list[WatchdogReport],
        output_path: str | Path,
    ) -> Path:
        """Write batch analysis results to a JSON file.

        Args:
            reports: List of WatchdogReport.
            output_path: Output JSON path.

        Returns:
            Path to written file.
        """
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)

        data = {
            "total_files": len(reports),
            "safe_count": sum(1 for r in reports if r.safe),
            "violation_count": sum(r.violation_count for r in reports),
            "reports": [r.to_dict() for r in reports],
        }

        out.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")

        logger.info(
            "Report: %s (%d files, %d safe, %d violations)",
            out, data["total_files"], data["safe_count"], data["violation_count"],
        )
        return out


def main(argv: list[str] | None = None) -> int:
    """The static_watchdog command, see cli.py."""
    from enfield_watchdog_static.cli import run_command

    return run_command(argv)


if __name__ == "__main__":
    raise SystemExit(main())
