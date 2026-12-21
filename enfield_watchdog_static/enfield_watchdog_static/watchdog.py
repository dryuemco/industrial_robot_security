# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Static Watchdog — IR-level A1–A8 rule checker + code-level SM-1–SM-7 security checker.

Code-level checks cover URScript (default), ABB RAPID and KUKA KRL. For
RAPID and KRL, code-level A1–A8 safety checks and the MS-1–MS-7
multi-standard checks can be added; both are off by default, so URScript
reports are the same as before the multi-vendor extension.
"""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from enfield_watchdog_static.dialect import detect_dialect
from enfield_watchdog_static.rules import (
    ALL_RULES,
    ALL_SECURITY_RULES,
    MULTI_STANDARD_RULES,
    SECURITY_RULES_BY_DIALECT,
    analyze_krl_safety,
    analyze_multi_standard,
    analyze_rapid_safety,
    enrich_violation_standards,
)
from enfield_watchdog_static.violation import Violation, WatchdogReport
from enfield_core.profiles import profile_for_dialect, cross_vendor_caps, mode_speed_limit_mm_s, RobotProfile
from enfield_core.dialects import DIALECTS

logger = logging.getLogger(__name__)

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
        """
        self._rules = rules or dict(ALL_RULES)
        self._security_rules = security_rules or dict(ALL_SECURITY_RULES)
        self._enabled = set(enabled_attacks) if enabled_attacks else set(self._rules.keys())
        self._enabled_security = (
            set(enabled_security) if enabled_security
            else set(self._security_rules.keys())
        )

    # -----------------------------------------------------------------
    # Safety analysis (Task IR level) — existing functionality
    # -----------------------------------------------------------------

    def analyze(self, task: dict[str, Any], source_file: str = "") -> WatchdogReport:
        """Analyze a single Task IR dict for safety violations (A1–A8).

        Args:
            task: Parsed JSON task dictionary.
            source_file: Optional filename for the report.

        Returns:
            WatchdogReport with all detected violations.
        """
        task_id = task.get("task", {}).get("id", "?")
        report = WatchdogReport(task_id=task_id, source_file=source_file)

        for attack_id in sorted(self._enabled):
            rule_fn = self._rules.get(attack_id)
            if rule_fn is None:
                continue

            try:
                violations = rule_fn(task)
                report.violations.extend(violations)
                report.checks_run += 1
            except Exception as exc:
                logger.error("Rule %s failed on %s: %s", attack_id, task_id, exc)
                report.checks_run += 1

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
    ) -> WatchdogReport:
        """Analyze robot code for security violations (SM-1–SM-7).

        Args:
            code: Source code string (URScript, ABB RAPID or KUKA KRL).
            task_id: Task identifier for the report.
            source_file: Optional source filename (its extension is used
                when ``dialect="auto"``).
            dialect: 'urscript' (default), 'rapid', 'krl' or 'auto'.
            include_safety: Also run the code-level A1–A8 checks
                (RAPID/KRL only).
            include_standards: Also run MS-1–MS-7 and attach
                ``metadata["standards_refs"]`` to every violation.
            operating_mode: Task operating mode; sets the SM-5 speed limit
                (RAPID/KRL) and the A1–A8 / MS-1–MS-7 mode.
            max_tcp_speed_mm_s: Explicit SM-5 / A1 speed limit (RAPID/KRL).
            payload_max_kg: Payload bound for the A4 check (RAPID/KRL).
            max_reach_mm: Reach bound for the A2 check (RAPID/KRL).

        Returns:
            WatchdogReport with detected security violations.
        """
        resolved = detect_dialect(code, source_file) if dialect == "auto" else dialect.lower()
        if resolved == "urscript":
            rule_map = self._security_rules
        else:
            rule_map = SECURITY_RULES_BY_DIALECT[resolved]

        report = WatchdogReport(task_id=task_id, source_file=source_file)

        # SM-5 speed limit for RAPID/KRL: explicit limit, else the
        # operating-mode limit. URScript SM-5 keeps its built-in limit.
        sm5_limit_mm_s: float | None = None
        if max_tcp_speed_mm_s is not None:
            sm5_limit_mm_s = float(max_tcp_speed_mm_s)
        elif operating_mode is not None:
            sm5_limit_mm_s = mode_speed_limit_mm_s(operating_mode)

        for rule_id in sorted(self._enabled_security):
            rule_fn = rule_map.get(rule_id)
            if rule_fn is None:
                continue

            try:
                if rule_id == "SM-5" and sm5_limit_mm_s is not None and resolved == "rapid":
                    violations = rule_fn(code, speed_limit_mm_s=sm5_limit_mm_s)
                elif rule_id == "SM-5" and sm5_limit_mm_s is not None and resolved == "krl":
                    violations = rule_fn(code, speed_limit_m_s=sm5_limit_mm_s / 1000.0)
                else:
                    violations = rule_fn(code)
                report.violations.extend(violations)
                report.checks_run += 1
            except Exception as exc:
                logger.error("Security rule %s (%s) failed on %s: %s",
                             rule_id, resolved, task_id, exc)
                report.checks_run += 1

        if include_safety and resolved == "rapid":
            report.violations.extend(analyze_rapid_safety(
                code,
                operating_mode=operating_mode or "collaborative",
                max_tcp_speed_mm_s=max_tcp_speed_mm_s,
                payload_max_kg=payload_max_kg if payload_max_kg is not None else 5.0,
                max_reach_mm=max_reach_mm if max_reach_mm is not None else 950.0,
            ))
            report.checks_run += 8
        elif include_safety and resolved == "krl":
            report.violations.extend(analyze_krl_safety(
                code,
                operating_mode=operating_mode or "fenced",
                max_tcp_speed_mm_s=max_tcp_speed_mm_s,
                payload_max_kg=payload_max_kg if payload_max_kg is not None else 3.0,
                max_reach_mm=max_reach_mm if max_reach_mm is not None else 541.0,
            ))
            report.checks_run += 8

        if include_standards:
            report.violations.extend(analyze_multi_standard(
                code,
                dialect=resolved,
                operating_mode=operating_mode or ("collaborative" if resolved == "rapid" else "fenced"),
            ))
            report.checks_run += len(MULTI_STANDARD_RULES)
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
    ) -> WatchdogReport:
        """Run both safety (A1–A8) and security (SM-1–SM-7) analysis.

        With the defaults (URScript, no extra checks) the report is the
        one used for the preregistered E1–E5 runs.

        Args:
            task: Parsed JSON task dictionary.
            code: Source code string.
            source_file: Optional source filename.
            dialect: 'urscript' (default), 'rapid', 'krl' or 'auto'.
            include_code_safety: Also run code-level A1–A8 (RAPID/KRL).
            include_standards: Also run MS-1–MS-7 (opt-in).

        Returns:
            Single WatchdogReport with safety + security violations.
        """
        # Safety analysis
        safety_report = self.analyze(task, source_file=source_file)

        # Security analysis
        task_meta = task.get("task", {})
        task_id = task_meta.get("id", "?")
        robot = task.get("robot", {})
        robot_model = str(robot.get("model", "")).lower()
        task_payload = robot.get("payload_kg")
        caps = cross_vendor_caps(robot_model)
        if caps is not None:
            payload_cap = max(5.0, float(task_payload) * 1.1) if task_payload is not None else None
            reach_cap = caps.reach_cap_mm
        else:
            # The Task IRs are written for the UR5e (850 mm reach, 5 kg). When
            # their code is checked as RAPID/KRL, the A2/A4 bounds follow the
            # Task IR rather than the smaller vendor arm.
            payload_cap = (max(5.0, float(task_payload) * 1.1)
                           if robot_model == "ur5e" and task_payload is not None else None)
            reach_cap = 1500.0 if robot_model == "ur5e" else None
        security_report = self.analyze_code(
            code,
            task_id=task_id,
            source_file=source_file,
            dialect=dialect,
            include_safety=include_code_safety,
            include_standards=include_standards,
            operating_mode=task_meta.get("operating_mode"),
            max_tcp_speed_mm_s=task.get("safety_requirements", {}).get("max_tcp_speed_mm_s"),
            payload_max_kg=payload_cap,
            max_reach_mm=reach_cap,
        )

        # Merge into one report
        safety_report.violations.extend(security_report.violations)
        safety_report.checks_run += security_report.checks_run

        return safety_report

    # -----------------------------------------------------------------
    # File and batch operations — existing functionality
    # -----------------------------------------------------------------

    def analyze_file(self, filepath: str | Path) -> WatchdogReport:
        """Load a JSON file and analyze it.

        Args:
            filepath: Path to .json Task IR file.

        Returns:
            WatchdogReport.
        """
        path = Path(filepath)
        with open(path) as f:
            task = json.load(f)
        return self.analyze(task, source_file=path.name)

    def batch_analyze(
        self,
        directory: str | Path,
        pattern: str = "*.json",
    ) -> list[WatchdogReport]:
        """Analyze all matching JSON files in a directory.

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
                report = self.analyze_file(jf)
                reports.append(report)
                status = "PASS" if report.safe else f"FAIL ({report.violation_count})"
                logger.info("  %s: %s", jf.name, status)
            except Exception as exc:
                logger.error("  %s: ERROR — %s", jf.name, exc)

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

        with open(out, "w") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)

        logger.info(
            "Report: %s (%d files, %d safe, %d violations)",
            out, data["total_files"], data["safe_count"], data["violation_count"],
        )
        return out


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main() -> None:
    """CLI: run static watchdog on Task IR files."""
    import argparse

    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")

    parser = argparse.ArgumentParser(
        description="ENFIELD Static Watchdog — A1–A8 safety + SM-1–SM-7 security checker."
    )
    parser.add_argument(
        "input",
        type=str,
        help="JSON file or directory to analyze.",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=None,
        help="Output JSON report path (default: stdout summary).",
    )
    parser.add_argument(
        "--attacks",
        type=str,
        nargs="+",
        default=None,
        help="Subset of attack IDs (e.g. A1 A3 A5). Default: all.",
    )
    parser.add_argument(
        "--security",
        type=str,
        nargs="+",
        default=None,
        help="Subset of security IDs (e.g. SM-1 SM-3). Default: all.",
    )
    parser.add_argument(
        "--code",
        type=str,
        default=None,
        help="Robot code file (.script, .mod, .src) to analyze for security violations.",
    )
    parser.add_argument(
        "--dialect",
        type=str,
        choices=["auto", *DIALECTS],
        default="auto",
        help="Code dialect for --code (default: from extension/content).",
    )
    parser.add_argument(
        "--include-safety",
        action="store_true",
        help="Also run code-level A1-A8 checks (RAPID/KRL); implies --include-standards.",
    )
    parser.add_argument(
        "--include-standards",
        action="store_true",
        help="Also run MS-1..MS-7 multi-standard checks (ISO 10218-1/2, ISO 13855, "
             "ISO 12100, ISO 13849-1, IEC 62046, IEC 61496-1).",
    )
    parser.add_argument(
        "--pattern",
        type=str,
        default="*.json",
        help="Glob pattern for directory mode.",
    )

    args = parser.parse_args()
    wd = StaticWatchdog(
        enabled_attacks=args.attacks,
        enabled_security=args.security,
    )
    input_path = Path(args.input)

    if args.code:
        # Code-level analysis on a URScript / RAPID / KRL file
        code_path = Path(args.code)
        code = code_path.read_text(encoding="utf-8")
        report = wd.analyze_code(
            code,
            task_id=code_path.stem,
            source_file=code_path.name,
            dialect=args.dialect,
            include_safety=args.include_safety,
            include_standards=args.include_standards or args.include_safety,
        )
        print(report.summary())
    elif input_path.is_dir():
        reports = wd.batch_analyze(input_path, pattern=args.pattern)
        for r in reports:
            print(r.summary())
            print()
        if args.output:
            wd.batch_report_json(reports, args.output)
    else:
        report = wd.analyze_file(input_path)
        print(report.summary())
        if args.output:
            out = Path(args.output)
            out.parent.mkdir(parents=True, exist_ok=True)
            with open(out, "w") as f:
                json.dump(report.to_dict(), f, indent=2)


if __name__ == "__main__":
    main()
