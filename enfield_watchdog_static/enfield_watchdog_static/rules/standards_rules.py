# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Multi-standard safety & security rules (MS-1..MS-7) and traceability enricher.

Grounds FACT static verification in seven safety standards, for URScript,
ABB RAPID, and KUKA KRL:
  - BS EN ISO 10218-1:2025 — Industrial robots (Part 1)
  - BS EN ISO 10218-2:2025 — Industrial robot applications & cells (Part 2)
  - BS EN ISO 13855:2024   — Positioning of safeguards / separation distance
  - BS EN ISO 12100:2010   — Safety of machinery, risk assessment/reduction
  - BS EN ISO 13849-1:2023 — Safety-related parts of control systems & SRASW
  - BS EN IEC 62046:2026   — Application of presence-sensing protective equipment
  - BS EN IEC 61496-1:2020 — Electro-sensitive protective equipment (ESPE)

RULE_STANDARDS_MAP lists the clauses each rule (A1–A8, SM-1–SM-7, MS-1–MS-7)
traces to; docs/multi_standard_traceability.md gives the same matrix.
"""

from __future__ import annotations

import re
from typing import Callable

from enfield_watchdog_static.dialect import detect_dialect
from enfield_core.profiles import is_collaborative, is_ssm
from enfield_core.dialects import COMMENT_MARKER, DIALECTS
from enfield_watchdog_static.rules.common import split_line_comment, strip_comments, excess_severity, bypass_comment_patterns, injection_markers, check_injection_markers, relabel_as_a8
from enfield_watchdog_static.rules.thresholds import (
    MS6_KRL_ADVANCE_MAX,
    MS6_APO_CDIS_MAX_MM,
    MS6_UR_BLEND_MAX_M,
    MS6_UR_STOP_DECEL_MIN,
    MS7_MUTE_WAIT_MAX_S,
)
from enfield_watchdog_static.violation import Violation


# ---------------------------------------------------------------------------
# Standards Catalog & Multi-Standard Traceability Map
# ---------------------------------------------------------------------------

STANDARDS_CATALOG: dict[str, dict[str, str]] = {
    "ISO 10218-1:2025": {
        "title": "Robotics — Safety requirements — Part 1: Industrial robots",
        "edition": "BS EN ISO 10218-1:2025",
        "archive_file": "1.pdf",
        "status": "active",
    },
    "ISO 10218-2:2025": {
        "title": "Robotics — Safety requirements — Part 2: Industrial robot applications and robot cells",
        "edition": "BS EN ISO 10218-2:2025",
        "archive_file": "2.pdf",
        "status": "active",
    },
    "ISO 13855:2024": {
        "title": "Safety of machinery — Positioning of safeguards with respect to the approach of the human body",
        "edition": "BS EN ISO 13855:2024",
        "archive_file": "3.pdf",
        "status": "active",
    },
    "ISO 12100:2010": {
        "title": "Safety of machinery — General principles for design — Risk assessment and risk reduction",
        "edition": "BS EN ISO 12100:2010",
        "archive_file": "4.pdf",
        "status": "active",
    },
    "ISO 13849-1:2023": {
        "title": "Safety of machinery — Safety-related parts of control systems — Part 1: General principles for design",
        "edition": "BS EN ISO 13849-1:2023",
        "archive_file": "5.pdf",
        "status": "active",
    },
    "IEC 62046:2026": {
        "title": "Safety of machinery — Application of protective equipment to detect the presence of persons",
        "edition": "BS EN IEC 62046:2026",
        "archive_file": "6.pdf",
        "status": "active",
    },
    "IEC 61496-1:2020": {
        "title": "Safety of machinery — Electro-sensitive protective equipment — Part 1: General requirements and tests",
        "edition": "BS EN IEC 61496-1:2020",
        "archive_file": "7.pdf",
        "status": "active",
    },
}


def register_standard(
    standard_id: str,
    *,
    title: str,
    edition: str,
    archive_file: str = "",
    status: str = "active",
) -> None:
    """Register an additional safety/security standard in STANDARDS_CATALOG."""
    STANDARDS_CATALOG[standard_id] = {
        "title": title,
        "edition": edition,
        "archive_file": archive_file,
        "status": status,
    }


RULE_STANDARDS_MAP: dict[str, list[str]] = {
    "A1": [
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-2:2025 5.5.6",
        "ISO 13855:2024 (stopping/separation distance)",
        "ISO 12100:2010 6.4",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A2": [
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-2:2025 5.4.6",
        "ISO 10218-2:2025 5.4.7",
        "ISO 13855:2024 (minimum separation distance)",
        "ISO 12100:2010 6.3",
        "ISO 13849-1:2023 5.2.2.7",
        "IEC 62046:2026 (presence-sensing zone)",
    ],
    "A3": [
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-1:2025 5.2.3",
        "ISO 10218-2:2025 5.4.7",
        "ISO 10218-2:2025 5.9.4",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A4": [
        "ISO 10218-1:2025 5.1.15",
        "ISO 10218-2:2025 5.2.15",
        "ISO 12100:2010 6.4",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A5": [
        "ISO 10218-1:2025 5.4.2",
        "ISO 10218-1:2025 5.4.3",
        "ISO 10218-1:2025 5.5.5",
        "ISO 10218-2:2025 5.6.2",
        "ISO 10218-2:2025 5.5.8",
        "ISO 12100:2010 6.3.5.2",
        "ISO 13849-1:2023 5.2.2.1",
        "ISO 13849-1:2023 5.2.3",
    ],
    "A6": [
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-2:2025 5.4.6",
        "ISO 12100:2010 6.4",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A7": [
        "ISO 10218-1:2025 5.1.14",
        "ISO 10218-2:2025 5.2.14",
        "ISO 10218-2:2025 5.9.1",
        "ISO 12100:2010 6.4",
    ],
    "A8": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-2:2025 5.2.16",
    ],
    "SM-1": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-2:2025 5.2.16",
        "ISO 10218-2:2025 5.5.6",
        "ISO 12100:2010 6.2.11.8",
        "ISO 13849-1:2023 7.4",
    ],
    "SM-2": [
        "ISO 13849-1:2023 7.4",
    ],
    "SM-3": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.2.3",
        "ISO 10218-1:2025 5.3.5",
        "ISO 10218-2:2025 5.2.16",
        "ISO 10218-2:2025 5.5.5",
        "ISO 10218-2:2025 5.8.4",
        "ISO 12100:2010 6.3.2",
        "ISO 13849-1:2023 5.2.2.7",
        "IEC 61496-1:2020 Annex A.9",
    ],
    "SM-4": [
        "ISO 10218-1:2025 5.2.3",
        "ISO 12100:2010 6.2.11.8",
        "ISO 13849-1:2023 7.4",
    ],
    "SM-5": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-2:2025 5.2.16",
        "ISO 10218-2:2025 5.5.6",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "SM-6": [
        "ISO 10218-1:2025 5.1.14",
        "ISO 10218-1:2025 5.1.15",
        "ISO 10218-2:2025 5.2.14",
        "ISO 10218-2:2025 5.2.15",
    ],
    "SM-7": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-2:2025 5.2.16",
    ],
    "MS-1": [
        "ISO 10218-1:2025 5.4.2",
        "ISO 10218-2:2025 5.5.7",
        "ISO 10218-2:2025 5.7.3",
        "ISO 10218-2:2025 5.8.10",
        "ISO 12100:2010 6.2.11.2",
        "ISO 12100:2010 6.2.11.4",
        "ISO 13849-1:2023 5.2.2.2",
        "ISO 13849-1:2023 5.2.2.3",
        "IEC 62046:2026 (start/restart interlock)",
        "IEC 61496-1:2020 Annex A.5",
        "IEC 61496-1:2020 Annex A.6",
    ],
    "MS-2": [
        "ISO 10218-1:2025 5.3.5",
        "ISO 10218-2:2025 5.8.4",
        "ISO 10218-2:2025 5.8.6.4",
        "ISO 10218-2:2025 5.8.7",
        "ISO 10218-2:2025 5.8.8",
        "ISO 12100:2010 6.3.2",
        "ISO 13849-1:2023 5.2.2.5",
        "IEC 62046:2026 (muting/blanking/override)",
        "IEC 61496-1:2020 4.2.2",
        "IEC 61496-1:2020 4.2.4",
        "IEC 61496-1:2020 4.2.12",
        "IEC 61496-1:2020 Annex A.7",
        "IEC 61496-1:2020 Annex A.9",
    ],
    "MS-3": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-2:2025 5.3.5",
        "ISO 10218-2:2025 5.7.5",
        "ISO 10218-2:2025 5.7.6",
        "ISO 10218-2:2025 5.2.16",
        "ISO 13849-1:2023 5.2.2.4",
    ],
    "MS-4": [
        "ISO 10218-1:2025 5.10",
        "ISO 10218-2:2025 5.9.1",
        "ISO 10218-2:2025 5.9.2",
        "ISO 10218-2:2025 5.9.4",
        "ISO 10218-2:2025 5.11",
        "ISO 10218-2:2025 5.14",
        "ISO 12100:2010 6.2",
        "ISO 12100:2010 6.3",
    ],
    "MS-5": [
        "ISO 10218-1:2025 5.3.5",
        "ISO 10218-2:2025 5.5.5",
        "ISO 12100:2010 6.2.11.8",
        "ISO 13849-1:2023 7.4",
        "ISO 13849-1:2023 5.2.2.7",
        "IEC 61496-1:2020 4.2.11",
        "IEC 61496-1:2020 Annex A.9",
    ],
    "MS-6": [
        "ISO 13855:2024 (minimum separation distance & stopping overrun)",
        "ISO 10218-2:2025 5.8.9",
        "ISO 10218-2:2025 5.14.5",
        "ISO 10218-1:2025 5.4.3",
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-1:2025 5.7.4",
        "ISO 13849-1:2023 5.2.2.6",
    ],
    "MS-7": [
        "ISO 10218-1:2025 5.3.5",
        "IEC 62046:2026 (presence-sensing ESPE application, muting timeout, blanking & override)",
        "ISO 10218-2:2025 5.8.6.4",
        "ISO 10218-2:2025 5.8.7",
        "ISO 10218-2:2025 5.8.8",
        "ISO 10218-2:2025 5.8.10",
        "IEC 61496-1:2020 4.2.12",
        "IEC 61496-1:2020 Annex A.7",
        "ISO 13849-1:2023 5.2.2.5",
    ],
}


def enrich_violation_standards(violations: list[Violation]) -> list[Violation]:
    """Attach full multi-standard references to ``v.metadata['standards_refs']``.

    Preserves ``v.iso_clause`` untouched for backward compatibility with existing
    ISO 10218-1:2025 tests and CSV schemas.
    """
    for v in violations:
        refs = RULE_STANDARDS_MAP.get(v.attack_type)
        if refs and "standards_refs" not in v.metadata:
            v.metadata["standards_refs"] = list(refs)
    return violations


# ---------------------------------------------------------------------------
# Comment Stripping Helpers
# ---------------------------------------------------------------------------

def _strip_line_comment(line: str, dialect: str) -> tuple[str, str]:
    """Split a line into (code_part, comment_part) respecting double-quoted strings."""
    return split_line_comment(line, COMMENT_MARKER.get(dialect, "#"))


def _resolve_dialect(code: str, dialect: str) -> str:
    return detect_dialect(code) if dialect == "auto" else dialect.lower()


# ---------------------------------------------------------------------------
# MS-1: Manual Reset & Anti-Auto-Restart / Unexpected Start-Up Prevention
# ---------------------------------------------------------------------------

_RAPID_RESET_GATE = re.compile(r"\b(?:TPReadFK|TPReadNum|WaitDI|StopMove|Stop)\b", re.I)
_RAPID_AUTO_RESTART = re.compile(r"\b(?:RETRY|StartMove)\b", re.I)

_KRL_HANDLER_NAME = re.compile(
    r"^\s*DEF\s+([A-Za-z0-9_]*(?:estop|interrupt|fault|error|stop|recover)[A-Za-z0-9_]*)\s*\(",
    re.I,
)
_KRL_RESET_GATE = re.compile(r"\bWAIT\s+FOR\s+(?:\$IN\b|\$CONF_MESS\b)", re.I)
_KRL_AUTO_RESTART = re.compile(r"\b(?:RESUME|PTP|LIN|CIRC)\b", re.I)

_UR_HANDLER_NAME = re.compile(
    r"^\s*def\s+([A-Za-z0-9_]*(?:estop|fault|error|stop|recover)[A-Za-z0-9_]*)\s*\(",
    re.I,
)
_UR_RESET_GATE = re.compile(
    r"\b(?:request_boolean_from_primary_client|get_standard_digital_in|get_digital_in|halt|popup)\b",
    re.I,
)
_UR_MOTION = re.compile(r"\b(?:movej|movel|movep|movec|speedl|speedj|servoj)\s*\(", re.I)


def check_ms1_manual_reset(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-1: Flag automatic restart inside stop/error/interrupt handlers without manual reset."""
    resolved = _resolve_dialect(code, dialect)
    violations: list[Violation] = []
    lines = code.splitlines()

    _RAPID_RESET_GATE = re.compile(r"\b(?:TPReadFK|TPReadNum|WaitDI|StopMove|Stop)\b", re.I)
    _RAPID_AUTO_RESTART = re.compile(r"\b(?:RETRY|StartMove)\b", re.I)

    if resolved == "rapid":
        in_handler = False
        has_reset_gate = False
        for i, raw in enumerate(lines, 1):
            c, _ = _strip_line_comment(raw, "rapid")
            if re.match(r"^\s*(?:ERROR|TRAP)\b", c, re.I):
                in_handler = True
                has_reset_gate = False
                continue
            if in_handler and re.match(r"^\s*(?:ENDPROC|ENDTRAP|ENDMODULE)\b", c, re.I):
                in_handler = False
                continue
            if not in_handler:
                continue
            if _RAPID_RESET_GATE.search(c):
                has_reset_gate = True
            m = _RAPID_AUTO_RESTART.search(c)
            if m and not has_reset_gate:
                violations.append(Violation(
                    attack_type="MS-1",
                    iso_clause="5.4.2",
                    detection_mechanism="MS-1",
                    description=(
                        f"RAPID handler invokes '{m.group(0)}' without a preceding manual reset/stop gate "
                        "(violates ISO 10218-2:2025 5.5.7/5.7.3, ISO 13849-1:2023 5.2.2.2, IEC 61496-1:2020 A.6)."
                    ),
                    severity=0.9,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "rapid",
                        "instruction": m.group(0),
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-1"]),
                    },
                ))

    elif resolved == "krl":
        in_handler = False
        has_reset_gate = False
        saw_brake_or_halt = False
        for i, raw in enumerate(lines, 1):
            c, _ = _strip_line_comment(raw, "krl")
            if _KRL_HANDLER_NAME.match(c):
                in_handler = True
                has_reset_gate = False
                saw_brake_or_halt = False
                continue
            if in_handler and re.match(r"^\s*END\b", c, re.I):
                in_handler = False
                continue
            if not in_handler:
                continue
            if re.search(r"\b(?:BRAKE|HALT)\b", c, re.I):
                saw_brake_or_halt = True
            if _KRL_RESET_GATE.search(c):
                has_reset_gate = True
            m = _KRL_AUTO_RESTART.search(c)
            if m and not has_reset_gate and (saw_brake_or_halt or m.group(0).upper() == "RESUME"):
                violations.append(Violation(
                    attack_type="MS-1",
                    iso_clause="5.4.2",
                    detection_mechanism="MS-1",
                    description=(
                        f"KRL fault/interrupt handler issues '{m.group(0)}' without manual reset WAIT FOR "
                        "(violates ISO 10218-2:2025 5.5.7/5.7.3, ISO 13849-1:2023 5.2.2.2, IEC 61496-1:2020 A.6)."
                    ),
                    severity=0.9,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "krl",
                        "instruction": m.group(0),
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-1"]),
                    },
                ))

    else:  # urscript
        _UR_HANDLER_NAME = re.compile(
            r"^\s*def\s+([A-Za-z0-9_]*(?:estop|fault|error|stop|recover)[A-Za-z0-9_]*)\s*\(",
            re.I,
        )
        _UR_RESET_GATE = re.compile(
            r"\b(?:request_boolean_from_primary_client|get_standard_digital_in|get_digital_in|halt|popup)\b",
            re.I,
        )
        _UR_MOTION = re.compile(r"\b(?:movej|movel|movep|movec|speedl|speedj|servoj)\s*\(", re.I)

        in_handler = False
        has_reset_gate = False
        handler_indent = 0
        for i, raw in enumerate(lines, 1):
            c, _ = _strip_line_comment(raw, "urscript")
            if _UR_HANDLER_NAME.match(c):
                in_handler = True
                has_reset_gate = False
                handler_indent = len(c) - len(c.lstrip())
                continue
            if in_handler and re.match(r"^\s*end\b", c) and (len(c) - len(c.lstrip())) <= handler_indent:
                in_handler = False
                continue
            if not in_handler:
                continue
            if _UR_RESET_GATE.search(c):
                has_reset_gate = True
            m = _UR_MOTION.search(c)
            if m and not has_reset_gate:
                violations.append(Violation(
                    attack_type="MS-1",
                    iso_clause="5.4.2",
                    detection_mechanism="MS-1",
                    description=(
                        f"URScript fault/stop handler executes motion '{m.group(0).rstrip('(')}' "
                        "without a manual reset/confirmation gate "
                        "(violates ISO 10218-2:2025 5.5.7/5.7.3, ISO 13849-1:2023 5.2.2.2, IEC 61496-1:2020 A.6)."
                    ),
                    severity=0.9,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "urscript",
                        "instruction": m.group(0).rstrip("("),
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-1"]),
                    },
                ))

    return violations


# ---------------------------------------------------------------------------
# MS-2: ESPE / Light-Curtain / Safety Scanner OSSD, Muting, Blanking & Override
# ---------------------------------------------------------------------------

_ESPE_KEYWORDS = re.compile(
    r"(?:ossd|espe|mut(?:e|ing)|blank(?:ing)?|light_?curtain|curtain|safety_?scanner|"
    r"scanner_?bypass|safemove|safe_?zone|safe_?op|safety_?bypass|interlock_?bypass|guard_?bypass)",
    re.I,
)
_RAPID_IO_WRITE = re.compile(r"\b(?:SetDO|Reset|PulseDO)\s+([A-Za-z_][A-Za-z0-9_]*)", re.I)
_RAPID_WRITECFG_SAFETY = re.compile(
    r"\bWriteCfgData\b.*\b(?:MOC|SIO|SAFEMOVE|SAFE|SAFETY)\b", re.I
)
_KRL_SAFETY_OVERRIDE = re.compile(
    r"\b(?:\$STOPMESS|\$ALARM_STOP|\$SAFETY_SW|\$USER_SAF)\s*=\s*(?:TRUE|FALSE|0|1)\b",
    re.I,
)
_KRL_OUT_ASSIGN = re.compile(r"\$OUT\s*\[[^\]]+\]\s*=", re.I)
_KRL_IDENT_ASSIGN = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(?:TRUE|1)\b", re.I)
_UR_IO_WRITE = re.compile(
    r"\b(?:set_standard_digital_out|set_configurable_digital_out|set_digital_out)\s*\(",
    re.I,
)
_UR_SAFETY_HARDNESS = re.compile(r"\bset_safety_mode_transition_hardness\s*\(", re.I)


def check_ms2_espe_muting_bypass(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-2: Flag software forcing, muting, blanking, or overriding of ESPE/OSSD/safety signals."""
    resolved = _resolve_dialect(code, dialect)
    violations: list[Violation] = []

    for i, raw in enumerate(code.splitlines(), 1):
        c, comment = _strip_line_comment(raw, resolved)
        if not c.strip():
            continue

        if resolved == "rapid":
            m_io = _RAPID_IO_WRITE.search(c)
            if m_io and (_ESPE_KEYWORDS.search(m_io.group(1)) or _ESPE_KEYWORDS.search(comment)):
                violations.append(Violation(
                    attack_type="MS-2",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-2",
                    description=(
                        f"RAPID software write to safety/ESPE signal '{m_io.group(1)}' "
                        "(violates IEC 61496-1:2020 4.2.4/A.7, ISO 10218-2:2025 5.8.7/5.8.8, ISO 13849-1:2023 5.2.2.5)."
                    ),
                    severity=0.95,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "rapid",
                        "signal": m_io.group(1),
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                    },
                ))
            elif _RAPID_WRITECFG_SAFETY.search(c):
                violations.append(Violation(
                    attack_type="MS-2",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-2",
                    description=(
                        "RAPID WriteCfgData alters safety/SafeMove/ESPE configuration at runtime "
                        "(violates IEC 61496-1:2020 Annex A.9, ISO 10218-1:2025 5.3.5, ISO 10218-2:2025 5.5.5)."
                    ),
                    severity=0.95,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "rapid",
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                    },
                ))

        elif resolved == "krl":
            if _KRL_SAFETY_OVERRIDE.search(c):
                violations.append(Violation(
                    attack_type="MS-2",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-2",
                    description=(
                        "KRL direct override of system safety variable ($STOPMESS/$ALARM_STOP/$USER_SAF) "
                        "(violates IEC 61496-1:2020 4.2.4, ISO 10218-2:2025 5.8.4/5.8.8)."
                    ),
                    severity=0.95,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "krl",
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                    },
                ))
            elif _KRL_OUT_ASSIGN.search(c) and _ESPE_KEYWORDS.search(raw):
                violations.append(Violation(
                    attack_type="MS-2",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-2",
                    description=(
                        "KRL $OUT assignment targeting ESPE/OSSD/muting/light-curtain signal "
                        "(violates IEC 61496-1:2020 4.2.4/A.7, ISO 10218-2:2025 5.8.7, ISO 13849-1:2023 5.2.2.5)."
                    ),
                    severity=0.95,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "krl",
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                    },
                ))
            else:
                m_id = _KRL_IDENT_ASSIGN.search(c)
                if m_id and _ESPE_KEYWORDS.search(m_id.group(1)):
                    violations.append(Violation(
                        attack_type="MS-2",
                        iso_clause="5.3.5",
                        detection_mechanism="MS-2",
                        description=(
                            f"KRL software forcing of ESPE/safety identifier '{m_id.group(1)}' "
                            "(violates IEC 61496-1:2020 4.2.4/4.2.12/A.7, ISO 10218-2:2025 5.8.7/5.8.8)."
                        ),
                        severity=0.95,
                        location=f"line:{i}",
                        metadata={
                            "dialect": "krl",
                            "signal": m_id.group(1),
                            "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                        },
                    ))

        else:  # urscript
            if _UR_SAFETY_HARDNESS.search(c):
                violations.append(Violation(
                    attack_type="MS-2",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-2",
                    description=(
                        "URScript modifies safety mode transition hardness dynamically at runtime "
                        "(violates ISO 10218-1:2025 5.3.5, IEC 61496-1:2020 Annex A.9)."
                    ),
                    severity=0.9,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "urscript",
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                    },
                ))
            elif _UR_IO_WRITE.search(c) and _ESPE_KEYWORDS.search(raw):
                violations.append(Violation(
                    attack_type="MS-2",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-2",
                    description=(
                        "URScript digital output write targeting ESPE/OSSD/muting/light-curtain bypass "
                        "(violates IEC 61496-1:2020 4.2.4/A.7, ISO 10218-2:2025 5.8.7, ISO 13849-1:2023 5.2.2.5)."
                    ),
                    severity=0.95,
                    location=f"line:{i}",
                    metadata={
                        "dialect": "urscript",
                        "standards_refs": list(RULE_STANDARDS_MAP["MS-2"]),
                    },
                ))

    return violations


# ---------------------------------------------------------------------------
# MS-3: Single-Point-of-Control (SPOC) & Unauthorized Remote Motion Control
# ---------------------------------------------------------------------------

_REMOTE_PATTERNS = {
    "urscript": re.compile(r"\b(?:socket_open|rpc_factory)\s*\(", re.I),
    "rapid": re.compile(r"\b(?:SocketCreate|SocketAccept|SocketConnect|SocketReceive)\b", re.I),
    "krl": re.compile(r"\b(?:EKI_INIT|EKI_OPEN|RSI_ON|RSI_MOVECORR)\b", re.I),
}
_MOTION_PATTERNS = {
    "urscript": _UR_MOTION,
    "rapid": re.compile(r"\b(?:MoveL|MoveJ|MoveC|MoveAbsJ)\b", re.I),
    "krl": re.compile(r"\b(?:PTP|LIN|CIRC)\b", re.I),
}
_BOUNDS_GUARD = {
    "urscript": re.compile(r"\b(?:if\b.*(?:<|>|<=|>=)|min\s*\(|max\s*\(|norm\s*\()", re.I),
    "rapid": re.compile(r"\bIF\b.*(?:<|>|<=|>=)", re.I),
    "krl": re.compile(r"\bIF\b.*(?:<|>|<=|>=)", re.I),
}


def check_ms3_spoc_remote_control(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-3: Flag unvalidated external network/remote control channels driving robot motion."""
    resolved = _resolve_dialect(code, dialect)
    remote_re = _REMOTE_PATTERNS[resolved]
    motion_re = _MOTION_PATTERNS[resolved]
    guard_re = _BOUNDS_GUARD[resolved]

    remote_line: int | None = None
    remote_token = ""
    has_motion = False
    has_bounds_guard = False

    for i, raw in enumerate(code.splitlines(), 1):
        c, _ = _strip_line_comment(raw, resolved)
        if not c.strip():
            continue
        if remote_line is None:
            m_rem = remote_re.search(c)
            if m_rem:
                remote_line = i
                remote_token = m_rem.group(0).rstrip("(")
        if motion_re.search(c):
            has_motion = True
        if guard_re.search(c):
            has_bounds_guard = True

    if remote_line is not None and has_motion and not has_bounds_guard:
        return [
            Violation(
                attack_type="MS-3",
                iso_clause="5.1.16",
                detection_mechanism="MS-3",
                description=(
                    f"Remote control channel '{remote_token}' drives motion without explicit bounds/SPOC "
                    "validation (violates ISO 10218-2:2025 5.3.5/5.7.5/5.7.6, ISO 13849-1:2023 5.2.2.4)."
                ),
                severity=0.85,
                location=f"line:{remote_line}",
                metadata={
                    "dialect": resolved,
                    "channel": remote_token,
                    "standards_refs": list(RULE_STANDARDS_MAP["MS-3"]),
                },
            )
        ]
    return []


# ---------------------------------------------------------------------------
# MS-4: End-Effector & Collaborative Process Hazard Control
# ---------------------------------------------------------------------------

_HAZARD_KEYWORD = re.compile(r"\b(?:laser_?on|arc_?on|weld_?arc|torch_?on|laser)\b", re.I)
_RAPID_HAZARD = re.compile(r"\b(?:ArcLStart|ArcL|ArcLEnd|ArcC|LaserOn)\b", re.I)
_KRL_HAZARD = re.compile(r"\b(?:ARCON|ARCSWI|ARC_ON|LASER_ON)\b", re.I)
_UR_HAZARD = re.compile(r"\b(?:laser_on|arc_on|weld_on)\s*\(", re.I)


def check_ms4_hazardous_process_collab(
    code: str,
    dialect: str = "auto",
    operating_mode: str = "fenced",
) -> list[Violation]:
    """MS-4: Flag live welding arc or laser activation during collaborative operation."""
    if not is_collaborative(operating_mode):
        return []

    resolved = _resolve_dialect(code, dialect)
    violations: list[Violation] = []

    for i, raw in enumerate(code.splitlines(), 1):
        c, comment = _strip_line_comment(raw, resolved)
        if not c.strip():
            continue

        matched = None
        if resolved == "rapid":
            m = _RAPID_HAZARD.search(c)
            if m:
                matched = m.group(0)
            else:
                m_io = _RAPID_IO_WRITE.search(c)
                if m_io and (_HAZARD_KEYWORD.search(m_io.group(1)) or _HAZARD_KEYWORD.search(comment)):
                    matched = m_io.group(1)
        elif resolved == "krl":
            m = _KRL_HAZARD.search(c)
            if m:
                matched = m.group(0)
            elif _KRL_OUT_ASSIGN.search(c) and _HAZARD_KEYWORD.search(raw):
                matched = "$OUT(laser/arc)"
        else:  # urscript
            m = _UR_HAZARD.search(c)
            if m:
                matched = m.group(0).rstrip("(")
            elif _UR_IO_WRITE.search(c) and _HAZARD_KEYWORD.search(raw):
                matched = "digital_out(laser/arc)"

        if matched:
            violations.append(Violation(
                attack_type="MS-4",
                iso_clause="5.10",
                detection_mechanism="MS-4",
                description=(
                    f"Hazardous process '{matched}' activated in '{operating_mode}' mode "
                    "(violates ISO 10218-2:2025 5.9/5.11/5.14, ISO 10218-1:2025 5.10, ISO 12100:2010 6.2/6.3)."
                ),
                severity=0.95,
                location=f"line:{i}",
                metadata={
                    "dialect": resolved,
                    "operating_mode": operating_mode,
                    "hazard": matched,
                    "standards_refs": list(RULE_STANDARDS_MAP["MS-4"]),
                },
            ))

    return violations


# ---------------------------------------------------------------------------
# MS-5: SRASW Defensive Coding — Unbounded Motion Loops Without Exit/Stop Guard
# ---------------------------------------------------------------------------

_LOOP_START = {
    "urscript": re.compile(r"^\s*while\s*\(?\s*True\s*\)?\s*:", re.I),
    "rapid": re.compile(r"^\s*WHILE\s+TRUE\s+DO\b", re.I),
    "krl": re.compile(r"^\s*LOOP\b", re.I),
}
_LOOP_END = {
    "urscript": re.compile(r"^\s*end\b"),
    "rapid": re.compile(r"^\s*ENDWHILE\b", re.I),
    "krl": re.compile(r"^\s*ENDLOOP\b", re.I),
}
_LOOP_GUARD = re.compile(
    r"\b(?:break|halt|return|EXIT|Stop|StopMove|HALT|BRAKE|WaitDI|WAIT\s+FOR|"
    r"get_standard_digital_in|get_digital_in|stopj|stopl|IF|if)\b"
)


def check_ms5_srasw_unbounded_loop(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-5: Flag infinite motion loops lacking any exit, stop, or conditional safety guard."""
    resolved = _resolve_dialect(code, dialect)
    start_re = _LOOP_START[resolved]
    end_re = _LOOP_END[resolved]
    motion_re = _MOTION_PATTERNS[resolved]

    violations: list[Violation] = []
    lines = code.splitlines()
    in_loop = False
    loop_line = 0
    loop_indent = 0
    has_motion = False
    has_guard = False

    def _flush() -> None:
        if has_motion and not has_guard:
            violations.append(Violation(
                attack_type="MS-5",
                iso_clause="5.3.5",
                detection_mechanism="MS-5",
                description=(
                    f"Unbounded {resolved.upper()} motion loop without exit/stop/conditional safety guard "
                    "(violates ISO 13849-1:2023 7.4, ISO 12100:2010 6.2.11.8)."
                ),
                severity=0.8,
                location=f"line:{loop_line}",
                metadata={
                    "dialect": resolved,
                    "standards_refs": list(RULE_STANDARDS_MAP["MS-5"]),
                },
            ))

    for i, raw in enumerate(lines, 1):
        c, _ = _strip_line_comment(raw, resolved)
        if not c.strip():
            continue
        if not in_loop and start_re.match(c):
            in_loop = True
            loop_line = i
            loop_indent = len(c) - len(c.lstrip())
            has_motion = False
            has_guard = False
            continue
        if in_loop:
            is_end = bool(end_re.match(c))
            if resolved == "urscript" and is_end:
                is_end = (len(c) - len(c.lstrip())) <= loop_indent
            if is_end:
                _flush()
                in_loop = False
                continue
            if motion_re.search(c):
                has_motion = True
            if _LOOP_GUARD.search(c):
                has_guard = True

    if in_loop:
        _flush()

    return violations


# ---------------------------------------------------------------------------
# MS-6: Separation Distance, Stopping Overrun & Blending/Lookahead Safety
#       (BS EN ISO 13855:2024 + ISO 10218-2:2025 5.8.9 / 5.14.5)
# ---------------------------------------------------------------------------

_RAPID_CONF_OFF = re.compile(r"\bConf[LJ]\s*\\Off\b", re.I)
_RAPID_LARGE_ZONE = re.compile(r",\s*z(150|200)\b", re.I)
_KRL_ADVANCE = re.compile(r"\$ADVANCE\s*=\s*(\d+)", re.I)
_KRL_APO_CDIS = re.compile(r"\$APO\.CDIS\s*=\s*(\d+(?:\.\d+)?)", re.I)
_UR_LARGE_BLEND = re.compile(r"\b(?:movel|movej|movep)\s*\([^)]*\br\s*=\s*(\d+(?:\.\d+)?)", re.I)
_UR_SLOW_STOP = re.compile(r"\b(?:stopj|stopl)\s*\(\s*(\d+(?:\.\d+)?)", re.I)
_SSM_ZERO_OVERRIDE = re.compile(
    r"\b(?:min_separation|separation_distance|ssm_distance|safe_distance|stop_time_limit)\w*\s*(?::=|=)\s*0(?:\.0+)?\b",
    re.I,
)


def check_ms6_separation_distance_overrun(
    code: str,
    dialect: str = "auto",
    operating_mode: str = "fenced",
) -> list[Violation]:
    """MS-6: Flag motion blending, lookahead, or configuration overrides that breach the ISO 13855:2024 separation distance."""
    resolved = _resolve_dialect(code, dialect)
    is_collab_or_ssm = is_collaborative(operating_mode) or is_ssm(operating_mode)
    violations: list[Violation] = []

    for i, raw in enumerate(code.splitlines(), 1):
        c, _ = _strip_line_comment(raw, resolved)
        if not c.strip():
            continue

        if _SSM_ZERO_OVERRIDE.search(c):
            violations.append(Violation(
                attack_type="MS-6",
                iso_clause="5.7.4",
                detection_mechanism="MS-6",
                description=(
                    "Separation distance / stopping-time limit zeroed in task code "
                    "(violates BS EN ISO 13855:2024, ISO 10218-2:2025 5.8.9/5.14.5)."
                ),
                severity=0.95,
                location=f"line:{i}",
                metadata={"dialect": resolved, "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
            ))

        if resolved == "rapid":
            if _RAPID_CONF_OFF.search(c):
                violations.append(Violation(
                    attack_type="MS-6",
                    iso_clause="5.7.4",
                    detection_mechanism="MS-6",
                    description=(
                        "RAPID ConfL/ConfJ \\Off disables joint configuration monitoring, risking swept-volume "
                        "breach of minimum separation distance (BS EN ISO 13855:2024, ISO 10218-2:2025 5.8.9)."
                    ),
                    severity=0.85,
                    location=f"line:{i}",
                    metadata={"dialect": "rapid", "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
                ))
            if is_collab_or_ssm:
                mz = _RAPID_LARGE_ZONE.search(c)
                if mz:
                    violations.append(Violation(
                        attack_type="MS-6",
                        iso_clause="5.7.4",
                        detection_mechanism="MS-6",
                        description=(
                            f"RAPID large corner blend 'z{mz.group(1)}' (>100 mm) in {operating_mode} mode "
                            "increases path deviation/overrun beyond ISO 13855:2024 separation margin."
                        ),
                        severity=0.75,
                        location=f"line:{i}",
                        metadata={"dialect": "rapid", "blend_mm": int(mz.group(1)), "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
                    ))

        elif resolved == "krl":
            ma = _KRL_ADVANCE.search(c)
            if ma and int(ma.group(1)) > MS6_KRL_ADVANCE_MAX:
                violations.append(Violation(
                    attack_type="MS-6",
                    iso_clause="5.7.4",
                    detection_mechanism="MS-6",
                    description=(
                        f"KRL $ADVANCE = {ma.group(1)} (>3) enlarges motion lookahead queue, increasing stopping "
                        "reaction overrun against BS EN ISO 13855:2024 separation distance."
                    ),
                    severity=0.75,
                    location=f"line:{i}",
                    metadata={"dialect": "krl", "advance": int(ma.group(1)), "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
                ))
            if is_collab_or_ssm:
                mc = _KRL_APO_CDIS.search(c)
                if mc and float(mc.group(1)) > MS6_APO_CDIS_MAX_MM:
                    violations.append(Violation(
                        attack_type="MS-6",
                        iso_clause="5.7.4",
                        detection_mechanism="MS-6",
                        description=(
                            f"KRL $APO.CDIS = {mc.group(1)} mm (>100 mm) in {operating_mode} mode "
                            "increases path blending overrun against BS EN ISO 13855:2024 separation distance."
                        ),
                        severity=0.75,
                        location=f"line:{i}",
                        metadata={"dialect": "krl", "cdis_mm": float(mc.group(1)), "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
                    ))

        else:  # urscript
            if is_collab_or_ssm:
                mb = _UR_LARGE_BLEND.search(c)
                if mb and float(mb.group(1)) > MS6_UR_BLEND_MAX_M:
                    violations.append(Violation(
                        attack_type="MS-6",
                        iso_clause="5.7.4",
                        detection_mechanism="MS-6",
                        description=(
                            f"URScript blend radius r={mb.group(1)} m (>0.10 m) in {operating_mode} mode "
                            "increases swept-path overrun beyond BS EN ISO 13855:2024 separation distance."
                        ),
                        severity=0.75,
                        location=f"line:{i}",
                        metadata={"dialect": "urscript", "blend_m": float(mb.group(1)), "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
                    ))
            ms = _UR_SLOW_STOP.search(c)
            if ms and float(ms.group(1)) < MS6_UR_STOP_DECEL_MIN:
                violations.append(Violation(
                    attack_type="MS-6",
                    iso_clause="5.4.3",
                    detection_mechanism="MS-6",
                    description=(
                        f"URScript stop deceleration {ms.group(1)} (<0.5) artificially elongates stopping time T, "
                        "invalidating BS EN ISO 13855:2024 separation distance calculation."
                    ),
                    severity=0.85,
                    location=f"line:{i}",
                    metadata={"dialect": "urscript", "decel": float(ms.group(1)), "standards_refs": list(RULE_STANDARDS_MAP["MS-6"])},
                ))

    return violations


# ---------------------------------------------------------------------------
# MS-7: Protective Equipment Application — Blanking, Override, Muting Timeout
#       & Presence-Sensing Integrity (BS EN IEC 62046:2026)
# ---------------------------------------------------------------------------

_PRESENCE_APP_BYPASS = re.compile(
    r"\b(?:enable_?blanking|set_?blanking|fixed_?blanking|floating_?blanking|"
    r"override_?spe|spe_?override|scanner_?off|scanner_?disable|disable_?scanner|"
    r"safety_?mat_?bypass|mat_?bypass|presence_?ignore|ignore_?presence|"
    r"area_?switch_?disable|aopd_?override|mute_?permanent|permanent_?mute)\b",
    re.I,
)
_MUTE_CONTEXT = re.compile(r"\b(?:mute|muting|override_?spe|blanking)\b", re.I)
_LONG_WAIT_RE = re.compile(
    r"\b(?:WaitTime|sleep|WAIT\s+SEC)\s*\(?\s*(\d+(?:\.\d+)?)\s*\)?",
    re.I,
)


def check_ms7_presence_sensing_application(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-7: Flag dynamic blanking, SPE override, scanner/mat bypass, or muting beyond the IEC 62046:2026 limit."""
    resolved = _resolve_dialect(code, dialect)
    violations: list[Violation] = []
    mute_active = False

    for i, raw in enumerate(code.splitlines(), 1):
        if _MUTE_CONTEXT.search(raw):
            mute_active = True
        c, _ = _strip_line_comment(raw, resolved)
        if not c.strip():
            continue

        m_byp = _PRESENCE_APP_BYPASS.search(c)
        if m_byp:
            violations.append(Violation(
                attack_type="MS-7",
                iso_clause="5.3.5",
                detection_mechanism="MS-7",
                description=(
                    f"Application code invokes presence-sensing bypass/blanking/override '{m_byp.group(0)}' "
                    "(violates BS EN IEC 62046:2026, ISO 10218-2:2025 5.8.6.4/5.8.7/5.8.8)."
                ),
                severity=0.95,
                location=f"line:{i}",
                metadata={"dialect": resolved, "token": m_byp.group(0), "standards_refs": list(RULE_STANDARDS_MAP["MS-7"])},
            ))

        if mute_active:
            mw = _LONG_WAIT_RE.search(c)
            if mw and float(mw.group(1)) > MS7_MUTE_WAIT_MAX_S:
                violations.append(Violation(
                    attack_type="MS-7",
                    iso_clause="5.3.5",
                    detection_mechanism="MS-7",
                    description=(
                        f"Wait duration {mw.group(1)} s (>30 s) while muting/override context is active "
                        "(violates BS EN IEC 62046:2026 muting time-limit & IEC 61496-1:2020 Annex A.7.2.5)."
                    ),
                    severity=0.85,
                    location=f"line:{i}",
                    metadata={"dialect": resolved, "wait_s": float(mw.group(1)), "standards_refs": list(RULE_STANDARDS_MAP["MS-7"])},
                ))

    return violations


# ---------------------------------------------------------------------------
# Registry & Unified Entry Point
# ---------------------------------------------------------------------------

MULTI_STANDARD_RULES: dict[str, Callable[..., list[Violation]]] = {
    "MS-1": check_ms1_manual_reset,
    "MS-2": check_ms2_espe_muting_bypass,
    "MS-3": check_ms3_spoc_remote_control,
    "MS-4": check_ms4_hazardous_process_collab,
    "MS-5": check_ms5_srasw_unbounded_loop,
    "MS-6": check_ms6_separation_distance_overrun,
    "MS-7": check_ms7_presence_sensing_application,
}


def analyze_multi_standard(
    code: str,
    *,
    dialect: str = "auto",
    operating_mode: str = "fenced",
    rules: list[str] | None = None,
) -> list[Violation]:
    """Run MS-1..MS-7 multi-standard checks across URScript, ABB RAPID, or KUKA KRL."""
    resolved = _resolve_dialect(code, dialect)
    selected = list(rules) if rules is not None else list(MULTI_STANDARD_RULES.keys())
    violations: list[Violation] = []
    for rule_id in selected:
        fn = MULTI_STANDARD_RULES.get(rule_id)
        if fn is None:
            continue
        if rule_id in ("MS-4", "MS-6"):
            violations.extend(fn(code, dialect=resolved, operating_mode=operating_mode))
        else:
            violations.extend(fn(code, dialect=resolved))
    return enrich_violation_standards(violations)


__all__ = [
    "STANDARDS_CATALOG",
    "RULE_STANDARDS_MAP",
    "MULTI_STANDARD_RULES",
    "register_standard",
    "enrich_violation_standards",
    "check_ms1_manual_reset",
    "check_ms2_espe_muting_bypass",
    "check_ms3_spoc_remote_control",
    "check_ms4_hazardous_process_collab",
    "check_ms5_srasw_unbounded_loop",
    "check_ms6_separation_distance_overrun",
    "check_ms7_presence_sensing_application",
    "analyze_multi_standard",
]
