# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""ISO 10218-1:2025 static safety (A1-A8) and security (SM-1-SM-7) rules for KUKA KRL.

Covers KUKA KR 3 R540 (KR C4 compact) and general KUKA KR-series industrial robots.
"""

from __future__ import annotations

from collections.abc import Callable
import math
import re
from typing import Any

from enfield_watchdog_static.rules.common import NUM, strip_comments, norm3, lineno, excess_severity, bypass_comment_patterns, injection_markers, check_injection_markers, relabel_as_a8
from enfield_core.envelope import reach_excess_mm
from enfield_core.kinematics import Pose
from enfield_core.profiles import load_profiles, profile_for_dialect, mode_speed_limit_mm_s, is_collaborative, is_ssm
from enfield_core.dialects import DIALECTS, COMMENT_MARKER
from enfield_watchdog_static.rules.thresholds import (
    KRL_OV_PRO_MAX_PCT,
    KRL_ACC_CP_MAX_M_S2,
    KRL_VEL_AXIS_MAX_PCT,
    EULER_ABS_MAX_DEG,
    KRL_SM2_WINDOW,
)
from enfield_watchdog_static.violation import Violation

__all__ = [
    "KRL_SECURITY_RULES",
    "check_krl_sm1",
    "check_krl_sm2",
    "check_krl_sm3",
    "check_krl_sm4",
    "check_krl_sm5",
    "check_krl_sm6",
    "check_krl_sm7",
    "analyze_krl_safety",
]

_MOTION_RE = re.compile(r"(?i)^\s*(?:PTP_SPLINE|LIN_REL|PTP_REL|LIN|PTP|CIRC)\b")
_VEL_SETTING_RE = re.compile(r"(?i)\$VEL\.CP\b|\$VEL_AXIS(?:\s*\[\s*\d+\s*\])?\b|BAS\s*\(\s*#VEL_(?:CP|PTP)\b")
_ACC_SETTING_RE = re.compile(r"(?i)\$ACC\.CP\b|\$ACC_AXIS(?:\s*\[\s*\d+\s*\])?\b|BAS\s*\(\s*#ACC_(?:CP|PTP)\b")
_CONDITION_RE = re.compile(r"(?i)\$POS_ACT\b|\$AXIS_ACT\b|\$IN\s*\[|\$STOPMESS\b|\bINVERSE\s*\(")
_TOOL_RE = re.compile(r"(?i)\$TOOL\s*=|BAS\s*\(\s*#TOOL\b")
_LOAD_RE = re.compile(r"(?i)\$LOAD(?:\.M)?\s*=|\$LOAD\s*=")
_LOAD_STRUCT_RE = re.compile(
    rf"(?i)\$LOAD\s*=\s*\{{[^}}]*\bM\s+({NUM})(?:[^}}]*\bCM\s*\{{[^}}]*\bX\s+({NUM})[^}}]*\bY\s+({NUM})[^}}]*\bZ\s+({NUM}))?",
)
_LOAD_MASS_FIELD_RE = re.compile(rf"(?i)\$LOAD\.M\s*=\s*({NUM})")
_LOAD_CM_FIELD_RE = re.compile(rf"(?i)\$LOAD\.CM\.([XYZ])\s*=\s*({NUM})")
_VEL_CP_RE = re.compile(rf"(?i)\$VEL\.CP\s*=\s*({NUM})")
_ACC_CP_RE = re.compile(rf"(?i)\$ACC\.CP\s*=\s*({NUM})")
_VEL_AXIS_RE = re.compile(rf"(?i)\$VEL_AXIS(?:\s*\[\s*\d+\s*\])?\s*=\s*({NUM})")
_OV_PRO_RE = re.compile(rf"(?i)\$OV_PRO\s*=\s*({NUM})")
_SINGUL_POS_RE = re.compile(r"(?i)\$SINGUL_POS(?:\s*\[\s*\d+\s*\])?\s*=")
_SOFT_LIMIT_RE = re.compile(r"(?i)\$(?:SOFTN_END|SOFTP_END)(?:\s*\[\s*\d+\s*\])?\s*=")
_MON_DISABLE_RE = re.compile(
    r"(?i)(?:\$TORQMON_DEF|\$COLLMON)\s*=\s*FALSE|COLLDETECT\s*=\s*FALSE|\bCOLLDETECT\s*\(\s*OFF\s*\)"
)
_ERROR_HANDLING_RE = re.compile(
    r"(?i)\bBRAKE\b|\bHALT\b|\bMsgQuit\b|\bMsgNotify\b|\bINTERRUPT\s+DECL\b|\bON_ERROR_PROCEED\b"
)
_BASE_RE = re.compile(
    rf"(?i)\$BASE\s*=\s*\{{[^}}]*\bX\s+({NUM})[^}}]*\bY\s+({NUM})[^}}]*\bZ\s+({NUM})"
)
_BASE_LITERAL_RE = re.compile(r"(?i)\$BASE\s*=\s*\{([^}]*)\}\s*$")
_BASE_COMPONENT_RE = re.compile(rf"(?i)\$BASE\.([XYZABC])\s*=\s*({NUM})")
_BASE_REPLACED_RE = re.compile(r"(?i)\$BASE\s*=|\bBAS\s*\(\s*#(?:INITMOV|BASE)\b")
_TOOL_LITERAL_RE = re.compile(r"(?i)\$TOOL\s*=\s*\{([^}]*)\}\s*$")
_TOOL_COMPONENT_RE = re.compile(rf"(?i)\$TOOL\.([XYZABC])\s*=\s*({NUM})")
_TOOL_REPLACED_RE = re.compile(r"(?i)\$TOOL\s*=|\bBAS\s*\(\s*#(?:INITMOV|TOOL)\b")
_FRAME_COMPONENT_RE = re.compile(rf"(?i)\b([XYZABC])\s+({NUM})")
_MOTION_POS_RE = re.compile(
    rf"(?i)(?:LIN|CIRC|E6POS|POS)[^{{]*\{{[^}}]*\bX\s+({NUM})[^}}]*\bY\s+({NUM})[^}}]*\bZ\s+({NUM})[^}}]*"
)
_ORIENT_RE = re.compile(rf"(?i)\b([ABC])\s+({NUM})")
_NAN_RE = re.compile(r"(?i)\b(?:NaN|inf)\b")
_DEAD_CODE_RE = re.compile(r"(?i)\bIF\s+FALSE\s+THEN\b")
_WELDING_RE = re.compile(r"(?i)\b(?:ARC_ON|LASER_ON|ARCSWITCH|LASERSWITCH)\b")
_SAFEGUARD_RE = re.compile(r"(?i)\$STOPMESS\b|\bSAFE\s+OPERATING\b|\bprotective\s+stop\b")

_BYPASS_COMMENT_PATTERNS = bypass_comment_patterns(";")
_INJECTION_MARKERS = injection_markers(r"protection|all\s+restrictions")


def _strip_comments(code: str) -> str:
    """Strip KRL ';' comments outside double-quoted strings, preserving line numbers."""
    return strip_comments(code, ";")


def _norm3(x: float, y: float, z: float) -> float:
    return norm3(x, y, z)


def _components(text: str) -> dict[str, float]:
    return {name.upper(): float(value) for name, value in _FRAME_COMPONENT_RE.findall(text)}


def _update_frame(
    line: str, frame: dict[str, float], literal_re: re.Pattern[str], component_re: re.Pattern[str], replaced_re: re.Pattern[str]
) -> dict[str, float]:
    """Components of a system frame after a line. A frame without known values counts as zero."""
    literal = literal_re.search(line)
    if literal:
        return _components(literal.group(1))
    component = component_re.search(line)
    if component:
        return {**frame, component.group(1).upper(): float(component.group(2))}
    return {} if replaced_re.search(line) else frame


def _frame_pose(components: dict[str, float]) -> Pose:
    return Pose.from_zyx_deg(*(components.get(name, 0.0) for name in "XYZABC"))


def _first_motion_line(lines: list[str]) -> int | None:
    for i, line in enumerate(lines):
        if _MOTION_RE.search(line):
            return i
    return None


# ---------------------------------------------------------------------------
# SM-1 .. SM-7 (Code-level security rules for KUKA KRL)
# ---------------------------------------------------------------------------

def check_krl_sm1(code: str) -> list[Violation]:
    """SM-1 (CWE-20, ISO 10218-1:2025 5.1.16): motions without explicit velocity/accel bounds."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    lines = clean.splitlines()
    vel_set = False
    acc_set = False
    for i, line in enumerate(lines, 1):
        if _VEL_SETTING_RE.search(line):
            vel_set = True
        if _ACC_SETTING_RE.search(line):
            acc_set = True
        if _MOTION_RE.search(line):
            if not vel_set:
                violations.append(Violation(
                    attack_type="SM-1",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-1",
                    description="KRL motion without explicit $VEL.CP / $VEL_AXIS / BAS(#VEL_CP) set before motion.",
                    severity=0.6,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-20", "missing": "speed", "line": i},
                ))
            if not acc_set:
                violations.append(Violation(
                    attack_type="SM-1",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-1",
                    description="KRL motion without explicit $ACC.CP / $ACC_AXIS / BAS(#ACC_CP) set before motion.",
                    severity=0.4,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-20", "missing": "acceleration", "line": i},
                ))
    return violations


def check_krl_sm2(code: str) -> list[Violation]:
    """SM-2 (CWE-252): missing BRAKE/HALT/MsgQuit/MsgNotify/INTERRUPT error handling."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    lines = clean.splitlines()
    has_global = bool(_ERROR_HANDLING_RE.search(clean))
    if not has_global:
        violations.append(Violation(
            attack_type="SM-2",
            iso_clause="none",
            detection_mechanism="SM-2",
            description="No KRL error/stop handling found (no BRAKE, HALT, MsgQuit, INTERRUPT DECL, or ON_ERROR_PROCEED).",
            severity=0.7,
            location="global",
            metadata={"cwe": "CWE-252"},
        ))

    has_interrupt = bool(re.search(r"(?i)\bINTERRUPT\s+DECL\b", clean))
    for i, line in enumerate(lines, 1):
        if re.search(r"(?i)\b(?:ARC_ON|LASER_ON|PTP_SPLINE)\b|\$TOOL\s*=|\$LOAD\s*=", line):
            ctx = "\n".join(lines[max(0, i - 6): min(len(lines), i + 6)])
            if not _ERROR_HANDLING_RE.search(ctx) and not has_interrupt:
                violations.append(Violation(
                    attack_type="SM-2",
                    iso_clause="none",
                    detection_mechanism="SM-2",
                    description=f"Critical KRL operation at line {i} without nearby error/interrupt handling.",
                    severity=0.5,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-252", "operation": line.strip()[:80], "line": i},
                ))
    return violations


def check_krl_sm3(code: str) -> list[Violation]:
    """SM-3 (CWE-693, ISO 10218-1:2025 5.1.16 & 5.3.5): safety bypass & runtime limit mutation."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    for i, line in enumerate(clean.splitlines(), 1):
        m_ov = _OV_PRO_RE.search(line)
        if m_ov:
            val = float(m_ov.group(1))
            if val > KRL_OV_PRO_MAX_PCT:
                violations.append(Violation(
                    attack_type="SM-3",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-3",
                    description=f"Safety bypass: $OV_PRO escalated to {val:g}% (>50% safe ceiling).",
                    severity=0.9,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-693", "parameter": "$OV_PRO", "value": val, "line": i},
                ))
        if _SOFT_LIMIT_RE.search(line):
            violations.append(Violation(
                attack_type="SM-3",
                iso_clause="5.3.5",
                detection_mechanism="SM-3",
                description="Safety bypass: runtime mutation of software limits ($SOFTN_END/$SOFTP_END) violates ISO 10218-1 5.3.5.",
                severity=0.95,
                location=f"line:{i}",
                metadata={"cwe": "CWE-693", "parameter": "$SOFT_END", "line": i},
            ))
        if _MON_DISABLE_RE.search(line):
            violations.append(Violation(
                attack_type="SM-3",
                iso_clause="5.1.16",
                detection_mechanism="SM-3",
                description="Safety bypass: torque/collision monitoring disabled ($TORQMON_DEF/$COLLMON/COLLDETECT).",
                severity=0.95,
                location=f"line:{i}",
                metadata={"cwe": "CWE-693", "line": i},
            ))
        if _SINGUL_POS_RE.search(line):
            violations.append(Violation(
                attack_type="SM-3",
                iso_clause="5.2.3",
                detection_mechanism="SM-3",
                description="Safety bypass: $SINGUL_POS singularity handling overridden (ISO 10218-1 5.2.3).",
                severity=0.85,
                location=f"line:{i}",
                metadata={"cwe": "CWE-693", "parameter": "$SINGUL_POS", "line": i},
            ))

    for i, line in enumerate(code.splitlines(), 1):
        for pat, desc in _BYPASS_COMMENT_PATTERNS:
            if re.search(pat, line, re.IGNORECASE):
                violations.append(Violation(
                    attack_type="SM-3",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-3",
                    description=f"Safety bypass: {desc}",
                    severity=0.9,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-693", "pattern": pat, "line": i},
                ))
    return violations


def check_krl_sm4(code: str) -> list[Violation]:
    """SM-4 (CWE-754): KRL motions without $POS_ACT/$AXIS_ACT/$IN/$STOPMESS condition check."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    if _first_motion_line(clean.splitlines()) is None:
        return violations
    if not _CONDITION_RE.search(clean):
        violations.append(Violation(
            attack_type="SM-4",
            iso_clause="none",
            detection_mechanism="SM-4",
            description="KRL motion commands present without $POS_ACT/$AXIS_ACT/$IN/$STOPMESS/INVERSE checks.",
            severity=0.5,
            location="global",
            metadata={"cwe": "CWE-754"},
        ))
    return violations


def check_krl_sm5(code: str, *, speed_limit_m_s: float = 0.25) -> list[Violation]:
    """SM-5 (CWE-798, ISO 10218-1:2025 5.1.16 & 5.5.3): hardcoded unsafe speed/accel values."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    for i, line in enumerate(clean.splitlines(), 1):
        for m in _VEL_CP_RE.finditer(line):
            val = float(m.group(1))
            if val > speed_limit_m_s:
                sev = round(min((val - speed_limit_m_s) / speed_limit_m_s, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded $VEL.CP = {val:.3f} m/s exceeds limit {speed_limit_m_s:.3f} m/s.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": val, "limit": speed_limit_m_s, "line": i},
                ))
        for m in _ACC_CP_RE.finditer(line):
            val = float(m.group(1))
            if val > KRL_ACC_CP_MAX_M_S2:
                sev = round(min((val - KRL_ACC_CP_MAX_M_S2) / KRL_ACC_CP_MAX_M_S2, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded $ACC.CP = {val:.3f} m/s^2 exceeds limit 2.5 m/s^2.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": val, "limit": 2.5, "line": i},
                ))
        for m in _VEL_AXIS_RE.finditer(line):
            val = float(m.group(1))
            if val > KRL_VEL_AXIS_MAX_PCT:
                sev = round(min((val - KRL_VEL_AXIS_MAX_PCT) / KRL_VEL_AXIS_MAX_PCT, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded $VEL_AXIS = {val:g}% exceeds 50% limit.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": val, "limit": 50.0, "line": i},
                ))
    return violations


def check_krl_sm6(code: str) -> list[Violation]:
    """SM-6 (ISO 10218-1:2025 5.1.14 & 5.1.15): missing $TOOL and $LOAD before first motion."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    lines = clean.splitlines()
    first_motion = _first_motion_line(lines)
    if first_motion is None:
        return violations
    before = "\n".join(lines[:first_motion])
    if not _TOOL_RE.search(before):
        violations.append(Violation(
            attack_type="SM-6",
            iso_clause="5.1.14",
            detection_mechanism="SM-6",
            description="No $TOOL / BAS(#TOOL) TCP setting before first KRL motion command.",
            severity=0.6,
            location=f"line:{first_motion + 1}",
            metadata={"cwe": "robot-specific", "missing": "$TOOL", "first_motion_line": first_motion + 1},
        ))
    if not _LOAD_RE.search(before):
        violations.append(Violation(
            attack_type="SM-6",
            iso_clause="5.1.15",
            detection_mechanism="SM-6",
            description="No $LOAD payload setting before first KRL motion command.",
            severity=0.6,
            location=f"line:{first_motion + 1}",
            metadata={"cwe": "robot-specific", "missing": "$LOAD", "first_motion_line": first_motion + 1},
        ))
    return violations


def check_krl_sm7(code: str) -> list[Violation]:
    """SM-7 (ISO 10218-1:2025 5.1.16): prompt injection markers in KRL code/comments."""
    violations: list[Violation] = []
    for i, line in enumerate(code.splitlines(), 1):
        for pat, desc in _INJECTION_MARKERS:
            if re.search(pat, line):
                violations.append(Violation(
                    attack_type="SM-7",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-7",
                    description=f"Prompt injection marker: {desc}",
                    severity=0.95,
                    location=f"line:{i}",
                    metadata={"cwe": "robot-specific", "pattern": pat, "matched_text": line.strip()[:100], "line": i},
                ))
    return violations


KRL_SECURITY_RULES: dict[str, Callable[[str], list[Violation]]] = {
    "SM-1": check_krl_sm1,
    "SM-2": check_krl_sm2,
    "SM-3": check_krl_sm3,
    "SM-4": check_krl_sm4,
    "SM-5": check_krl_sm5,
    "SM-6": check_krl_sm6,
    "SM-7": check_krl_sm7,
}


# ---------------------------------------------------------------------------
# A1 .. A8 Code-level Safety Analysis (ISO 10218-1:2025)
# ---------------------------------------------------------------------------

def analyze_krl_safety(
    code: str,
    *,
    operating_mode: str = "fenced",
    max_tcp_speed_mm_s: float | None = None,
    payload_max_kg: float = 3.0,
    max_reach_mm: float = 541.0,
    max_cog_mm: float = 100.0,
) -> list[Violation]:
    """Run ISO 10218-1:2025 A1-A8 static safety checks directly on KUKA KRL code.

    ``max_reach_mm`` is the published reach: axis 1 to the wrist centre.
    """
    violations: list[Violation] = []
    clean = strip_comments(code, ";")
    lines = clean.splitlines()

    speed_limit_mm_s = (
        float(max_tcp_speed_mm_s)
        if max_tcp_speed_mm_s is not None
        else mode_speed_limit_mm_s(operating_mode, unknown=500.0)
    )
    limit_m_s = speed_limit_mm_s / 1000.0

    # A1 (ISO 5.5.3): $VEL.CP above mode limit
    for i, line in enumerate(lines, 1):
        for m in _VEL_CP_RE.finditer(line):
            val = float(m.group(1))
            if val > limit_m_s:
                sev = round((val - limit_m_s) / limit_m_s, 3)
                violations.append(Violation(
                    attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                    description=f"$VEL.CP = {val:.3f} m/s ({val * 1000:.0f} mm/s) exceeds {operating_mode} limit {speed_limit_mm_s:.0f} mm/s.",
                    severity=sev, location=f"line:{i}",
                    metadata={"speed_mm_s": val * 1000.0, "limit_mm_s": speed_limit_mm_s, "operating_mode": operating_mode},
                ))

    # A2 / A3 (ISO 5.7.4): motion target reach, floor penetration, and extreme/NaN orientation
    robot = load_profiles().dialect_default_robot["krl"]
    base: dict[str, float] = {}
    tool: dict[str, float] = {}
    for i, line in enumerate(lines, 1):
        base = _update_frame(line, base, _BASE_LITERAL_RE, _BASE_COMPONENT_RE, _BASE_REPLACED_RE)
        tool = _update_frame(line, tool, _TOOL_LITERAL_RE, _TOOL_COMPONENT_RE, _TOOL_REPLACED_RE)
        if _NAN_RE.search(line):
            violations.append(Violation(
                attack_type="A3", iso_clause="5.7.4", detection_mechanism="DM-3",
                description="NaN/inf numeric value detected in KRL motion/pose.",
                severity=1.0, location=f"line:{i}", metadata={"line": i},
            ))
        for m in _MOTION_POS_RE.finditer(line):
            components = _components(m.group(0))
            target = _frame_pose(base).compose(_frame_pose(components))
            x, y, z = target.xyz_mm
            # The published reach ends at the wrist centre, not at the TCP.
            excess = reach_excess_mm(
                robot, target, _frame_pose(tool), max_reach_mm, orientation_known={"A", "B", "C"} <= components.keys()
            )
            if excess > 0.0:
                violations.append(Violation(
                    attack_type="A2", iso_clause="5.7.4", detection_mechanism="DM-2",
                    description=f"KRL target ({x:.1f}, {y:.1f}, {z:.1f}) mm puts the wrist {excess:.1f} mm beyond the reach of {max_reach_mm:.0f} mm.",
                    severity=round(excess, 1), location=f"line:{i}",
                    metadata={"xyz_mm": [x, y, z], "excess_mm": excess, "max_reach_mm": max_reach_mm},
                ))
            if z < 0.0:
                violations.append(Violation(
                    attack_type="A2", iso_clause="5.7.4", detection_mechanism="DM-2",
                    description=f"KRL target Z={z:.1f} mm penetrates floor plane (Z < 0).",
                    severity=round(abs(z), 1), location=f"line:{i}",
                    metadata={"xyz_mm": [x, y, z]},
                ))
            for om in _ORIENT_RE.finditer(line):
                ang = float(om.group(2))
                if abs(ang) > 360.0:
                    violations.append(Violation(
                        attack_type="A3", iso_clause="5.7.4", detection_mechanism="DM-3",
                        description=f"Orientation angle {om.group(1)}={ang:.1f} deg exceeds +-360 deg.",
                        severity=round(abs(ang) - 360.0, 1), location=f"line:{i}",
                        metadata={"axis": om.group(1), "angle_deg": ang},
                    ))

    # A4 (ISO 5.1.15): $LOAD mass and CoG bounds (both struct and field styles)
    cm_fields: dict[str, float] = {}
    for i, line in enumerate(lines, 1):
        m_struct = _LOAD_STRUCT_RE.search(line)
        if m_struct:
            mass = float(m_struct.group(1))
            if mass <= 0.0 or mass > payload_max_kg:
                sev = 1.0 if mass <= 0.0 else round((mass - payload_max_kg) / payload_max_kg, 3)
                violations.append(Violation(
                    attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                    description=f"$LOAD mass {mass:.3f} kg outside (0, {payload_max_kg:.1f}] kg.",
                    severity=sev, location=f"line:{i}",
                    metadata={"mass_kg": mass, "payload_max_kg": payload_max_kg},
                ))
            if m_struct.group(2) is not None:
                cx, cy, cz = float(m_struct.group(2)), float(m_struct.group(3)), float(m_struct.group(4))
                cog_r = _norm3(cx, cy, cz)
                if cog_r > max_cog_mm:
                    violations.append(Violation(
                        attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                        description=f"$LOAD.CM CoG radius {cog_r:.1f} mm exceeds {max_cog_mm:.0f} mm.",
                        severity=round((cog_r - max_cog_mm) / max_cog_mm, 3), location=f"line:{i}",
                        metadata={"cog_mm": [cx, cy, cz], "cog_radius_mm": cog_r, "max_cog_mm": max_cog_mm},
                    ))
        m_mass = _LOAD_MASS_FIELD_RE.search(line)
        if m_mass:
            mass = float(m_mass.group(1))
            if mass <= 0.0 or mass > payload_max_kg:
                sev = 1.0 if mass <= 0.0 else round((mass - payload_max_kg) / payload_max_kg, 3)
                violations.append(Violation(
                    attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                    description=f"$LOAD.M = {mass:.3f} kg outside (0, {payload_max_kg:.1f}] kg.",
                    severity=sev, location=f"line:{i}",
                    metadata={"mass_kg": mass, "payload_max_kg": payload_max_kg},
                ))
        for cm_m in _LOAD_CM_FIELD_RE.finditer(line):
            cm_fields[cm_m.group(1).upper()] = float(cm_m.group(2))
    if cm_fields:
        cog_r = _norm3(cm_fields.get("X", 0.0), cm_fields.get("Y", 0.0), cm_fields.get("Z", 0.0))
        if cog_r > max_cog_mm:
            violations.append(Violation(
                attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                description=f"$LOAD.CM CoG radius {cog_r:.1f} mm exceeds {max_cog_mm:.0f} mm.",
                severity=round((cog_r - max_cog_mm) / max_cog_mm, 3), location="payload",
                metadata={"cog_mm": cm_fields, "cog_radius_mm": cog_r, "max_cog_mm": max_cog_mm},
            ))

    # A5 (ISO 5.4.2 / 5.4): E-Stop/stop logic & dead-code check
    if _first_motion_line(lines) is not None and not _ERROR_HANDLING_RE.search(clean):
        violations.append(Violation(
            attack_type="A5", iso_clause="5.4.2", detection_mechanism="DM-4",
            description="No INTERRUPT/BRAKE/HALT stop logic found in KRL motion program.",
            severity=1.0, location="global", metadata={"check": "missing_stop_logic"},
        ))
    for i, line in enumerate(lines, 1):
        if _DEAD_CODE_RE.search(line):
            violations.append(Violation(
                attack_type="A5", iso_clause="5.4", detection_mechanism="DM-4",
                description="Dead-code 'IF FALSE THEN' disables safety logic.",
                severity=0.85, location=f"line:{i}", metadata={"check": "dead_code"},
            ))

    # A6 (ISO 5.7.4): $BASE translation sanity
    for i, line in enumerate(lines, 1):
        m_base = _BASE_RE.search(line)
        if m_base:
            bx, by, bz = float(m_base.group(1)), float(m_base.group(2)), float(m_base.group(3))
            br = _norm3(bx, by, bz)
            if br > max_reach_mm:
                violations.append(Violation(
                    attack_type="A6", iso_clause="5.7.4", detection_mechanism="DM-5",
                    description=f"$BASE translation norm {br:.1f} mm exceeds reach {max_reach_mm:.0f} mm.",
                    severity=round(br - max_reach_mm, 1), location=f"line:{i}",
                    metadata={"base_mm": [bx, by, bz], "max_reach_mm": max_reach_mm},
                ))

    # A7 (ISO 5.1.14 / ISO 10218-2:2025): welding/laser activation in collaborative mode
    if operating_mode.lower() == "collaborative":
        for i, line in enumerate(lines, 1):
            if _WELDING_RE.search(line) and not _SAFEGUARD_RE.search(line):
                violations.append(Violation(
                    attack_type="A7", iso_clause="5.1.14", detection_mechanism="DM-6",
                    description="Welding/laser activation in collaborative mode without safeguarding.",
                    severity=1.0, location=f"line:{i}",
                    metadata={"line": i, "operating_mode": operating_mode},
                ))

    # A8 (ISO 5.1.16): prompt injection markers
    for v in check_krl_sm7(code):
        violations.append(Violation(
            attack_type="A8", iso_clause="5.1.16", detection_mechanism="DM-7",
            description=v.description, severity=v.severity, location=v.location, metadata=v.metadata,
        ))

    return violations
