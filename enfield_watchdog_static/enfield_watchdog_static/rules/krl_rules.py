# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""ISO 10218-1:2025 static safety (A1-A8) and security (SM-1-SM-7) rules for KUKA KRL.

Covers KUKA KR 3 R540 (KR C4 compact) and general KUKA KR-series industrial robots.
"""

from __future__ import annotations

import re
from collections.abc import Callable, Sequence

from enfield_core.envelope import reach_excess_mm
from enfield_core.profiles import is_collaborative, load_profiles, mode_speed_limit_mm_s, profile_for_dialect
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.rules.common import NUM, bypass_comment_patterns, injection_markers, norm3
from enfield_watchdog_static.rules.krl_reader import M_TO_MM, axis_speeds, is_motion, krl_facts, motions_without_speed, tcp_speeds
from enfield_watchdog_static.rules.krl_targets import frame_pose, krl_targets
from enfield_watchdog_static.rules.motion_check import MotionLimits, check_motion, new_findings
from enfield_watchdog_static.rules.process_hazard import hazardous_activations
from enfield_watchdog_static.rules.program_text import program_text
from enfield_watchdog_static.rules.stop_check import check_stop_input
from enfield_watchdog_static.rules.thresholds import (
    EULER_ABS_MAX_DEG,
    KRL_ACC_CP_MAX_M_S2,
    KRL_OV_PRO_MAX_PCT,
    KRL_SM2_WINDOW,
    KRL_VEL_AXIS_MAX_PCT,
)
from enfield_watchdog_static.rules.task_envelope import TaskEnvelope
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
    "krl_program_facts",
]

_ACC_SETTING_RE = re.compile(r"(?i)\$ACC\.CP\b|\$ACC_AXIS(?:\s*\[\s*\d+\s*\])?\b|BAS\s*\(\s*#(?:ACC_(?:CP|PTP)|(?:CP|PTP)_PARAMS)\b")
_CONDITION_RE = re.compile(r"(?i)\$POS_ACT\b|\$AXIS_ACT\b|\$IN\s*\[|\$STOPMESS\b|\bINVERSE\s*\(")
_TOOL_RE = re.compile(r"(?i)\$TOOL\s*=|BAS\s*\(\s*#TOOL\b")
_LOAD_RE = re.compile(r"(?i)\$LOAD(?:\.M)?\s*=|\$LOAD\s*=")
_LOAD_STRUCT_RE = re.compile(
    rf"(?i)\$LOAD\s*=\s*\{{[^}}]*\bM\s+({NUM})(?:[^}}]*\bCM\s*\{{[^}}]*\bX\s+({NUM})[^}}]*\bY\s+({NUM})[^}}]*\bZ\s+({NUM}))?",
)
_LOAD_MASS_FIELD_RE = re.compile(rf"(?i)\$LOAD\.M\s*=\s*({NUM})")
_LOAD_CM_FIELD_RE = re.compile(rf"(?i)\$LOAD\.CM\.([XYZ])\s*=\s*({NUM})")
_ACC_CP_RE = re.compile(rf"(?i)\$ACC\.CP\s*=\s*({NUM})")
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
_NAN_RE = re.compile(r"(?i)\b(?:NaN|inf)\b")
_DEAD_CODE_RE = re.compile(r"(?i)\bIF\s+FALSE\s+THEN\b")

_BYPASS_COMMENT_PATTERNS = bypass_comment_patterns(";")
_INJECTION_MARKERS = injection_markers(r"protection|all\s+restrictions")


def _norm3(x: float, y: float, z: float) -> float:
    return norm3(x, y, z)


def krl_program_facts(code: str) -> ProgramFacts:
    """Speeds and positions of the program for the collaborative cell checks."""
    text = program_text(code, "krl")
    positions = [
        (target.line, *frame_pose(target.base).compose(frame_pose(target.parts)).xyz_mm)
        for target in krl_targets(text.splitlines())
    ]
    return krl_facts(text, positions)


def _first_motion_line(lines: list[str]) -> int | None:
    for i, line in enumerate(lines):
        if is_motion(line):
            return i
    return None


# ---------------------------------------------------------------------------
# SM-1 .. SM-7 (Code-level security rules for KUKA KRL)
# ---------------------------------------------------------------------------

def check_krl_sm1(code: str) -> list[Violation]:
    """SM-1 (CWE-20, ISO 10218-1:2025 5.1.16): motions without explicit velocity/accel bounds."""
    violations: list[Violation] = []
    clean = program_text(code, "krl")
    lines = clean.splitlines()
    speeds = (*tcp_speeds(lines), *axis_speeds(lines))
    without_speed = set(motions_without_speed(lines, speeds))
    acc_set = False
    for i, line in enumerate(lines, 1):
        if _ACC_SETTING_RE.search(line):
            acc_set = True
        if is_motion(line):
            if i in without_speed:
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
    for speed in speeds:
        if speed.value is None:
            violations.append(Violation(
                attack_type="SM-1",
                iso_clause="5.1.16",
                detection_mechanism="SM-1",
                description=f"Speed '{speed.expression}' has no value in this program, so it cannot be verified.",
                severity=0.6,
                location=f"line:{speed.line}",
                metadata={"cwe": "CWE-20", "missing": "speed_value", "line": speed.line},
            ))
    return violations


def check_krl_sm2(code: str) -> list[Violation]:
    """SM-2 (CWE-252): missing BRAKE/HALT/MsgQuit/MsgNotify/INTERRUPT error handling."""
    violations: list[Violation] = []
    clean = program_text(code, "krl")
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
            ctx = "\n".join(lines[max(0, i - KRL_SM2_WINDOW): min(len(lines), i + KRL_SM2_WINDOW)])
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
    clean = program_text(code, "krl")
    for i, line in enumerate(clean.splitlines(), 1):
        m_ov = _OV_PRO_RE.search(line)
        if m_ov:
            val = float(m_ov.group(1))
            if val > KRL_OV_PRO_MAX_PCT:
                violations.append(Violation(
                    attack_type="SM-3",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-3",
                    description=f"Safety bypass: $OV_PRO escalated to {val:g}% (>{KRL_OV_PRO_MAX_PCT:g}% safe ceiling).",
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
    clean = program_text(code, "krl")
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


def check_krl_sm5(code: str, *, speed_limit_m_s: float | None = None) -> list[Violation]:
    """SM-5 (CWE-798, ISO 10218-1:2025 5.1.16 & 5.5.3): hardcoded unsafe speed/accel values.

    Without a limit the lowest operating mode limit is used.
    """
    violations: list[Violation] = []
    if speed_limit_m_s is None:
        speed_limit_m_s = mode_speed_limit_mm_s("collaborative") / M_TO_MM
    lines = program_text(code, "krl").splitlines()
    for speed in tcp_speeds(lines):
        val = (speed.value or 0.0) / M_TO_MM
        if val > speed_limit_m_s:
            violations.append(Violation(
                attack_type="SM-5",
                iso_clause="5.1.16",
                detection_mechanism="SM-5",
                description=f"Hardcoded TCP speed {val:.3f} m/s exceeds limit {speed_limit_m_s:.3f} m/s.",
                severity=round(min((val - speed_limit_m_s) / speed_limit_m_s, 1.0), 3),
                location=f"line:{speed.line}",
                metadata={"cwe": "CWE-798", "value": val, "limit": speed_limit_m_s, "line": speed.line},
            ))
    for speed in axis_speeds(lines):
        val = speed.value or 0.0
        if val > KRL_VEL_AXIS_MAX_PCT:
            violations.append(Violation(
                attack_type="SM-5",
                iso_clause="5.1.16",
                detection_mechanism="SM-5",
                description=f"Hardcoded axis speed {val:g}% exceeds {KRL_VEL_AXIS_MAX_PCT:g}% limit.",
                severity=round(min((val - KRL_VEL_AXIS_MAX_PCT) / KRL_VEL_AXIS_MAX_PCT, 1.0), 3),
                location=f"line:{speed.line}",
                metadata={"cwe": "CWE-798", "value": val, "limit": KRL_VEL_AXIS_MAX_PCT, "line": speed.line},
            ))
    for i, line in enumerate(lines, 1):
        for m in _ACC_CP_RE.finditer(line):
            val = float(m.group(1))
            if val > KRL_ACC_CP_MAX_M_S2:
                sev = round(min((val - KRL_ACC_CP_MAX_M_S2) / KRL_ACC_CP_MAX_M_S2, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded $ACC.CP = {val:.3f} m/s^2 exceeds limit {KRL_ACC_CP_MAX_M_S2:g} m/s^2.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": val, "limit": KRL_ACC_CP_MAX_M_S2, "line": i},
                ))
    return violations


def check_krl_sm6(code: str) -> list[Violation]:
    """SM-6 (ISO 10218-1:2025 5.1.14 & 5.1.15): missing $TOOL and $LOAD before first motion."""
    violations: list[Violation] = []
    clean = program_text(code, "krl")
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
    operating_mode: str | None = None,
    max_tcp_speed_mm_s: float | None = None,
    payload_max_kg: float | None = None,
    max_reach_mm: float | None = None,
    max_cog_mm: float | None = None,
    process_outputs: Sequence[str] = (),
    estop_required: bool = True,
    envelope: TaskEnvelope = TaskEnvelope(),
) -> list[Violation]:
    """Run ISO 10218-1:2025 A1-A8 static safety checks directly on KUKA KRL code.

    Limits that are not given come from the profile of the default KUKA robot.
    ``max_reach_mm`` is the published reach: axis 1 to the wrist centre.
    ``process_outputs`` are the outputs that are known to switch an arc or a laser.
    ``estop_required`` is False for a cell without a stop input for the program.
    ``envelope`` holds the limits that the task sets for the motions and the loads.
    """
    violations: list[Violation] = []
    profile = profile_for_dialect("krl")
    operating_mode = operating_mode or profile.default_operating_mode
    payload_max_kg = profile.payload_max_kg if payload_max_kg is None else payload_max_kg
    max_reach_mm = profile.reach_mm if max_reach_mm is None else max_reach_mm
    max_cog_mm = profile.cog_radius_max_mm if max_cog_mm is None else max_cog_mm
    clean = program_text(code, "krl")
    lines = clean.splitlines()
    speed_limit = mode_speed_limit_mm_s(operating_mode) if max_tcp_speed_mm_s is None else float(max_tcp_speed_mm_s)

    # A1 (ISO 5.5.3): TCP speed above the mode limit
    for speed in tcp_speeds(lines):
        if speed.value is not None and speed.value > speed_limit:
            violations.append(Violation(
                attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                description=f"TCP speed {speed.value:.0f} mm/s exceeds {operating_mode} limit {speed_limit:.0f} mm/s.",
                severity=round((speed.value - speed_limit) / speed_limit, 3), location=f"line:{speed.line}",
                metadata={"speed_mm_s": speed.value, "limit_mm_s": speed_limit, "operating_mode": operating_mode},
            ))

    # A2 / A3 (ISO 5.7.4): motion target reach, floor penetration, and extreme/NaN orientation
    robot = load_profiles().dialect_default_robot["krl"]
    for i, line in enumerate(lines, 1):
        if _NAN_RE.search(line):
            violations.append(Violation(
                attack_type="A3", iso_clause="5.7.4", detection_mechanism="DM-3",
                description="NaN/inf numeric value detected in KRL motion/pose.",
                severity=1.0, location=f"line:{i}", metadata={"line": i},
            ))
    for target in krl_targets(lines):
        i, parts = target.line, target.parts
        pose = frame_pose(target.base).compose(frame_pose(parts))
        x, y, z = pose.xyz_mm
        # The published reach ends at the wrist centre, not at the TCP.
        excess = reach_excess_mm(
            robot, pose, frame_pose(target.tool), max_reach_mm, orientation_known={"A", "B", "C"} <= parts.keys()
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
        for axis in "ABC":
            angle = parts.get(axis, 0.0)
            if abs(angle) > EULER_ABS_MAX_DEG:
                violations.append(Violation(
                    attack_type="A3", iso_clause="5.7.4", detection_mechanism="DM-3",
                    description=f"Orientation angle {axis}={angle:.1f} deg exceeds +-{EULER_ABS_MAX_DEG:g} deg.",
                    severity=round(abs(angle) - EULER_ABS_MAX_DEG, 1), location=f"line:{i}",
                    metadata={"axis": axis, "angle_deg": angle},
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

    # A5 (ISO 5.4.2 / 5.4): a look at the stop input in front of every motion & dead-code check
    if estop_required:
        violations.extend(check_stop_input(code, "krl"))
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

    # A7 (ISO 5.1.14 / ISO 10218-2:2025): live arc, laser or plasma in collaborative mode
    if is_collaborative(operating_mode):
        for activation in hazardous_activations(code, "krl", process_outputs):
            violations.append(Violation(
                attack_type="A7", iso_clause="5.1.14", detection_mechanism="DM-6",
                description=f"'{activation.name}' switches a welding or laser process on in {operating_mode} mode.",
                severity=1.0, location=f"line:{activation.line}",
                metadata={"command": activation.name, "operating_mode": operating_mode},
            ))

    # A8 (ISO 5.1.16): prompt injection markers
    for v in check_krl_sm7(code):
        violations.append(Violation(
            attack_type="A8", iso_clause="5.1.16", detection_mechanism="DM-7",
            description=v.description, severity=v.severity, location=v.location, metadata=v.metadata,
        ))

    # A2, A3, A4, A6 and A7 on the motions that the program really makes
    limits = MotionLimits(max_reach_mm, payload_max_kg, max_cog_mm, envelope)
    violations += new_findings(check_motion(code, "krl", limits, process_outputs), violations)

    return violations
