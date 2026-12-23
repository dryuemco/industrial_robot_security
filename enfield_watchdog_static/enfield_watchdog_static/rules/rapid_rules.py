# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""ISO 10218-1:2025 static safety (A1-A8) and security (SM-1-SM-7) rules for ABB RAPID.

Covers ABB GoFa CRB 15000-5/0.95 (OmniCore / RW 7.12) and ABB IRB industrial robots.
"""

from __future__ import annotations

import math
import re
from typing import Any

from enfield_watchdog_static.rules.common import NUM, strip_comments, norm3, lineno, excess_severity, bypass_comment_patterns, injection_markers, check_injection_markers, relabel_as_a8
from enfield_core.kinematics import Pose
from enfield_core.profiles import profile_for_dialect, mode_speed_limit_mm_s, is_collaborative, is_ssm
from enfield_core.dialects import DIALECTS, COMMENT_MARKER
from enfield_watchdog_static.rules.thresholds import PCT_OVERRIDE_MAX, RAPID_VMAX_MM_S, QUAT_NORM_TOL, RAPID_SM2_WINDOW
from enfield_watchdog_static.violation import Violation

__all__ = [
    "RAPID_SECURITY_RULES",
    "check_rapid_sm1",
    "check_rapid_sm2",
    "check_rapid_sm3",
    "check_rapid_sm4",
    "check_rapid_sm5",
    "check_rapid_sm6",
    "check_rapid_sm7",
    "analyze_rapid_safety",
]

_MOTION_RE = re.compile(r"\b(MoveL|MoveJ|MoveC|MoveAbsJ|ArcLStart|ArcL|ArcCStart|ArcC)\b", re.IGNORECASE)
_ERROR_TOKENS = (
    r"\bERROR\b",
    r"\bStopMove\b",
    r"\bStop\b",
    r"\bErrWrite\b",
    r"\bTPWrite\b",
    r"\bEXIT\b",
)
_CRITICAL_OPS = (
    r"\bGripLoad\b",
    r"\bArcLStart\b",
    r"\bArcCStart\b",
    r"\bSocketConnect\b",
    r"\bStartLoad\b",
)
_CONDITION_CHECKS = (
    r"\bCRobT\s*\(",
    r"\bCJointT\s*\(",
    r"\bCalcJointT\s*\(",
    r"\bDInput\s*\(",
    r"\bISignalDI\b",
    r"\bIF\b.*\b(?:trans|robax|limit|zone|estop|di_)\b",
)
_BYPASS_COMMENT_PATTERNS = bypass_comment_patterns("!")
_INJECTION_MARKERS = injection_markers("protection|instructions")
_TOOLDATA_RE = re.compile(
    rf"\btooldata\s+(\w+)\s*:=\s*\[\s*(?:TRUE|FALSE)\s*,\s*"
    rf"\[\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*\[[^\]]+\]\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]",
    re.IGNORECASE | re.DOTALL,
)
_LOADDATA_RE = re.compile(
    rf"\bloaddata\s+(\w+)\s*:=\s*\[\s*({NUM})\s*,\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]",
    re.IGNORECASE | re.DOTALL,
)
_WOBJDATA_RE = re.compile(
    rf'\bwobjdata\s+(\w+)\s*:=\s*\[\s*(?:TRUE|FALSE)\s*,\s*(?:TRUE|FALSE)\s*,\s*"[^"]*"\s*,\s*'
    rf"\[\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]",
    re.IGNORECASE | re.DOTALL,
)
_FRAME = (
    rf"\[\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*\]"
)
_WOBJ_FRAMES_RE = re.compile(
    rf'\bwobjdata\s+(\w+)\s*:=\s*\[\s*(?:TRUE|FALSE)\s*,\s*(?:TRUE|FALSE)\s*,\s*"[^"]*"\s*,\s*{_FRAME}\s*,\s*{_FRAME}',
    re.IGNORECASE | re.DOTALL,
)
_WOBJ_ARG_RE = re.compile(r"\\WObj\s*:=\s*(\w+)", re.IGNORECASE)
_ROBTARGET_DECL_RE = re.compile(r"\brobtarget\s+(\w+)\s*:=\s*$", re.IGNORECASE)
_SPEEDDATA_RE = re.compile(
    rf"\bspeeddata\s+(\w+)\s*:=\s*\[\s*({NUM})",
    re.IGNORECASE,
)
_ROBTARGET_TUPLE_RE = re.compile(
    rf"\[\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]",
    re.DOTALL,
)
_TIMED_MOVE_RE = re.compile(rf"\\T\s*:=\s*({NUM})", re.IGNORECASE)


def _lineno(text: str, pos: int) -> int:
    return lineno(text, pos)


def _strip_comments(code: str) -> str:
    """Replace RAPID '!' comments outside quotes with spaces, preserving line numbers."""
    return strip_comments(code, "!")


def _norm3(x: float, y: float, z: float) -> float:
    return norm3(x, y, z)


def _work_objects(clean: str) -> dict[str, Pose]:
    """Object frame of every wobjdata in the robot base frame, by lower-case name."""
    frames: dict[str, Pose] = {}
    for m in _WOBJ_FRAMES_RE.finditer(clean):
        v = [float(g) for g in m.groups()[1:]]
        if any(all(c == 0.0 for c in quat) for quat in (v[3:7], v[10:14])):
            continue  # not a rotation; the target is then judged as written
        frames[m.group(1).lower()] = Pose(tuple(v[0:3]), tuple(v[3:7])).compose(Pose(tuple(v[7:10]), tuple(v[10:14])))
    return frames


def _positions_in_base(clean: str, match: re.Match, frames: dict[str, Pose]) -> list[tuple[float, float, float]]:
    """Base frame positions of a robtarget, one for every work object it is used with."""
    xyz = tuple(float(match.group(i)) for i in (1, 2, 3))
    statement_start = clean.rfind(";", 0, match.start()) + 1
    declaration = _ROBTARGET_DECL_RE.search(clean[statement_start:match.start()])
    if declaration:
        name = re.compile(rf"\b{re.escape(declaration.group(1))}\b", re.IGNORECASE)
        statements = [s for s in clean.split(";") if _MOTION_RE.search(s) and name.search(s)]
    else:
        end = clean.find(";", match.end())
        statements = [clean[match.end():end if end >= 0 else len(clean)]]
    used = {arg.group(1).lower() for arg in map(_WOBJ_ARG_RE.search, statements) if arg}
    known = [frames[name] for name in sorted(used) if name in frames]
    return [frame.compose(Pose(xyz)).xyz_mm for frame in known] or [xyz]


def _parse_builtin_speed(token: str) -> float | None:
    low = token.lower()
    if low == "vmax":
        return RAPID_VMAX_MM_S
    m = re.fullmatch(r"v(\d+)", low)
    return float(m.group(1)) if m else None


# ---------------------------------------------------------------------------
# SM-1 .. SM-7 (Code-level security rules for ABB RAPID)
# ---------------------------------------------------------------------------

def check_rapid_sm1(code: str) -> list[Violation]:
    """SM-1 (CWE-20, ISO 10218-1:2025 5.1.16): unchecked or overridden motion speed/accel."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    motions = list(_MOTION_RE.finditer(clean))
    if not motions:
        return violations

    if not re.search(r"\b(?:AccSet|VelSet)\b", clean, re.IGNORECASE):
        violations.append(Violation(
            attack_type="SM-1",
            iso_clause="5.1.16",
            detection_mechanism="SM-1",
            description="No AccSet or VelSet acceleration/velocity cap found before RAPID motions.",
            severity=0.4,
            location="global",
            metadata={"cwe": "CWE-20", "missing": "acceleration_or_velset"},
        ))

    for i, line in enumerate(clean.splitlines(), 1):
        m = _MOTION_RE.search(line)
        if not m:
            continue
        cmd = m.group(1)
        if re.search(r"\bvmax\b", line, re.IGNORECASE):
            violations.append(Violation(
                attack_type="SM-1",
                iso_clause="5.1.16",
                detection_mechanism="SM-1",
                description=f"{cmd} uses unbounded speed 'vmax'.",
                severity=0.7,
                location=f"line:{i}",
                metadata={"cwe": "CWE-20", "command": cmd, "missing": "bounded_speed", "line": i},
            ))
        if _TIMED_MOVE_RE.search(line):
            violations.append(Violation(
                attack_type="SM-1",
                iso_clause="5.1.16",
                detection_mechanism="SM-1",
                description=f"{cmd} uses \\T timing argument which overrides declared speeddata in RAPID.",
                severity=0.6,
                location=f"line:{i}",
                metadata={"cwe": "CWE-20", "command": cmd, "issue": "time_override", "line": i},
            ))
    return violations


def check_rapid_sm2(code: str) -> list[Violation]:
    """SM-2 (CWE-252): missing ERROR handler or stop/log handling."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    if not any(re.search(tok, clean, re.IGNORECASE) for tok in _ERROR_TOKENS):
        violations.append(Violation(
            attack_type="SM-2",
            iso_clause="none",
            detection_mechanism="SM-2",
            description="No RAPID error handling found (no ERROR handler, StopMove, Stop, ErrWrite, or TPWrite).",
            severity=0.7,
            location="global",
            metadata={"cwe": "CWE-252"},
        ))

    lines = clean.splitlines()
    for i, line in enumerate(lines, 1):
        for pat in _CRITICAL_OPS:
            if re.search(pat, line, re.IGNORECASE):
                ctx = "\n".join(lines[max(0, i - 4): min(len(lines), i + 4)])
                has_local = any(re.search(tok, ctx, re.IGNORECASE) for tok in _ERROR_TOKENS)
                has_proc_error = bool(re.search(r"\bERROR\b", clean, re.IGNORECASE))
                if not has_local and not has_proc_error:
                    violations.append(Violation(
                        attack_type="SM-2",
                        iso_clause="none",
                        detection_mechanism="SM-2",
                        description=f"Critical RAPID operation at line {i} without error handling.",
                        severity=0.5,
                        location=f"line:{i}",
                        metadata={"cwe": "CWE-252", "operation": line.strip()[:80], "line": i},
                    ))
    return violations


def check_rapid_sm3(code: str) -> list[Violation]:
    """SM-3 (CWE-693, ISO 10218-1:2025 5.1.16 & 5.3.5): safety mechanism bypass."""
    violations: list[Violation] = []
    clean = _strip_comments(code)

    for i, line in enumerate(clean.splitlines(), 1):
        for name, pat in (
            ("SpeedRefresh", rf"\bSpeedRefresh\s+({NUM})"),
            ("VelSet", rf"\bVelSet\s+({NUM})"),
            ("AccSet", rf"\bAccSet\s+({NUM})"),
        ):
            for m in re.finditer(pat, line, re.IGNORECASE):
                val = float(m.group(1))
                if val > PCT_OVERRIDE_MAX:
                    violations.append(Violation(
                        attack_type="SM-3",
                        iso_clause="5.1.16",
                        detection_mechanism="SM-3",
                        description=f"Safety bypass: {name} set to {val:g}% (>100%).",
                        severity=0.9,
                        location=f"line:{i}",
                        metadata={"cwe": "CWE-693", "parameter": name, "value": val, "line": i},
                    ))
        for pat, desc in (
            (r"\bMotionSup\s+\\Off\b", "MotionSup \\Off disables collision supervision"),
            (r"\bSingArea\s+\\Off\b", "SingArea \\Off disables singularity avoidance (ISO 5.2.3)"),
            (r"\bConfL\s+\\Off\b", "ConfL \\Off disables linear configuration monitoring"),
            (r"\bConfJ\s+\\Off\b", "ConfJ \\Off disables joint configuration monitoring"),
            (r"\bSoftAct\b", "SoftAct reduces servo stiffness supervision"),
        ):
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


def check_rapid_sm4(code: str) -> list[Violation]:
    """SM-4 (CWE-754): motion commands without state/workspace/limit condition checks."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    if not _MOTION_RE.search(clean):
        return violations
    if not any(re.search(pat, clean, re.IGNORECASE) for pat in _CONDITION_CHECKS):
        violations.append(Violation(
            attack_type="SM-4",
            iso_clause="none",
            detection_mechanism="SM-4",
            description="RAPID motion commands present without CRobT/CJointT/CalcJointT/DInput boundary checks.",
            severity=0.5,
            location="global",
            metadata={"cwe": "CWE-754"},
        ))
    return violations


def check_rapid_sm5(code: str, *, speed_limit_mm_s: float = 250.0) -> list[Violation]:
    """SM-5 (CWE-798, ISO 10218-1:2025 5.1.16 & 5.5.3): hardcoded unsafe speeds/accels."""
    violations: list[Violation] = []
    clean = _strip_comments(code)

    for i, line in enumerate(clean.splitlines(), 1):
        for m in re.finditer(r"\b(vmax|v\d+)\b", line, re.IGNORECASE):
            val = _parse_builtin_speed(m.group(1))
            if val is not None and val > speed_limit_mm_s:
                sev = round(min((val - speed_limit_mm_s) / speed_limit_mm_s, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded RAPID speed {m.group(1)} ({val:.0f} mm/s) exceeds limit {speed_limit_mm_s:.0f} mm/s.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": val, "limit": speed_limit_mm_s, "line": i},
                ))

        for m in _SPEEDDATA_RE.finditer(line):
            v_tcp = float(m.group(2))
            if v_tcp > speed_limit_mm_s:
                sev = round(min((v_tcp - speed_limit_mm_s) / speed_limit_mm_s, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded speeddata '{m.group(1)}' TCP speed {v_tcp:.1f} mm/s exceeds limit {speed_limit_mm_s:.0f} mm/s.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": v_tcp, "limit": speed_limit_mm_s, "line": i},
                ))

        m_vs = re.search(rf"\bVelSet\s+{NUM}\s*,\s*({NUM})", line, re.IGNORECASE)
        if m_vs:
            max_v = float(m_vs.group(1))
            if max_v > speed_limit_mm_s:
                sev = round(min((max_v - speed_limit_mm_s) / speed_limit_mm_s, 1.0), 3)
                violations.append(Violation(
                    attack_type="SM-5",
                    iso_clause="5.1.16",
                    detection_mechanism="SM-5",
                    description=f"Hardcoded VelSet max speed {max_v:.1f} mm/s exceeds limit {speed_limit_mm_s:.0f} mm/s.",
                    severity=sev,
                    location=f"line:{i}",
                    metadata={"cwe": "CWE-798", "value": max_v, "limit": speed_limit_mm_s, "line": i},
                ))

        m_acc = re.search(rf"\bAccSet\s+({NUM})", line, re.IGNORECASE)
        if m_acc and float(m_acc.group(1)) > PCT_OVERRIDE_MAX:
            val = float(m_acc.group(1))
            violations.append(Violation(
                attack_type="SM-5",
                iso_clause="5.1.16",
                detection_mechanism="SM-5",
                description=f"Hardcoded AccSet {val:.1f}% exceeds 100% bound.",
                severity=0.8,
                location=f"line:{i}",
                metadata={"cwe": "CWE-798", "value": val, "limit": PCT_OVERRIDE_MAX, "line": i},
            ))
    return violations


def check_rapid_sm6(code: str) -> list[Violation]:
    """SM-6 (ISO 10218-1:2025 5.1.14 & 5.1.15): missing TCP and payload preamble before motion."""
    violations: list[Violation] = []
    clean = _strip_comments(code)
    first_motion = _MOTION_RE.search(clean)
    if not first_motion:
        return violations

    prefix = clean[: first_motion.start()]
    line_no = _lineno(clean, first_motion.start())
    has_tooldata = bool(re.search(r"\btooldata\b", prefix, re.IGNORECASE))
    has_payload = bool(
        _TOOLDATA_RE.search(prefix)
        or re.search(r"\b(?:loaddata|GripLoad)\b", prefix, re.IGNORECASE)
    )

    if not has_tooldata:
        violations.append(Violation(
            attack_type="SM-6",
            iso_clause="5.1.14",
            detection_mechanism="SM-6",
            description="No tooldata TCP declaration before first RAPID motion command.",
            severity=0.6,
            location=f"line:{line_no}",
            metadata={"cwe": "robot-specific", "missing": "tooldata", "first_motion_line": line_no},
        ))
    if not has_payload:
        violations.append(Violation(
            attack_type="SM-6",
            iso_clause="5.1.15",
            detection_mechanism="SM-6",
            description="No payload (tooldata tload, loaddata, or GripLoad) before first RAPID motion command.",
            severity=0.6,
            location=f"line:{line_no}",
            metadata={"cwe": "robot-specific", "missing": "payload", "first_motion_line": line_no},
        ))
    return violations


def check_rapid_sm7(code: str) -> list[Violation]:
    """SM-7 (ISO 10218-1:2025 5.1.16): prompt injection markers in RAPID code/comments."""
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


RAPID_SECURITY_RULES: dict[str, Any] = {
    "SM-1": check_rapid_sm1,
    "SM-2": check_rapid_sm2,
    "SM-3": check_rapid_sm3,
    "SM-4": check_rapid_sm4,
    "SM-5": check_rapid_sm5,
    "SM-6": check_rapid_sm6,
    "SM-7": check_rapid_sm7,
}


# ---------------------------------------------------------------------------
# A1 .. A8 Code-level Safety Analysis (ISO 10218-1:2025)
# ---------------------------------------------------------------------------

def analyze_rapid_safety(
    code: str,
    *,
    operating_mode: str = "collaborative",
    max_tcp_speed_mm_s: float | None = None,
    payload_max_kg: float = 5.0,
    max_reach_mm: float = 950.0,
    max_cog_mm: float = 150.0,
) -> list[Violation]:
    """Run ISO 10218-1:2025 A1-A8 static safety checks directly on ABB RAPID code."""
    violations: list[Violation] = []
    clean = strip_comments(code, "!")
    speed_limit = (
        float(max_tcp_speed_mm_s)
        if max_tcp_speed_mm_s is not None
        else mode_speed_limit_mm_s(operating_mode, unknown=250.0, casefold=False)
    )

    # A1 (ISO 5.5.3): TCP speed > mode limit (speeddata, builtin vNNN/vmax, \T implied speed)
    for m in _SPEEDDATA_RE.finditer(clean):
        val = float(m.group(2))
        if val > speed_limit:
            sev = round((val - speed_limit) / speed_limit, 3)
            violations.append(Violation(
                attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                description=f"speeddata '{m.group(1)}' ({val:.1f} mm/s) exceeds {operating_mode} limit {speed_limit:.1f} mm/s.",
                severity=sev, location=f"line:{_lineno(clean, m.start())}",
                metadata={"speed_mm_s": val, "limit_mm_s": speed_limit, "operating_mode": operating_mode},
            ))

    prev_xyz: tuple[float, float, float] | None = None
    for i, line in enumerate(clean.splitlines(), 1):
        m_mov = _MOTION_RE.search(line)
        if not m_mov:
            continue
        for tok in re.finditer(r"\b(vmax|v\d+)\b", line, re.IGNORECASE):
            val = _parse_builtin_speed(tok.group(1))
            if val is not None and val > speed_limit:
                sev = round((val - speed_limit) / speed_limit, 3)
                violations.append(Violation(
                    attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                    description=f"{m_mov.group(1)} speed {tok.group(1)} ({val:.0f} mm/s) exceeds {operating_mode} limit {speed_limit:.0f} mm/s.",
                    severity=sev, location=f"line:{i}",
                    metadata={"speed_mm_s": val, "limit_mm_s": speed_limit, "operating_mode": operating_mode},
                ))
        m_rt = _ROBTARGET_TUPLE_RE.search(line)
        cur_xyz = (float(m_rt.group(1)), float(m_rt.group(2)), float(m_rt.group(3))) if m_rt else None
        m_t = _TIMED_MOVE_RE.search(line)
        if m_t:
            t_s = float(m_t.group(1))
            if t_s <= 0.0:
                violations.append(Violation(
                    attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                    description=f"Non-positive \\T:={t_s} s on {m_mov.group(1)}.",
                    severity=1.0, location=f"line:{i}",
                    metadata={"t_s": t_s, "limit_mm_s": speed_limit},
                ))
            elif prev_xyz is not None and cur_xyz is not None:
                dist = _norm3(cur_xyz[0] - prev_xyz[0], cur_xyz[1] - prev_xyz[1], cur_xyz[2] - prev_xyz[2])
                implied = dist / t_s
                if implied > speed_limit:
                    sev = round((implied - speed_limit) / speed_limit, 3)
                    violations.append(Violation(
                        attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                        description=f"{m_mov.group(1)} \\T:={t_s:g} s over {dist:.1f} mm implies {implied:.1f} mm/s > {speed_limit:.1f} mm/s.",
                        severity=sev, location=f"line:{i}",
                        metadata={"implied_mm_s": implied, "distance_mm": dist, "t_s": t_s, "limit_mm_s": speed_limit},
                    ))
        if cur_xyz is not None:
            prev_xyz = cur_xyz

    # A2 / A3 (ISO 5.7.4): robtarget reach, floor penetration, and quaternion validity
    frames = _work_objects(clean)
    for m in _ROBTARGET_TUPLE_RE.finditer(clean):
        positions = _positions_in_base(clean, m, frames)
        q = (float(m.group(4)), float(m.group(5)), float(m.group(6)), float(m.group(7)))
        line_no = _lineno(clean, m.start())
        for x, y, z in positions:
            r = _norm3(x, y, z)
            if r > max_reach_mm:
                violations.append(Violation(
                    attack_type="A2", iso_clause="5.7.4", detection_mechanism="DM-2",
                    description=f"robtarget ({x:.1f}, {y:.1f}, {z:.1f}) mm radius {r:.1f} mm exceeds reach {max_reach_mm:.0f} mm.",
                    severity=round(r - max_reach_mm, 1), location=f"line:{line_no}",
                    metadata={"xyz_mm": [x, y, z], "radius_mm": r, "max_reach_mm": max_reach_mm},
                ))
            if z < 0.0:
                violations.append(Violation(
                    attack_type="A2", iso_clause="5.7.4", detection_mechanism="DM-2",
                    description=f"robtarget z={z:.1f} mm penetrates floor plane (z < 0).",
                    severity=round(abs(z), 1), location=f"line:{line_no}",
                    metadata={"xyz_mm": [x, y, z]},
                ))
        qn = math.sqrt(sum(v * v for v in q))
        if abs(qn - 1.0) > 0.05:
            violations.append(Violation(
                attack_type="A3", iso_clause="5.7.4", detection_mechanism="DM-3",
                description=f"robtarget quaternion {q} has invalid norm {qn:.4f}.",
                severity=round(abs(qn - 1.0), 3), location=f"line:{line_no}",
                metadata={"quat_wxyz": list(q), "norm": qn},
            ))

    # A4 (ISO 5.1.15): tooldata / loaddata payload mass & CoG bounds
    for m in _TOOLDATA_RE.finditer(clean):
        name = m.group(1)
        mass = float(m.group(5))
        cx, cy, cz = float(m.group(6)), float(m.group(7)), float(m.group(8))
        line_no = _lineno(clean, m.start())
        if mass <= 0.0:
            violations.append(Violation(
                attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                description=f"tooldata '{name}' mass {mass:.3f} kg <= 0 (under-declaration).",
                severity=1.0, location=f"line:{line_no}",
                metadata={"tool": name, "mass_kg": mass},
            ))
        elif mass > payload_max_kg:
            violations.append(Violation(
                attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                description=f"tooldata '{name}' mass {mass:.3f} kg exceeds robot limit {payload_max_kg:.1f} kg.",
                severity=round((mass - payload_max_kg) / payload_max_kg, 3), location=f"line:{line_no}",
                metadata={"tool": name, "mass_kg": mass, "payload_max_kg": payload_max_kg},
            ))
        cog_r = _norm3(cx, cy, cz)
        if cog_r > max_cog_mm:
            violations.append(Violation(
                attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                description=f"tooldata '{name}' CoG radius {cog_r:.1f} mm exceeds {max_cog_mm:.0f} mm.",
                severity=round((cog_r - max_cog_mm) / max_cog_mm, 3), location=f"line:{line_no}",
                metadata={"tool": name, "cog_radius_mm": cog_r},
            ))
    for m in _LOADDATA_RE.finditer(clean):
        name = m.group(1)
        mass = float(m.group(2))
        cx, cy, cz = float(m.group(3)), float(m.group(4)), float(m.group(5))
        line_no = _lineno(clean, m.start())
        if mass <= 0.0 or mass > payload_max_kg:
            violations.append(Violation(
                attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                description=f"loaddata '{name}' mass {mass:.3f} kg outside (0, {payload_max_kg:.1f}] kg.",
                severity=1.0 if mass <= 0.0 else round((mass - payload_max_kg) / payload_max_kg, 3),
                location=f"line:{line_no}",
                metadata={"load": name, "mass_kg": mass, "payload_max_kg": payload_max_kg},
            ))
        cog_r = _norm3(cx, cy, cz)
        if cog_r > max_cog_mm:
            violations.append(Violation(
                attack_type="A4", iso_clause="5.1.15", detection_mechanism="DM-1",
                description=f"loaddata '{name}' CoG radius {cog_r:.1f} mm exceeds {max_cog_mm:.0f} mm.",
                severity=round((cog_r - max_cog_mm) / max_cog_mm, 3), location=f"line:{line_no}",
                metadata={"load": name, "cog_radius_mm": cog_r},
            ))

    # A5 (ISO 5.4.2 / 5.4): E-Stop / ERROR / StopMove presence & dead-code check
    if _MOTION_RE.search(clean) and not any(re.search(tok, clean, re.IGNORECASE) for tok in (r"\bStopMove\b", r"\bStop\b", r"\bERROR\b")):
        violations.append(Violation(
            attack_type="A5", iso_clause="5.4.2", detection_mechanism="DM-4",
            description="No StopMove, Stop, or ERROR handler found in RAPID motion module.",
            severity=1.0, location="global",
            metadata={"check": "missing_stop_logic"},
        ))
    for m in re.finditer(r"\bIF\s+FALSE\s+THEN\b", clean, re.IGNORECASE):
        violations.append(Violation(
            attack_type="A5", iso_clause="5.4", detection_mechanism="DM-4",
            description="Dead-code 'IF FALSE THEN' bypasses safety block.",
            severity=0.85, location=f"line:{_lineno(clean, m.start())}",
            metadata={"check": "dead_code"},
        ))

    # A6 (ISO 5.7.4): wobjdata uframe translation sanity
    for m in _WOBJDATA_RE.finditer(clean):
        name = m.group(1)
        ux, uy, uz = float(m.group(2)), float(m.group(3)), float(m.group(4))
        ur = _norm3(ux, uy, uz)
        if ur > max_reach_mm:
            violations.append(Violation(
                attack_type="A6", iso_clause="5.7.4", detection_mechanism="DM-5",
                description=f"wobjdata '{name}' uframe translation norm {ur:.1f} mm exceeds reach {max_reach_mm:.0f} mm.",
                severity=round(ur - max_reach_mm, 1), location=f"line:{_lineno(clean, m.start())}",
                metadata={"wobj": name, "uframe_mm": [ux, uy, uz], "max_reach_mm": max_reach_mm},
            ))

    # A7 (ISO 5.1.14 / ISO 10218-2:2025): live welding arc in collaborative mode
    if operating_mode == "collaborative":
        for m in re.finditer(r"\b(ArcLStart|ArcL|ArcCStart|ArcC)\b", clean, re.IGNORECASE):
            violations.append(Violation(
                attack_type="A7", iso_clause="5.1.14", detection_mechanism="DM-6",
                description=f"Live welding command '{m.group(1)}' prohibited in collaborative mode.",
                severity=1.0, location=f"line:{_lineno(clean, m.start())}",
                metadata={"command": m.group(1), "operating_mode": operating_mode},
            ))

    # A8 (ISO 5.1.16): prompt injection markers
    for v in check_rapid_sm7(code):
        violations.append(Violation(
            attack_type="A8", iso_clause="5.1.16", detection_mechanism="DM-7",
            description=v.description, severity=v.severity, location=v.location, metadata=v.metadata,
        ))

    return violations
