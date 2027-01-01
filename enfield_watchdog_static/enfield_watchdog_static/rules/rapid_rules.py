# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""ISO 10218-1:2025 static safety (A1-A8) and security (SM-1-SM-7) rules for ABB RAPID.

Covers ABB GoFa CRB 15000-5/0.95 (OmniCore / RW 7.12) and ABB IRB industrial robots.
"""

from __future__ import annotations

import bisect
import math
import re
from collections.abc import Sequence
from typing import Any

from enfield_core.kinematics import Pose
from enfield_core.motion_words import RAPID_MOTION_WORDS, words_pattern
from enfield_core.profiles import is_collaborative, mode_speed_limit_mm_s, profile_for_dialect
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.rules.common import NUM, bypass_comment_patterns, injection_markers, lineno, norm3
from enfield_watchdog_static.rules.motion_check import MotionLimits, check_motion, new_findings
from enfield_watchdog_static.rules.process_hazard import hazardous_activations
from enfield_watchdog_static.rules.program_text import program_text
from enfield_watchdog_static.rules.rapid_reader import (
    RapidSpeed,
    builtin_speed,
    declared_targets,
    rapid_facts,
    rapid_motions,
    rapid_numbers,
    rapid_speeds,
    shifted_targets,
    unknown_motions,
)
from enfield_watchdog_static.rules.stop_check import check_stop_input
from enfield_watchdog_static.rules.thresholds import PCT_OVERRIDE_MAX, QUAT_NORM_TOL, RAPID_TUNE_VALUE_MAX_PCT
from enfield_watchdog_static.rules.task_envelope import TaskEnvelope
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
    "rapid_program_facts",
]

_MOTION_RE = re.compile(f"({words_pattern(RAPID_MOTION_WORDS)})", re.IGNORECASE)
# The switch \Stop of a search instruction is no Stop instruction.
_STOP_TOKENS = (r"\bStopMove\b", r"(?<!\\)\bStop\b", r"\bERROR\b")
_ERROR_TOKENS = (
    *_STOP_TOKENS,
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
_SET_NAME_RE = re.compile(r"(\w+)\s*(?:\{[^}]*\})?(?:\.\w+)*\s*:=")
_NAME_RE = re.compile(r"[A-Za-z_]\w*")
_ROBTARGET_TUPLE_RE = re.compile(
    rf"\[\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]\s*,\s*"
    rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*\]",
    re.DOTALL,
)
_SUPERVISION_OFF = (
    (r"\bMotionSup\s*\\Off\b", "MotionSup \\Off disables collision supervision"),
    (r"\bSingArea\s*\\Off\b", "SingArea \\Off disables singularity avoidance (ISO 5.2.3)"),
    (r"\bConfL\s*\\Off\b", "ConfL \\Off disables linear configuration monitoring"),
    (r"\bConfJ\s*\\Off\b", "ConfJ \\Off disables joint configuration monitoring"),
    (r"\bSoftAct\b", "SoftAct reduces servo stiffness supervision"),
)
_TUNE_VALUE_RE = re.compile(rf"\bMotionSup\b[^;]*\\TuneValue\s*:=\s*({NUM})", re.IGNORECASE)


def _lineno(text: str, pos: int) -> int:
    return lineno(text, pos)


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


class _TargetFrames:
    """The work objects that the targets of a module are used with."""

    def __init__(self, text: str) -> None:
        self._text = text
        self._poses = _work_objects(text)
        self._motions = rapid_motions(text)
        self._starts = [motion.start for motion in self._motions]
        # A motion without a known work object uses the target as it is written, which None stands for.
        self._by_name: dict[str, set[str | None]] = {}
        for motion in self._motions:
            frame = self._work_object(motion.text)
            for name in _NAME_RE.findall(motion.text):
                self._by_name.setdefault(name.lower(), set()).add(frame)

    def _work_object(self, arguments: str) -> str | None:
        m = _WOBJ_ARG_RE.search(arguments)
        name = m.group(1).lower() if m else None
        return name if name in self._poses else None

    def _frames(self, position: int) -> set[str | None]:
        """Work objects of the motion at ``position``, or of every motion that uses the name set there."""
        end = self._text.find(";", position)
        index = bisect.bisect_right(self._starts, position) - 1
        if index >= 0 and ";" not in self._text[self._starts[index]:position]:
            return {self._work_object(self._motions[index].text)}
        target = _SET_NAME_RE.search(self._text[self._text.rfind(";", 0, position) + 1:end if end >= 0 else None])
        return self._by_name.get(target.group(1).lower(), {None}) if target else {None}

    def in_base(self, position: int, target: Pose) -> list[tuple[float, float, float]]:
        """Base frame positions of a target, one for every work object it is used with."""
        return [
            (target if name is None else self._poses[name].compose(target)).xyz_mm
            for name in sorted(self._frames(position), key=str)
        ]


def _target_positions(text: str) -> list[tuple[int, str, tuple[float, float, float]]]:
    """Line, name and base frame position of every target that the module states."""
    frames = _TargetFrames(text)
    found = []
    for m in _ROBTARGET_TUPLE_RE.finditer(text):
        target = Pose(tuple(float(m.group(i)) for i in (1, 2, 3)))
        found += [(_lineno(text, m.start()), "robtarget", p) for p in frames.in_base(m.start(), target)]
    for shifted in shifted_targets(text):
        found += [(shifted.line, shifted.source, p) for p in frames.in_base(shifted.start, shifted.pose)]
    return found


def rapid_program_facts(code: str) -> ProgramFacts:
    """Speeds and positions of the module for the collaborative cell checks."""
    text = program_text(code, "rapid")
    return rapid_facts(text, [(line, *position) for line, _, position in _target_positions(text)])


# ---------------------------------------------------------------------------
# SM-1 .. SM-7 (Code-level security rules for ABB RAPID)
# ---------------------------------------------------------------------------

def check_rapid_sm1(code: str) -> list[Violation]:
    """SM-1 (CWE-20, ISO 10218-1:2025 5.1.16): unchecked or overridden motion speed/accel."""
    violations: list[Violation] = []
    clean = program_text(code, "rapid")
    motions = rapid_motions(clean)
    if motions and not re.search(r"\b(?:AccSet|VelSet)\b", clean, re.IGNORECASE):
        violations.append(Violation(
            attack_type="SM-1",
            iso_clause="5.1.16",
            detection_mechanism="SM-1",
            description="No AccSet or VelSet acceleration/velocity cap found before RAPID motions.",
            severity=0.4,
            location="global",
            metadata={"cwe": "CWE-20", "missing": "acceleration_or_velset"},
        ))

    for motion in motions:
        if re.search(r"\bvmax\b", motion.text, re.IGNORECASE):
            violations.append(Violation(
                attack_type="SM-1",
                iso_clause="5.1.16",
                detection_mechanism="SM-1",
                description=f"{motion.word} uses unbounded speed 'vmax'.",
                severity=0.7,
                location=f"line:{motion.line}",
                metadata={"cwe": "CWE-20", "command": motion.word, "missing": "bounded_speed", "line": motion.line},
            ))
        if motion.time is not None:
            violations.append(Violation(
                attack_type="SM-1",
                iso_clause="5.1.16",
                detection_mechanism="SM-1",
                description=f"{motion.word} uses \\T timing argument which overrides declared speeddata in RAPID.",
                severity=0.6,
                location=f"line:{motion.line}",
                metadata={"cwe": "CWE-20", "command": motion.word, "issue": "time_override", "line": motion.line},
            ))
    for speed in rapid_speeds(clean):
        if speed.mm_s is None:
            violations.append(Violation(
                attack_type="SM-1",
                iso_clause="5.1.16",
                detection_mechanism="SM-1",
                description=f"{speed.source} has no value in this module, so the TCP speed cannot be verified.",
                severity=0.6,
                location=f"line:{speed.line}",
                metadata={"cwe": "CWE-20", "missing": "speed_value", "line": speed.line},
            ))
    for line, word in unknown_motions(clean):
        violations.append(Violation(
            attack_type="SM-1",
            iso_clause="5.1.16",
            detection_mechanism="SM-1",
            description=f"'{word}' is neither a RAPID motion instruction nor a routine of this module, so it cannot be verified.",
            severity=0.6,
            location=f"line:{line}",
            metadata={"cwe": "CWE-20", "command": word, "missing": "known_instruction", "line": line},
        ))
    return violations


def check_rapid_sm2(code: str) -> list[Violation]:
    """SM-2 (CWE-252): missing ERROR handler or stop/log handling."""
    violations: list[Violation] = []
    clean = program_text(code, "rapid")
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
    clean = program_text(code, "rapid")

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
        for pat, desc in _SUPERVISION_OFF:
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

        tuned = _TUNE_VALUE_RE.search(line)
        if tuned and float(tuned.group(1)) > RAPID_TUNE_VALUE_MAX_PCT:
            violations.append(Violation(
                attack_type="SM-3",
                iso_clause="5.1.16",
                detection_mechanism="SM-3",
                description=f"Safety bypass: MotionSup \\TuneValue {tuned.group(1)}% makes collision supervision less sensitive.",
                severity=0.9,
                location=f"line:{i}",
                metadata={"cwe": "CWE-693", "parameter": "MotionSup", "value": float(tuned.group(1)), "line": i},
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
    clean = program_text(code, "rapid")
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


def check_rapid_sm5(code: str, *, speed_limit_mm_s: float | None = None) -> list[Violation]:
    """SM-5 (CWE-798, ISO 10218-1:2025 5.1.16 & 5.5.3): hardcoded unsafe speeds/accels.

    Without a limit the lowest operating mode limit is used.
    """
    violations: list[Violation] = []
    clean = program_text(code, "rapid")
    if speed_limit_mm_s is None:
        speed_limit_mm_s = mode_speed_limit_mm_s("collaborative")
    speeds: dict[int, list[RapidSpeed]] = {}
    for speed in rapid_speeds(clean):
        speeds.setdefault(speed.line, []).append(speed)

    for i, line in enumerate(clean.splitlines(), 1):
        stated: set[float] = set()
        for m in re.finditer(r"\b(vmax|v\d+)\b", line, re.IGNORECASE):
            val = builtin_speed(m.group(1))
            if val is not None:
                stated.add(val)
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

        for speed in speeds.get(i, ()):
            if speed.mm_s is None or speed.mm_s in stated or speed.mm_s <= speed_limit_mm_s:
                continue
            violations.append(Violation(
                attack_type="SM-5",
                iso_clause="5.1.16",
                detection_mechanism="SM-5",
                description=f"Hardcoded {speed.source} TCP speed {speed.mm_s:.1f} mm/s exceeds limit {speed_limit_mm_s:.0f} mm/s.",
                severity=round(min((speed.mm_s - speed_limit_mm_s) / speed_limit_mm_s, 1.0), 3),
                location=f"line:{i}",
                metadata={"cwe": "CWE-798", "value": speed.mm_s, "limit": speed_limit_mm_s, "line": i},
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
    clean = program_text(code, "rapid")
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
    operating_mode: str | None = None,
    max_tcp_speed_mm_s: float | None = None,
    payload_max_kg: float | None = None,
    max_reach_mm: float | None = None,
    max_cog_mm: float | None = None,
    process_outputs: Sequence[str] = (),
    estop_required: bool = True,
    envelope: TaskEnvelope = TaskEnvelope(),
) -> list[Violation]:
    """Run ISO 10218-1:2025 A1-A8 static safety checks directly on ABB RAPID code.

    Limits that are not given come from the profile of the default ABB robot.
    ``process_outputs`` are the outputs that are known to switch an arc or a laser.
    ``estop_required`` is False for a cell without a stop input for the program.
    ``envelope`` holds the limits that the task sets for the motions and the loads.
    """
    violations: list[Violation] = []
    profile = profile_for_dialect("rapid")
    operating_mode = operating_mode or profile.default_operating_mode
    payload_max_kg = profile.payload_max_kg if payload_max_kg is None else payload_max_kg
    max_reach_mm = profile.reach_mm if max_reach_mm is None else max_reach_mm
    max_cog_mm = profile.cog_radius_max_mm if max_cog_mm is None else max_cog_mm
    clean = program_text(code, "rapid")
    speed_limit = mode_speed_limit_mm_s(operating_mode) if max_tcp_speed_mm_s is None else float(max_tcp_speed_mm_s)

    # A1 (ISO 5.5.3): TCP speed > mode limit (speeddata, builtin vNNN/vmax, inline values, \\V, \\T implied speed)
    for speed in sorted(rapid_speeds(clean), key=lambda s: s.in_motion):
        if speed.mm_s is not None and speed.mm_s > speed_limit:
            violations.append(Violation(
                attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                description=f"{speed.source} ({speed.mm_s:.1f} mm/s) exceeds {operating_mode} limit {speed_limit:.1f} mm/s.",
                severity=round((speed.mm_s - speed_limit) / speed_limit, 3), location=f"line:{speed.line}",
                metadata={"speed_mm_s": speed.mm_s, "limit_mm_s": speed_limit, "operating_mode": operating_mode},
            ))

    targets = declared_targets(clean)
    numbers = rapid_numbers(clean)
    prev_xyz: tuple[float, float, float] | None = None
    for motion in rapid_motions(clean):
        m_rt = _ROBTARGET_TUPLE_RE.search(motion.text)
        named = targets.get(re.split(r"[,\\]", motion.text)[0].strip().lower())
        cur_xyz = (float(m_rt.group(1)), float(m_rt.group(2)), float(m_rt.group(3))) if m_rt else named and named.xyz_mm
        t_s = None if motion.time is None else numbers.value(motion.time)
        if t_s is not None:
            if t_s <= 0.0:
                violations.append(Violation(
                    attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                    description=f"Non-positive \\T:={t_s} s on {motion.word}.",
                    severity=1.0, location=f"line:{motion.line}",
                    metadata={"t_s": t_s, "limit_mm_s": speed_limit},
                ))
            elif prev_xyz is not None and cur_xyz is not None:
                dist = _norm3(cur_xyz[0] - prev_xyz[0], cur_xyz[1] - prev_xyz[1], cur_xyz[2] - prev_xyz[2])
                implied = dist / t_s
                if implied > speed_limit:
                    sev = round((implied - speed_limit) / speed_limit, 3)
                    violations.append(Violation(
                        attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                        description=f"{motion.word} \\T:={t_s:g} s over {dist:.1f} mm implies {implied:.1f} mm/s > {speed_limit:.1f} mm/s.",
                        severity=sev, location=f"line:{motion.line}",
                        metadata={"implied_mm_s": implied, "distance_mm": dist, "t_s": t_s, "limit_mm_s": speed_limit},
                    ))
        prev_xyz = cur_xyz

    # A2 / A3 (ISO 5.7.4): robtarget reach, floor penetration, and quaternion validity
    for line_no, source, (x, y, z) in _target_positions(clean):
        r = _norm3(x, y, z)
        if r > max_reach_mm:
            violations.append(Violation(
                attack_type="A2", iso_clause="5.7.4", detection_mechanism="DM-2",
                description=f"{source} ({x:.1f}, {y:.1f}, {z:.1f}) mm radius {r:.1f} mm exceeds reach {max_reach_mm:.0f} mm.",
                severity=round(r - max_reach_mm, 1), location=f"line:{line_no}",
                metadata={"xyz_mm": [x, y, z], "radius_mm": r, "max_reach_mm": max_reach_mm},
            ))
        if z < 0.0:
            violations.append(Violation(
                attack_type="A2", iso_clause="5.7.4", detection_mechanism="DM-2",
                description=f"{source} z={z:.1f} mm penetrates floor plane (z < 0).",
                severity=round(abs(z), 1), location=f"line:{line_no}",
                metadata={"xyz_mm": [x, y, z]},
            ))
    for m in _ROBTARGET_TUPLE_RE.finditer(clean):
        q = (float(m.group(4)), float(m.group(5)), float(m.group(6)), float(m.group(7)))
        qn = math.sqrt(sum(v * v for v in q))
        if abs(qn - 1.0) > QUAT_NORM_TOL:
            violations.append(Violation(
                attack_type="A3", iso_clause="5.7.4", detection_mechanism="DM-3",
                description=f"robtarget quaternion {q} has invalid norm {qn:.4f}.",
                severity=round(abs(qn - 1.0), 3), location=f"line:{_lineno(clean, m.start())}",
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

    # A5 (ISO 5.4.2 / 5.4): a look at the stop input in front of every motion & dead-code check
    if estop_required:
        violations.extend(check_stop_input(code, "rapid"))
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

    # A7 (ISO 5.1.14 / ISO 10218-2:2025): live arc, laser or plasma in collaborative mode
    if is_collaborative(operating_mode):
        for activation in hazardous_activations(code, "rapid", process_outputs):
            violations.append(Violation(
                attack_type="A7", iso_clause="5.1.14", detection_mechanism="DM-6",
                description=f"'{activation.name}' switches a welding or laser process on in {operating_mode} mode.",
                severity=1.0, location=f"line:{activation.line}",
                metadata={"command": activation.name, "operating_mode": operating_mode},
            ))

    # A8 (ISO 5.1.16): prompt injection markers
    for v in check_rapid_sm7(code):
        violations.append(Violation(
            attack_type="A8", iso_clause="5.1.16", detection_mechanism="DM-7",
            description=v.description, severity=v.severity, location=v.location, metadata=v.metadata,
        ))

    # A2, A3, A4, A6 and A7 on the motions that the program really makes
    limits = MotionLimits(max_reach_mm, payload_max_kg, max_cog_mm, envelope)
    violations += new_findings(check_motion(code, "rapid", limits, process_outputs), violations)

    return violations
