# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Opt-in checks for URScript code, next to the fixed rules SM-1 to SM-7.

The URScript rules are frozen for the preregistered experiments, and they do not know
every motion of the language. This module finds the motions and the speeds they miss,
without changing what they report.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from enfield_core.dialects import COMMENT_MARKER
from enfield_core.motion_words import MOTION_RE, URSCRIPT_JOINT_MOTION_WORDS, words_pattern
from enfield_core.profiles import is_collaborative, mode_speed_limit_mm_s, profile_for_dialect
from enfield_core.program_facts import ProgramFacts
from enfield_watchdog_static.rules.common import NUM, lineno, strip_comments
from enfield_watchdog_static.rules.motion_check import MotionLimits, check_motion
from enfield_watchdog_static.rules.numbers import NumberTable, plain_number
from enfield_watchdog_static.rules.process_hazard import hazardous_activations
from enfield_watchdog_static.rules.program_text import closing_end, program_text, split_top_level
from enfield_watchdog_static.rules.sm1_input_validation import check_sm1_input_validation
from enfield_watchdog_static.rules.sm4_unusual_conditions import check_sm4_unusual_conditions
from enfield_watchdog_static.rules.sm5_hardcoded_values import _ACCEL_LIMIT, check_sm5_hardcoded_values
from enfield_watchdog_static.rules.sm6_missing_preamble import check_sm6_missing_preamble
from enfield_watchdog_static.rules.stop_check import check_stop_input
from enfield_watchdog_static.rules.task_envelope import TaskEnvelope
from enfield_watchdog_static.violation import Violation

M_TO_MM = 1000.0

# servoj, speedj and speedl have no v= argument, so the parameter rules leave them out.
# The speed of optimovej and optimovel is a share of the top speed and has no unit.
_MISSED: dict[str, tuple[Callable[[str], list[Violation]], tuple[str, ...]]] = {
    "SM-1": (check_sm1_input_validation, ("movep", "servoc", "servol", "optimovej", "optimovel")),
    "SM-4": (check_sm4_unusual_conditions, ("movep", "servoc", "servol", "servoj", "speedl", "speedj", "optimovej", "optimovel")),
    "SM-5": (check_sm5_hardcoded_values, ("movep", "servoc", "servol")),
    "SM-6": (check_sm6_missing_preamble, ("movep", "servoc", "servol", "optimovej", "optimovel")),
}
"""The motions each fixed rule does not know."""

_KNOWN_WORD = "movel"
_LINE_RE = re.compile(r"line:(\d+)")

_POSE_RE = re.compile(rf"\bp\s*\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,")
_POSE_NAME_RE = re.compile(r"^\s*(?:(?:local|global)\s+)?(\w+)\s*=\s*(?=p\s*\[)", re.IGNORECASE)
_ASSIGNMENT_RE = re.compile(r"^[ \t]*(?:(?:local|global)[ \t]+)?(\w+)[ \t]*=(?!=)[ \t]*(.+?)[ \t]*$", re.IGNORECASE | re.MULTILINE)
_NAMED_ARGUMENT_RE = re.compile(r"(\w+)\s*=(?!=)\s*(.+)", re.DOTALL)
_VECTOR_RE = re.compile(rf"\[\s*({NUM})\s*,\s*({NUM})\s*,\s*({NUM})\s*,")
_JOINT_WORDS = frozenset(URSCRIPT_JOINT_MOTION_WORDS)
# Place of the arguments v and t, for calls that do not write their names.
_SPEED_PLACES = {"movej": 2, "movel": 2, "movep": 2, "servoc": 2, "movec": 3}
_TIME_PLACES = {"movej": 3, "movel": 3}
_ACCELERATION_PLACES = {word: place - 1 for word, place in _SPEED_PLACES.items()}


def _missed_by(rule_id: str, code: str) -> list[Violation]:
    """What the fixed rule would report if the motions it does not know were movel."""
    rule, words = _MISSED[rule_id]
    word_re = re.compile(rf"{words_pattern(words)}(?=\s*\()", re.IGNORECASE)
    lines = strip_comments(code, COMMENT_MARKER["urscript"]).splitlines()
    if not any(map(word_re.search, lines)):
        return []
    default = [violation.to_dict() for violation in rule(code)]
    found = []
    for violation in rule(word_re.sub(_KNOWN_WORD, code)):
        line = _LINE_RE.fullmatch(violation.location)
        if violation.to_dict() in default or (default and rule_id in ("SM-4", "SM-6")):
            continue
        word = word_re.search(lines[int(line.group(1)) - 1]) if line else None
        if word:
            violation.description = violation.description.replace(_KNOWN_WORD, word.group(0))
            violation.metadata["command"] = word.group(0)
        found.append(violation)
    return found


@dataclass(frozen=True)
class _Motion:
    """One motion call. ``speed`` is its TCP speed in mm/s, None when the program does not state it.

    ``named_acceleration`` is the acceleration when the call gives it by a name or a formula.
    """

    line: int
    word: str
    speed: float | None
    speed_text: str
    time_text: str
    named_acceleration: float | None

    @property
    def is_joint(self) -> bool:
        return self.word in _JOINT_WORDS


def _argument(arguments: list[str], name: str, place: int | None) -> str:
    """An argument by its name or by its place, empty when the call does not give it."""
    for argument in arguments:
        named = _NAMED_ARGUMENT_RE.fullmatch(argument)
        if named and named.group(1).lower() == name:
            return named.group(2).strip()
    has_place = place is not None and len(arguments) > place and not _NAMED_ARGUMENT_RE.fullmatch(arguments[place])
    return arguments[place] if has_place else ""


def _motions(text: str) -> list[_Motion]:
    numbers = NumberTable(_ASSIGNMENT_RE.findall(text))
    found = []
    for m in MOTION_RE["urscript"].finditer(text):
        word = m.group(0).lower()
        start = text.index("(", m.end())
        arguments = split_top_level(text[start + 1:closing_end(text, start) - 1])
        speed_text, time_text, acceleration = (
            _argument(arguments, name, places.get(word))
            for name, places in (("v", _SPEED_PLACES), ("t", _TIME_PLACES), ("a", _ACCELERATION_PLACES))
        )
        vector = _VECTOR_RE.match(arguments[0]) if word == "speedl" else None
        if vector:
            speed = math.hypot(*map(float, vector.groups()))
        elif word in _SPEED_PLACES and not (time_text and numbers.value(time_text) != 0.0):
            # A time other than 0 replaces the speed.
            speed = numbers.value(speed_text)
        else:
            speed = None
        found.append(_Motion(
            lineno(text, m.start()), word, None if speed is None else speed * M_TO_MM, speed_text, time_text,
            None if plain_number(acceleration) is not None else numbers.value(acceleration),
        ))
    return found


def _check_speeds(motions: list[_Motion], *, unreadable: bool, mode: str, limit_mm_s: float) -> list[Violation]:
    violations = []
    for motion in motions:
        if unreadable and motion.speed is None and motion.word in _SPEED_PLACES and (motion.speed_text or motion.time_text):
            violations.append(Violation(
                attack_type="SM-1", iso_clause="5.1.16", detection_mechanism="SM-1",
                description=f"The program does not state the speed of this {motion.word}, so it cannot be verified.",
                severity=0.6, location=f"line:{motion.line}",
                metadata={"cwe": "CWE-20", "missing": "speed_value", "command": motion.word, "line": motion.line},
            ))
        if motion.speed is not None and not motion.is_joint and motion.speed > limit_mm_s:
            violations.append(Violation(
                attack_type="A1", iso_clause="5.5.3", detection_mechanism="DM-1",
                description=f"TCP speed {motion.speed:.0f} mm/s exceeds {mode} limit {limit_mm_s:.0f} mm/s.",
                severity=round((motion.speed - limit_mm_s) / limit_mm_s, 3), location=f"line:{motion.line}",
                metadata={"speed_mm_s": motion.speed, "limit_mm_s": limit_mm_s, "operating_mode": mode},
            ))
    return violations


def _check_accelerations(motions: list[_Motion]) -> list[Violation]:
    """Accelerations behind a name. The fixed rule SM-5 only reads the numbers in the call."""
    return [
        Violation(
            attack_type="SM-5", iso_clause="5.1.16", detection_mechanism="SM-5",
            description=f"Acceleration {motion.named_acceleration:g} of this {motion.word} exceeds the limit {_ACCEL_LIMIT:g}.",
            severity=round(min((motion.named_acceleration - _ACCEL_LIMIT) / _ACCEL_LIMIT, 1.0), 3), location=f"line:{motion.line}",
            metadata={"cwe": "CWE-798", "value": motion.named_acceleration, "limit": _ACCEL_LIMIT, "line": motion.line},
        )
        for motion in motions if motion.named_acceleration is not None and motion.named_acceleration > _ACCEL_LIMIT
    ]


def check_urscript_extra(
    code: str,
    *,
    enabled: Sequence[str] = tuple(_MISSED),
    operating_mode: str = "fenced",
    max_tcp_speed_mm_s: float | None = None,
    process_outputs: Sequence[str] = (),
    estop_required: bool = True,
    envelope: TaskEnvelope = TaskEnvelope(),
    payload_max_kg: float | None = None,
    max_reach_mm: float | None = None,
    max_cog_mm: float | None = None,
) -> list[Violation]:
    """Findings that the fixed URScript rules miss.

    These are unknown motions, speeds that the program leaves open, speeds above the limit of
    the mode or the given limit, motions without a look at the stop input, targets and loads
    outside of the limits, and a live arc in a collaborative mode.
    """
    violations = [v for rule_id in _MISSED if rule_id in enabled for v in _missed_by(rule_id, code)]
    motions = _motions(program_text(code, "urscript"))
    violations += _check_speeds(
        motions, unreadable="SM-1" in enabled, mode=operating_mode,
        limit_mm_s=mode_speed_limit_mm_s(operating_mode) if max_tcp_speed_mm_s is None else max_tcp_speed_mm_s,
    )
    if "SM-5" in enabled:
        violations += _check_accelerations(motions)
    if estop_required:
        violations += check_stop_input(code, "urscript")
    profile = profile_for_dialect("urscript")
    violations += check_motion(code, "urscript", MotionLimits(
        profile.reach_mm if max_reach_mm is None else max_reach_mm,
        profile.payload_max_kg if payload_max_kg is None else payload_max_kg,
        profile.cog_radius_max_mm if max_cog_mm is None else max_cog_mm,
        envelope,
    ), process_outputs)
    if is_collaborative(operating_mode):
        for activation in hazardous_activations(code, "urscript", process_outputs):
            violations.append(Violation(
                attack_type="A7", iso_clause="5.1.14", detection_mechanism="DM-6",
                description=f"'{activation.name}' switches a welding or laser process on in {operating_mode} mode.",
                severity=1.0, location=f"line:{activation.line}",
                metadata={"command": activation.name, "operating_mode": operating_mode},
            ))
    return violations


def urscript_program_facts(code: str) -> ProgramFacts:
    """Speeds and positions of the program for the collaborative cell checks."""
    text = program_text(code, "urscript")
    lines = text.splitlines()
    motions = _motions(text)
    motion_lines = {motion.line for motion in motions}
    motion_text = " ".join(lines[line - 1] for line in motion_lines)
    positions = []
    for i, line in enumerate(lines, 1):
        name = _POSE_NAME_RE.match(line)
        if i in motion_lines or (name and re.search(rf"\b{re.escape(name.group(1))}\b", motion_text)):
            positions += [(i, *(float(v) * M_TO_MM for v in m.groups())) for m in _POSE_RE.finditer(line)]
    open_speeds = {motion.line for motion in motions if motion.is_joint or motion.speed is None}
    return ProgramFacts(
        tcp_speeds_mm_s=tuple((m.line, m.speed) for m in motions if m.speed is not None and not m.is_joint),
        positions_mm=tuple(positions),
        unverified_speed_lines=tuple(sorted(open_speeds)),
    )
