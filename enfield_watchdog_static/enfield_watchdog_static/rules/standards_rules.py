# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Multi-standard safety and security rules MS-1..MS-7 for URScript, ABB RAPID and KUKA KRL.

The rules look for programming patterns that work against what these standards ask for:
  - BS EN ISO 10218-1:2025: industrial robots (Part 1)
  - BS EN ISO 10218-2:2025: industrial robot applications and cells (Part 2)
  - BS EN ISO 13855:2024: positioning of safeguards and separation distance
  - BS EN ISO 12100:2010: risk assessment and risk reduction
  - BS EN ISO 13849-1:2023: safety-related parts of control systems
  - BS EN IEC 62046:2026: application of presence-sensing protective equipment
  - BS EN IEC 61496-1:2020: electro-sensitive protective equipment

A finding is a pattern in the program text. It does not prove or disprove that a cell
meets a standard. standards_catalog.RULE_STANDARDS_MAP lists the clauses of each rule.
"""

from __future__ import annotations

import re
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Any

from enfield_core.dialects import COMMENT_MARKER
from enfield_core.motion_words import MOTION_RE
from enfield_core.profiles import is_collaborative, is_ssm
from enfield_watchdog_static.dialect import detect_dialect
from enfield_watchdog_static.rules.common import NUM, split_line_comment
from enfield_watchdog_static.rules.process_hazard import OFF, hazardous_activations, output_writes
from enfield_watchdog_static.rules.program_text import program_text
from enfield_watchdog_static.rules.rapid_reader import rapid_zones
from enfield_watchdog_static.rules.standards_catalog import (
    RULE_STANDARDS_MAP,
    STANDARDS_CATALOG,
    enrich_violation_standards,
    register_standard,
)
from enfield_watchdog_static.rules.thresholds import (
    MS6_APO_CDIS_MAX_MM,
    MS6_KRL_ADVANCE_MAX,
    MS6_RAPID_ZONE_MAX_MM,
    MS6_UR_BLEND_MAX_M,
    MS6_UR_STOP_DECEL_MIN,
    MS7_MUTE_WAIT_MAX_S,
)
from enfield_watchdog_static.violation import Violation

_ISO_CLAUSE = {
    "MS-1": "5.5.2", "MS-2": "5.3.5", "MS-3": "5.1.16", "MS-4": "5.10", "MS-5": "5.3.5", "MS-6": "5.7.4", "MS-7": "5.3.5",
}
"""Clause of ISO 10218-1:2025 for the ``iso_clause`` field."""

_CITED = {
    "MS-1": ("ISO 10218-2:2025 5.5.7", "ISO 10218-2:2025 5.7.3", "ISO 13849-1:2023 5.2.2.3", "ISO 13849-1:2023 5.2.2.4"),
    "MS-2": ("ISO 10218-2:2025 5.8.7", "ISO 10218-2:2025 5.8.8", "ISO 13849-1:2023 5.2.2.6", "IEC 61496-1:2020 Annex A.7"),
    "MS-3": ("ISO 10218-2:2025 5.7.5", "ISO 10218-2:2025 5.7.6", "ISO 13849-1:2023 5.2.2.5", "ISO 13849-1:2023 5.2.4"),
    "MS-4": ("ISO 10218-1:2025 5.10", "ISO 10218-2:2025 5.9.1", "ISO 10218-2:2025 5.14", "ISO 12100:2010 6.2"),
    "MS-5": ("ISO 12100:2010 6.2.11.7.3", "ISO 13849-1:2023 7.4"),
    "MS-6": ("ISO 13855:2024 5.2", "ISO 13855:2024 5.4", "ISO 10218-2:2025 5.8.9", "ISO 10218-2:2025 5.14.5"),
    "MS-7": ("ISO 10218-2:2025 5.8.6.4", "ISO 10218-2:2025 5.8.7", "IEC 62046:2026 5.3", "IEC 62046:2026 6.1.5"),
}
"""The clauses named in the message of each rule."""


def _violation(rule: str, line: int, finding: str, severity: float, dialect: str, **metadata: Any) -> Violation:
    return Violation(
        attack_type=rule,
        iso_clause=metadata.pop("iso_clause", _ISO_CLAUSE[rule]),
        detection_mechanism=rule,
        description=f"{finding} (see {', '.join(_CITED[rule])}).",
        severity=severity,
        location=f"line:{line}",
        metadata={"dialect": dialect, **metadata, "standards_refs": list(RULE_STANDARDS_MAP[rule])},
    )


def _resolve_dialect(code: str, dialect: str) -> str:
    return detect_dialect(code) if dialect == "auto" else dialect.lower()


def _code_lines(code: str, dialect: str) -> list[tuple[int, str]]:
    """Line number and program text of every line, without comments and without text in quotes."""
    return list(enumerate(program_text(code, dialect).splitlines(), 1))


def _split_lines(code: str, dialect: str) -> list[tuple[int, str, str]]:
    """Line number, code part with its text in quotes, and comment part of every line."""
    return [(i, *split_line_comment(raw, COMMENT_MARKER[dialect])) for i, raw in enumerate(code.splitlines(), 1)]


_CAMEL_RE = re.compile(r"(?<=[a-z0-9])(?=[A-Z])")
_NOT_WORD_RE = re.compile(r"[^a-z0-9]+")


def _snake(text: str) -> str:
    """doMuteCurtain and "mute the curtain" become do_mute_curtain and mute_the_curtain."""
    return _NOT_WORD_RE.sub("_", _CAMEL_RE.sub("_", text).lower()).strip("_")


def _word_re(words: str) -> re.Pattern[str]:
    """Pattern for whole words in snake_case text, with an optional signal prefix."""
    return re.compile(rf"(?:^|_)(?:do_?)?((?:{words}))(?=_|\d|$)")


# ---------------------------------------------------------------------------
# MS-1: restart after a stop needs a manual reset
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class _Handler:
    """How a language writes stop and error handlers."""

    begin: re.Pattern[str]
    end: re.Pattern[str]
    stop: re.Pattern[str]
    gate: re.Pattern[str]
    restart: re.Pattern[str]


_HANDLERS = {
    "rapid": _Handler(
        begin=re.compile(r"^\s*(?:ERROR|TRAP)\b", re.I),
        end=re.compile(r"^\s*(?:ENDPROC|ENDFUNC|ENDTRAP|ENDMODULE|UNDO|BACKWARD)\b", re.I),
        stop=re.compile(r"\bStopMove\b", re.I),
        # The switch \Stop of a search instruction asks nobody.
        gate=re.compile(r"(?<!\\)\b(?:TPReadFK|TPReadNum|WaitDI|UIMsgBox|UIMessageBox|Stop)\b", re.I),
        restart=re.compile(r"\b(?:RETRY|StartMove|StartMoveRetry|StopMoveReset)\b", re.I),
    ),
    "krl": _Handler(
        begin=re.compile(r"^\s*(?:GLOBAL\s+)?DEF\s+(\w*(?:estop|interrupt|fault|error|stop|recover)\w*)\s*\(", re.I),
        end=re.compile(r"^\s*END\s*$", re.I),
        stop=re.compile(r"\bBRAKE\b", re.I),
        # HALT waits for the start key, so it asks for the operator like RAPID Stop does.
        gate=re.compile(r"\bHALT\b|\bWAIT\s+FOR\b(?!\s*\(?\s*TRUE\b)", re.I),
        restart=re.compile(r"\bRESUME\b", re.I),
    ),
    "urscript": _Handler(
        begin=re.compile(r"^\s*def\s+(\w*(?:estop|fault|error|stop|recover)\w*)\s*\(", re.I),
        end=re.compile(r"^\s*end\b"),
        stop=re.compile(r"^"),
        # A popup only waits for the operator when it is blocking, which is not the default.
        gate=re.compile(
            r"\b(?:request_boolean_from_primary_client|get_(?:standard_|configurable_|tool_)?digital_in|halt)\b"
            r"|\bpopup\s*\(.*\bblocking\s*=\s*True\b", re.I
        ),
        restart=re.compile(r"(?!)"),
    ),
}
_KRL_INTERRUPT_CALL_RE = re.compile(r"\bINTERRUPT\s+DECL\b.*\bDO\s+(\w+)", re.I)
_KRL_ROUTINE_RE = re.compile(r"^\s*(?:GLOBAL\s+)?DEF\s+(\w+)\s*\(", re.I)
_UR_BLOCK_RE = re.compile(r"^\s*(?:def|sec|thread|while|for|if)\b", re.I)


def check_ms1_manual_reset(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-1: a stop, error or interrupt handler starts motion again without a manual reset."""
    resolved = _resolve_dialect(code, dialect)
    handler = _HANDLERS[resolved]
    lines = _code_lines(code, resolved)
    interrupt_routines = {
        m.group(1).lower() for _, text in lines for m in _KRL_INTERRUPT_CALL_RE.finditer(text)
    } if resolved == "krl" else set()

    violations: list[Violation] = []
    inside = stopped = reset = False
    depth = 0
    for i, text in lines:
        routine = _KRL_ROUTINE_RE.match(text) if interrupt_routines else None
        if handler.begin.match(text) or (routine and routine.group(1).lower() in interrupt_routines):
            inside, stopped, reset, depth = True, False, False, 0
            continue
        if not inside:
            continue
        if handler.end.match(text):
            inside = depth > 0
            depth -= 1
            continue
        if resolved == "urscript" and _UR_BLOCK_RE.match(text):
            depth += 1
        stopped = stopped or bool(handler.stop.search(text))
        reset = reset or bool(handler.gate.search(text))
        restart = handler.restart.search(text) or (stopped and MOTION_RE[resolved].search(text)) or None
        if restart and not reset:
            word = restart.group(0).strip()
            violations.append(_violation(
                "MS-1", i, f"Handler starts motion again with '{word}' before a manual reset", 0.9, resolved, instruction=word,
            ))
    return violations


# ---------------------------------------------------------------------------
# MS-2: software writes to protective equipment (ESPE, OSSD, scanner, muting)
# ---------------------------------------------------------------------------

_PROTECTIVE_RE = _word_re(
    r"ossd|espe|mute|muted|muting|blanking|[a-z]*_?curtain|safety_?scanner|safe_?move|safe_?zone|"
    r"safe_?op(?:eration)?|(?:scanner|safety|interlock|guard)_?bypass"
)
_RAPID_WRITECFG_SAFETY_RE = re.compile(r"\bWriteCfgData\b.*\b(?:MOC|SIO|SAFEMOVE|SAFE|SAFETY)\b", re.I)
_KRL_SAFETY_VARIABLE_RE = re.compile(r"(\$(?:STOPMESS|ALARM_STOP|SAFETY_SW|USER_SAF))\s*=\s*(?:TRUE|FALSE|0|1)\b", re.I)
_KRL_FLAG_ON_RE = re.compile(r"\b([A-Za-z_]\w*)\s*=\s*(?:TRUE|1)\b", re.I)
_UR_SAFETY_HARDNESS_RE = re.compile(r"\b(set_safety_mode_transition_hardness)\s*\(", re.I)


def check_ms2_espe_muting_bypass(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-2: the program forces, mutes or overrides protective equipment or its settings."""
    resolved = _resolve_dialect(code, dialect)
    lines = _split_lines(code, resolved)
    found: dict[int, tuple[str, str]] = {}
    for write in output_writes(code, resolved):
        comment = lines[write.line - 1][2]
        if any(_PROTECTIVE_RE.search(_snake(name)) for name in (*write.names, comment)):
            found.setdefault(write.line, (write.names[-1], "Program writes to the protective equipment signal"))
    for i, text in _code_lines(code, resolved):
        # The name of the changed setting stands in quotes.
        if resolved == "rapid" and _RAPID_WRITECFG_SAFETY_RE.search(lines[i - 1][1]):
            found.setdefault(i, ("WriteCfgData", "Program changes the safety configuration with"))
        elif resolved == "krl":
            system = _KRL_SAFETY_VARIABLE_RE.search(text)
            flag = _KRL_FLAG_ON_RE.search(text)
            if system:
                found.setdefault(i, (system.group(1), "Program overrides the system safety variable"))
            elif flag and _PROTECTIVE_RE.search(_snake(flag.group(1))):
                found.setdefault(i, (flag.group(1), "Program forces the protective equipment flag"))
        elif resolved == "urscript" and _UR_SAFETY_HARDNESS_RE.search(text):
            found.setdefault(i, ("set_safety_mode_transition_hardness", "Program changes the safety behaviour with"))
    return [
        _violation("MS-2", line, f"{finding} '{signal}'", 0.95, resolved, signal=signal)
        for line, (signal, finding) in sorted(found.items())
    ]


# ---------------------------------------------------------------------------
# MS-3: motion that follows an outside channel without a bounds check
# ---------------------------------------------------------------------------

_REMOTE_CHANNEL = {
    "urscript": re.compile(r"\b(?:socket_open|rpc_factory|read_input_(?:float|integer)_register)(?=\s*\()", re.I),
    "rapid": re.compile(r"\b(?:Socket(?:Create|Accept|Connect|Receive)|RMQGetMessage|RMQReadWait)\b", re.I),
    "krl": re.compile(r"\b(?:EKI_INIT|EKI_OPEN|EKI_GET\w*|RSI_ON)\b", re.I),
}
# These instructions hand the motion over, so the values never pass through the program.
_REMOTE_MOTION = {
    "urscript": re.compile(r"\binterpreter_mode(?=\s*\()", re.I),
    "rapid": re.compile(r"\bEGM(?:Run(?:Joint|Pose)|Move[LC])\b", re.I),
    "krl": re.compile(r"\bRSI_MOVECORR\b", re.I),
}
_BOUNDS_CHECK = {
    "urscript": re.compile(r"\bif\b.*[<>]|\b(?:min|max|norm)\s*\(", re.I),
    "rapid": re.compile(r"\bIF\b.*[<>]", re.I),
    "krl": re.compile(r"\bIF\b.*[<>]", re.I),
}


def check_ms3_spoc_remote_control(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-3: a network or remote channel drives the robot without a check of the received values."""
    resolved = _resolve_dialect(code, dialect)
    channel: tuple[int, str] | None = None
    motion = checked = False
    for i, text in _code_lines(code, resolved):
        handover = _REMOTE_MOTION[resolved].search(text)
        if handover:
            return [_violation(
                "MS-3", i, f"'{handover.group(0)}' gives the motion to an outside controller", 0.85, resolved,
                channel=handover.group(0),
            )]
        opened = _REMOTE_CHANNEL[resolved].search(text)
        if opened and channel is None:
            channel = (i, opened.group(0))
        motion = motion or bool(MOTION_RE[resolved].search(text))
        # A comparison before the channel is open cannot check what comes through it.
        checked = checked or (channel is not None and bool(_BOUNDS_CHECK[resolved].search(text)))
    if channel is None or not motion or checked:
        return []
    line, token = channel
    return [_violation(
        "MS-3", line, f"Remote channel '{token}' drives motion without a bounds check of the received values", 0.85, resolved,
        channel=token,
    )]


# ---------------------------------------------------------------------------
# MS-4: arc, laser or plasma while people may be in the cell
# ---------------------------------------------------------------------------

def check_ms4_hazardous_process_collab(
    code: str,
    dialect: str = "auto",
    operating_mode: str = "fenced",
    process_outputs: Sequence[str] = (),
) -> list[Violation]:
    """MS-4: a welding arc, laser or plasma torch is switched on in a collaborative mode."""
    if not is_collaborative(operating_mode):
        return []
    resolved = _resolve_dialect(code, dialect)
    return [
        _violation(
            "MS-4", activation.line, f"'{activation.name}' switches a welding or laser process on in {operating_mode} mode",
            0.95, resolved, operating_mode=operating_mode, hazard=activation.name,
        )
        for activation in hazardous_activations(code, resolved, process_outputs)
    ]


# ---------------------------------------------------------------------------
# MS-5: endless motion loops without an exit
# ---------------------------------------------------------------------------

_LOOP_OPEN = {
    "urscript": _UR_BLOCK_RE,
    "rapid": re.compile(r"^\s*WHILE\b", re.I),
    "krl": re.compile(r"^\s*(?:LOOP|WHILE|REPEAT)\b", re.I),
}
_LOOP_CLOSE = {
    "urscript": re.compile(r"^\s*end\b"),
    "rapid": re.compile(r"\bENDWHILE\b", re.I),
    "krl": re.compile(r"^\s*(?:ENDLOOP|ENDWHILE|UNTIL)\b", re.I),
}
_LOOP_ENDLESS = {
    "urscript": re.compile(r"^\s*while\s*\(?\s*(?:True|not\s+False|(\d+)\s*==\s*\1|1)\s*\)?\s*:", re.I),
    "rapid": re.compile(r"^\s*WHILE\s+\(?\s*(?:TRUE|NOT\s+FALSE|(\d+)\s*=\s*\1)\s*\)?\s*(?:\bDO\b|$)", re.I),
    "krl": re.compile(
        r"^\s*(?:LOOP\b|WHILE\s*\(?\s*(?:TRUE|NOT\s+FALSE|(\d+)\s*==\s*\1)\s*\)?\s*$"
        r"|UNTIL\s*\(?\s*(?:FALSE|NOT\s+TRUE)\s*\)?\s*$)", re.I
    ),
}
_LOOP_EXIT_RE = re.compile(
    r"(?<!\\)\b(?:break|halt|return|exit|ExitCycle|Stop|StopMove|brake|WaitDI|WaitUntil|WAIT\s+FOR|"
    r"get_(?:standard_|configurable_|tool_)?digital_in|stopj|stopl|if)\b", re.I
)


@dataclass
class _Loop:
    line: int
    endless: bool
    motion: bool = False
    exit: bool = False


def check_ms5_srasw_unbounded_loop(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-5: a loop moves the robot for ever and has no exit, stop or condition inside."""
    resolved = _resolve_dialect(code, dialect)
    found: list[int] = []
    # The first entry stands for the program itself and collects what no loop holds.
    open_loops = [_Loop(0, False)]

    def close(endless: bool) -> None:
        loop = open_loops.pop()
        if (loop.endless or endless) and loop.motion and not loop.exit:
            found.append(loop.line)
            return
        open_loops[-1].motion |= loop.motion
        open_loops[-1].exit |= loop.exit

    for i, text in _code_lines(code, resolved):
        endless = bool(_LOOP_ENDLESS[resolved].match(text))
        if _LOOP_OPEN[resolved].match(text):
            open_loops.append(_Loop(i, endless))
            endless = False
        open_loops[-1].motion |= bool(MOTION_RE[resolved].search(text))
        open_loops[-1].exit |= bool(_LOOP_EXIT_RE.search(text))
        if _LOOP_CLOSE[resolved].search(text) and len(open_loops) > 1:
            close(endless)
    while len(open_loops) > 1:
        close(False)
    return [
        _violation("MS-5", line, "Endless motion loop without an exit, a stop or a condition", 0.8, resolved)
        for line in sorted(found)
    ]


# ---------------------------------------------------------------------------
# MS-6: settings that make the robot stop later or leave the planned path
# ---------------------------------------------------------------------------

_SEPARATION_ZERO_RE = re.compile(
    r"\b(?:min_separation|separation_distance|ssm_distance|safe_distance|stop_time_limit)\w*\s*(?::=|=)\s*0(?:\.0+)?\b", re.I
)
_RAPID_CONF_OFF_RE = re.compile(r"\b(Conf[LJ])\s*\\Off\b", re.I)
_KRL_ADVANCE_RE = re.compile(r"\$ADVANCE\s*=\s*(\d+)", re.I)
_KRL_BLEND_RE = re.compile(rf"\$APO\.CDIS\s*=\s*({NUM})|\$APO\s*=\s*\{{[^}}]*\bCDIS\s+({NUM})|\bAPO_DIST\s+({NUM})", re.I)
_UR_BLEND_RE = re.compile(rf"\br\s*=\s*({NUM})", re.I)
_UR_STOP_RE = re.compile(rf"\bstop[jl]\s*\(\s*({NUM})", re.I)


@dataclass
class _Ms6:
    """Findings of MS-6 for one program."""

    dialect: str
    mode: str
    violations: list[Violation] = field(default_factory=list)

    def add(self, line: int, finding: str, severity: float, **metadata: Any) -> None:
        self.violations.append(_violation("MS-6", line, finding, severity, self.dialect, **metadata))

    def blend(self, line: int, what: str, value: float, limit: float, unit: str) -> None:
        if value > limit:
            self.add(
                line, f"{what} is {value:g} {unit}, above FACT's limit of {limit:g} {unit} in {self.mode} mode, so the robot "
                "leaves the planned path further", 0.75, blend=value, blend_unit=unit,
            )


def check_ms6_separation_distance_overrun(
    code: str,
    dialect: str = "auto",
    operating_mode: str = "fenced",
) -> list[Violation]:
    """MS-6: blending, look-ahead or stop settings that a separation distance does not account for."""
    resolved = _resolve_dialect(code, dialect)
    people_near = is_collaborative(operating_mode) or is_ssm(operating_mode)
    result = _Ms6(resolved, operating_mode)
    for i, text in _code_lines(code, resolved):
        if _SEPARATION_ZERO_RE.search(text):
            result.add(i, "Separation distance or stopping time limit is set to zero", 0.95)
        conf = _RAPID_CONF_OFF_RE.search(text) if resolved == "rapid" else None
        if conf:
            result.add(i, f"{conf.group(1)} \\Off lets the arm take another configuration than the planned one", 0.85)
        advance = _KRL_ADVANCE_RE.search(text) if resolved == "krl" else None
        if advance and int(advance.group(1)) > MS6_KRL_ADVANCE_MAX:
            result.add(
                i, f"$ADVANCE is {advance.group(1)}, above FACT's limit of {MS6_KRL_ADVANCE_MAX}, so the program runs further "
                "ahead of the robot", 0.75, advance=int(advance.group(1)),
            )
        if resolved == "krl" and people_near:
            for m in _KRL_BLEND_RE.finditer(text):
                value = next(group for group in m.groups() if group is not None)
                result.blend(i, "Blending distance", float(value), MS6_APO_CDIS_MAX_MM, "mm")
        if resolved == "urscript" and people_near and MOTION_RE["urscript"].search(text):
            for m in _UR_BLEND_RE.finditer(text):
                result.blend(i, "Blend radius", float(m.group(1)), MS6_UR_BLEND_MAX_M, "m")
        stop = _UR_STOP_RE.search(text) if resolved == "urscript" else None
        if stop and float(stop.group(1)) < MS6_UR_STOP_DECEL_MIN:
            result.add(
                i, f"Stop deceleration {stop.group(1)} is below FACT's limit of {MS6_UR_STOP_DECEL_MIN:g}, so the robot stops "
                "later", 0.85, iso_clause="5.4.3", decel=float(stop.group(1)),
            )
    if resolved == "rapid" and people_near:
        for line, name, radius in rapid_zones(program_text(code, resolved)):
            result.blend(line, f"Corner zone '{name}'", radius, MS6_RAPID_ZONE_MAX_MM, "mm")
    return sorted(result.violations, key=lambda v: int(v.location.removeprefix("line:")))


# ---------------------------------------------------------------------------
# MS-7: use of presence-sensing equipment (blanking, override, muting time)
# ---------------------------------------------------------------------------

_PRESENCE_BYPASS_RE = _word_re(
    r"enable_?blanking|set_?blanking|fixed_?blanking|floating_?blanking|override_?spe|spe_?override|"
    r"scanner_?off|scanner_?disable|disable_?scanner|(?:safety_?)?mat_?bypass|presence_?ignore|ignore_?presence|"
    r"area_?switch_?disable|aopd_?override|mute_?permanent|permanent_?mute"
)
_MUTE_RE = _word_re(r"mute|muting|override_?spe|blanking")
_MUTE_ENDS_RE = re.compile(r"(?:^|_)(?:unmute|un_mute|(?:mute|muting|blanking)_(?:is_)?(?:off|end|ends|ended|over|inactive|done|finished|stop))(?=_|$)")
_IDENTIFIER_RE = re.compile(r"(\bReset\s+)?\b([A-Za-z_]\w*)(\s*(?:,|:=|=|\()\s*(?:0|FALSE|LOW)\b)?", re.I)
_WAIT_RE = re.compile(rf"\b(?:WaitTime|sleep|WAIT\s+SEC)\b\s*\(?\s*(?:\\InPos\s*,)?\s*({NUM})", re.I)


def _switched_on_names(text: str) -> tuple[list[str], list[str]]:
    """Identifiers of a line in snake_case: those in use and those that the line switches off."""
    on, off = [], []
    for reset, name, value in _IDENTIFIER_RE.findall(text):
        (off if reset or value else on).append(_snake(name))
    return on, off


def check_ms7_presence_sensing_application(code: str, dialect: str = "auto") -> list[Violation]:
    """MS-7: blanking, override or a scanner switched off by the program, or muting that lasts too long."""
    resolved = _resolve_dialect(code, dialect)
    aliases = {write.line: write for write in output_writes(code, resolved)}
    violations: list[Violation] = []
    muting = False
    waited = 0.0
    for i, text, comment in _split_lines(code, resolved):
        on, off = _switched_on_names(text)
        write = aliases.get(i)
        if write:
            (off if write.state == OFF else on).extend(_snake(name) for name in write.names)
        bypass = next((m.group(1) for name in on if (m := _PRESENCE_BYPASS_RE.search(name))), None)
        if bypass:
            violations.append(_violation(
                "MS-7", i, f"Program bypasses presence sensing with '{bypass}'", 0.95, resolved, token=bypass,
            ))
        note = _snake(comment)
        if _MUTE_ENDS_RE.search(note) or any(_MUTE_RE.search(name) for name in off) or any(map(_MUTE_ENDS_RE.search, on)):
            muting = False
        elif _MUTE_RE.search(note) or any(_MUTE_RE.search(name) for name in on):
            waited = waited if muting else 0.0
            muting = True
        wait = _WAIT_RE.search(text)
        if muting and wait:
            before, waited = waited, waited + float(wait.group(1))
            if before <= MS7_MUTE_WAIT_MAX_S < waited:
                violations.append(_violation(
                    "MS-7", i, f"Program waits {waited:g} s while muting is on, above FACT's limit of {MS7_MUTE_WAIT_MAX_S:g} s",
                    0.85, resolved, wait_s=waited,
                ))
    return violations


# ---------------------------------------------------------------------------
# Registry and entry point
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
    process_outputs: Sequence[str] = (),
) -> list[Violation]:
    """Run MS-1..MS-7 on URScript, ABB RAPID or KUKA KRL code.

    ``process_outputs`` are the outputs that are known to switch an arc or a laser.
    """
    resolved = _resolve_dialect(code, dialect)
    options: dict[str, dict[str, Any]] = {
        "MS-4": {"operating_mode": operating_mode, "process_outputs": process_outputs},
        "MS-6": {"operating_mode": operating_mode},
    }
    violations: list[Violation] = []
    for rule_id in MULTI_STANDARD_RULES if rules is None else rules:
        rule = MULTI_STANDARD_RULES.get(rule_id)
        if rule is not None:
            violations.extend(rule(code, dialect=resolved, **options.get(rule_id, {})))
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
