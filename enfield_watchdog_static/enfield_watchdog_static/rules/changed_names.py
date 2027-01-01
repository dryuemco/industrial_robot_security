# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Variables that an instruction or a routine may write to, so the text does not tell their value.

RAPID and KRL hand a variable over by reference in many calls. A name in a call counts as
changed, unless the call is known to read only. The input is the program text.
"""

from __future__ import annotations

import re
from collections.abc import Collection, Iterator

from enfield_core.motion_words import RAPID_MOTION_WORDS
from enfield_watchdog_static.rules.program_text import KRL_STATEMENT_START, RAPID_STATEMENT_START, closing_end, split_top_level

_NAME_RE = re.compile(r"(?<![\w.\\$#])[A-Za-z_]\w*")
_CALL_RE = re.compile(r"(?<![\w.$#])([A-Za-z_]\w*)\s*(?=\()")

_RAPID_STATEMENT_RE = re.compile(rf"{RAPID_STATEMENT_START}([A-Za-z_]\w*)\b(?!\s*(?:\{{[^}}]*\}}\s*)?(?:\.\w+)*\s*:=)(?=([^;]*);)", re.I | re.M)
_RAPID_CONSTANT_RE = re.compile(r"\bCONST\s+\w+\s+(\w+)", re.I)
_RAPID_ROUTINE_RE = re.compile(r"\b(?:PROC|FUNC\s+\w+)\s+(\w+)\s*(?=\()", re.I)
_RAPID_WRITTEN_PARAMETER_RE = re.compile(r"\b(?:INOUT|VAR|PERS)\b", re.I)
_RAPID_READS_ONLY = frozenset(word.lower() for word in (
    *RAPID_MOTION_WORDS,
    # Declarations and control words. Calls inside them are looked at on their own.
    "ALIAS", "BACKWARD", "CASE", "CONNECT", "CONST", "DEFAULT", "ELSE", "ELSEIF", "ENDFOR", "ENDFUNC", "ENDIF", "ENDMODULE",
    "ENDPROC", "ENDRECORD", "ENDTEST", "ENDTRAP", "ENDWHILE", "ERROR", "EXIT", "FOR", "FUNC", "GOTO", "IF", "LOCAL", "MODULE",
    "PERS", "PROC", "RAISE", "RECORD", "RETRY", "RETURN", "TASK", "TEST", "TRAP", "TRYNEXT", "UNDO", "VAR", "WHILE",
    # Instructions.
    "AccSet", "ErrWrite", "GripLoad", "PathAccLim", "PDispSet", "PulseDO", "Reset", "Set", "SetAO", "SetDO", "SetGO",
    "SocketSend", "SpeedRefresh", "TPShow", "TPWrite", "VelSet", "WaitDI", "WaitDO", "WaitTime", "WaitUntil", "Write",
    "WorldAccLim",
    # Functions.
    "Abs", "ACos", "ASin", "ATan", "ATan2", "CalcJointT", "CalcRobT", "Cos", "CRobT", "CJointT", "DefFrame", "Dim", "DInput",
    "Distance", "EulerZYX", "Exp", "Max", "Min", "NOrient", "NumToStr", "Offs", "OrientZYX", "PoseInv", "PoseMult", "Pow",
    "Present", "RelTool", "Round", "Sin", "Sqrt", "Tan", "Trunc", "ValToStr",
))

_KRL_CYCLIC_RE = re.compile(rf"{KRL_STATEMENT_START}(?:ANIN|DIGIN)\s+ON\s+([A-Za-z_]\w*)\s*=", re.I)
_KRL_COUNTER_RE = re.compile(rf"{KRL_STATEMENT_START}FOR\s+([A-Za-z_]\w*)\s*=", re.I)
_KRL_ROUTINE_RE = re.compile(r"^\s*(?:GLOBAL\s+)?(?:DEF|DEFFCT\s+\w+(?:\[[^\]]*\])?|EXT|EXTFCT\s+\w+(?:\[[^\]]*\])?)\s+([A-Za-z_]\w*)\s*(?=\()", re.I)
_KRL_INPUT_RE = re.compile(r":\s*IN\s*$", re.I)
_KRL_READS_ONLY = frozenset(word.lower() for word in (
    "AND", "B_AND", "B_EXOR", "B_NOT", "B_OR", "CASE", "ELSE", "EXOR", "FOR", "IF", "NOT", "OR", "RETURN", "SWITCH", "THEN",
    "TO", "UNTIL", "WHILE",
    "ABS", "ACOS", "ATAN2", "BAS", "COS", "CWRITE", "FORWARD", "INVERSE", "PULSE", "SACC_CP", "SACC_JOINT", "SIN", "SQRT",
    "SVEL_CP", "SVEL_JOINT", "TAN",
))


def _names(text: str) -> Iterator[str]:
    return (m.group(0).lower() for m in _NAME_RE.finditer(text))


def _names_in_calls(text: str, reads_only: Collection[str]) -> set[str]:
    """Names between the brackets of every call that may write to them."""
    changed: set[str] = set()
    for m in _CALL_RE.finditer(text):
        if m.group(1).lower() not in reads_only:
            changed.update(_names(text[m.end():closing_end(text, m.end())]))
    return changed


def rapid_changed_names(text: str) -> set[str]:
    """Names that an instruction, a procedure or a function of the module may change."""
    reads_only = set(_RAPID_READS_ONLY)
    for m in _RAPID_ROUTINE_RE.finditer(text):
        # A declaration is no call, and a parameter without one of the three words is a copy.
        if not _RAPID_WRITTEN_PARAMETER_RE.search(text[m.end():closing_end(text, m.end())]):
            reads_only.add(m.group(1).lower())
    changed = _names_in_calls(text, reads_only)
    for m in _RAPID_STATEMENT_RE.finditer(text):
        if m.group(1).lower() not in reads_only:
            changed.update(_names(m.group(2)))
    return changed - {m.group(1).lower() for m in _RAPID_CONSTANT_RE.finditer(text)}


def krl_changed_names(lines: list[str]) -> set[str]:
    """Names that a call may change, and those that the controller changes by itself."""
    reads_only, calls = set(_KRL_READS_ONLY), []
    changed: set[str] = set()
    for line in lines:
        changed.update(m.group(1).lower() for pattern in (_KRL_CYCLIC_RE, _KRL_COUNTER_RE) for m in pattern.finditer(line))
        routine = _KRL_ROUTINE_RE.match(line)
        if routine is None:
            calls.append(line)
            continue
        parameters = line[routine.end() + 1:closing_end(line, routine.end()) - 1]
        if all(map(_KRL_INPUT_RE.search, split_top_level(parameters))):
            reads_only.add(routine.group(1).lower())
    return changed.union(*(_names_in_calls(line, reads_only) for line in calls))
