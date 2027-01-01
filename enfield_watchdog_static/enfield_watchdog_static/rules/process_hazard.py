# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Finds the places where a program switches a welding arc, a laser or a plasma torch on.

A process can be started by its own instruction (ArcLStart, ARC_ON) or by a plain digital
output. For a plain output the meaning comes, in this order, from the Task IR, from the
name of the signal, and from the comment next to it. Switching off never counts. A value
that the program does not state counts as on.
"""

from __future__ import annotations

import re
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import Any

from enfield_core.dialects import COMMENT_MARKER, RAPID_DO_PREFIX
from enfield_core.krl_cell import load_cell
from enfield_core.motion_words import RAPID_ARC_WORDS, RAPID_SPOT_WORDS, words_pattern
from enfield_watchdog_static.rules.common import lineno, split_line_comment, strip_comments
from enfield_watchdog_static.rules.numbers import plain_number, without_outer_brackets
from enfield_watchdog_static.rules.process_words import (
    call_starts_process,
    call_stops_process,
    comment_says_dry_run,
    comment_starts_process,
    name_words,
    says_another_thing,
    signal_drives_process,
)
from enfield_watchdog_static.rules.program_text import (
    KRL_STATEMENT_START,
    RAPID_STATEMENT_START,
    closing_end,
    program_text,
    split_top_level,
    value_at,
)
from enfield_watchdog_static.rules.task_reader import process_commands

ON, OFF, UNKNOWN = "on", "off", "unknown"

_ON_VALUES = frozenset({"true", "high", "edge"})
_OFF_VALUES = frozenset({"false", "low"})

_IDENT = r"[A-Za-z_]\w*"

# The text up to the semicolon is only looked at, because lines such as PROC main() have no semicolon.
_RAPID_STATEMENT_RE = re.compile(
    rf"{RAPID_STATEMENT_START}({_IDENT})\b(?!\s*(?:\.\w+)*\s*:=)(?=([^;]*);)", re.IGNORECASE | re.MULTILINE
)
_RAPID_PROCESS_RE = re.compile(words_pattern((*RAPID_ARC_WORDS, *RAPID_SPOT_WORDS)), re.IGNORECASE)
_RAPID_WELD_START_RE = re.compile(r"Arc(?:Adapt|Calc)?[LC][12]?Start", re.IGNORECASE)
_RAPID_WELD_END_RE = re.compile(r"Arc(?:Adapt|Calc)?[LC][12]?End", re.IGNORECASE)
_BY_CALL = "a process instruction"
_RAPID_TRIGGER_RE = re.compile(rf"\\[DGA]Op\s*:=\s*({_IDENT})\s*,\s*([^,\\]+)", re.IGNORECASE)
_RAPID_ALIAS_RE = re.compile(rf"\bAliasIO\s+({_IDENT})\s*,\s*({_IDENT})\s*;", re.IGNORECASE)
_RAPID_VALUE_WRITES = frozenset({"setdo", "setgo", "setao"})
_RAPID_MOVE_WRITE_RE = re.compile(r"Move[LJC][DGA]O", re.IGNORECASE)

_KRL_PORT_RE = re.compile(r"\$(ANOUT|OUT)(?:_C)?\s*(?=\[)", re.IGNORECASE)
_KRL_SIGNAL_RE = re.compile(rf"^\s*(?:(?:GLOBAL|DECL)\s+)*SIGNAL\s+({_IDENT})\s+(?=\$)", re.IGNORECASE)
_KRL_EQUALS_RE = re.compile(r"\s*=(?!=)\s*")
_PULSE_RE = re.compile(r"\bpulse", re.IGNORECASE)
_KRL_PULSE_RE = re.compile(r"\bPULSE\s*(?=\()", re.IGNORECASE)
_KRL_ASSIGNMENT_RE = re.compile(rf"{KRL_STATEMENT_START}({_IDENT})\s*=(?!=)\s*", re.IGNORECASE)
_KRL_PRIORITY_RE = re.compile(r"\s+PRIO\s*=.*$", re.IGNORECASE)
_KRL_CALL_RE = re.compile(rf"{KRL_STATEMENT_START}({_IDENT})\b(?!\s*[=\[.])", re.IGNORECASE)
_KRL_DECLARATION_RE = re.compile(
    r"^\s*(?:GLOBAL\s+)?(?:DEF|DEFFCT|EXT|EXTFCT|DECL|GLOBAL|SIGNAL|BOOL|INT|REAL|CHAR)\b([^=]*)", re.IGNORECASE
)

_UR_OUTPUT_RE = re.compile(
    r"\b(?:set_(?:standard_|configurable_|tool_)?(?:digital|analog)_out|modbus_set_output_(?:signal|register)"
    r"|write_output_(?:boolean|integer|float)_register)\s*(?=\()",
    re.IGNORECASE,
)
_UR_ARGUMENT_NAME_RE = re.compile(r"^\w+\s*=(?!=)\s*")
_UR_CALL_RE = re.compile(rf"(?<!def\s)\b({_IDENT})\s*\(", re.IGNORECASE)


@dataclass(frozen=True)
class OutputWrite:
    """One write to an output. ``names`` are its name and every alias the program gives it."""

    line: int
    output: str
    state: str
    names: tuple[str, ...] = ()


@dataclass(frozen=True)
class Activation:
    line: int
    name: str


def _state(value: str) -> str:
    text = without_outer_brackets(value).lower()
    number = plain_number(text)
    if number is not None:
        return ON if number else OFF
    return ON if text in _ON_VALUES else OFF if text in _OFF_VALUES else UNKNOWN


# ---------------------------------------------------------------------------
# Output writes per language. ``clean`` is the code without comments, ``text``
# is the same without the text in quotes, see program_text.py.
# ---------------------------------------------------------------------------

def _rapid_statements(text: str) -> list[tuple[int, str, str]]:
    return [(lineno(text, m.start(1)), m.group(1), m.group(2)) for m in _RAPID_STATEMENT_RE.finditer(text)]


def _rapid_writes(clean: str, text: str) -> list[OutputWrite]:
    aliases: dict[str, set[str]] = {}
    for m in _RAPID_ALIAS_RE.finditer(text):
        a, b = m.group(1), m.group(2)
        aliases.setdefault(a.lower(), set()).add(b)
        aliases.setdefault(b.lower(), set()).add(a)

    def write(line: int, name: str, state: str) -> OutputWrite:
        return OutputWrite(line, name, state, (name, *sorted(aliases.get(name.lower(), ()))))

    writes = []
    for line, word, parameters in _rapid_statements(text):
        low = word.lower()
        arguments = [part.strip() for part in parameters.split(",")]
        if low in ("set", "reset"):
            writes.append(write(line, arguments[0], ON if low == "set" else OFF))
        elif low in ("pulsedo", "invertdo"):
            writes.append(write(line, arguments[-1].split()[-1] if arguments[-1] else "", ON if low == "pulsedo" else UNKNOWN))
        elif (low in _RAPID_VALUE_WRITES or _RAPID_MOVE_WRITE_RE.fullmatch(word)) and len(arguments) >= 2:
            writes.append(write(line, arguments[-2].split()[-1] if arguments[-2] else "", _state(arguments[-1])))
        elif low.startswith("trigg"):
            writes.extend(write(line, m.group(1), _state(m.group(2))) for m in _RAPID_TRIGGER_RE.finditer(parameters))
    return writes


def _krl_port(line: str, m: re.Match[str]) -> tuple[str, int]:
    """Output of ``$OUT[n]`` or ``$ANOUT[n]`` and the position behind it."""
    end = closing_end(line, m.end())
    index = line[m.end() + 1:end - 1].strip()
    return (index if m.group(1).upper() == "OUT" else f"$ANOUT[{index}]"), end


def _krl_value(line: str, start: int) -> str:
    return _state(_KRL_PRIORITY_RE.sub("", value_at(line, start)))


def _krl_writes(clean: str, text: str) -> list[OutputWrite]:
    signals: dict[str, tuple[str, str]] = {}
    declared: set[str] = set()
    lines = text.splitlines()
    for line in lines:
        signal, declaration = _KRL_SIGNAL_RE.match(line), _KRL_DECLARATION_RE.match(line)
        port = _KRL_PORT_RE.match(line, signal.end()) if signal else None
        if signal and port:
            signals[signal.group(1).lower()] = (signal.group(1), _krl_port(line, port)[0])
        elif declaration:
            declared.update(name.lower() for name in re.findall(_IDENT, declaration.group(1)))

    by_output: dict[str, list[str]] = {}
    for name, output in signals.values():
        by_output.setdefault(output.lower(), []).append(name)

    def write(line: int, output: str, state: str) -> OutputWrite:
        return OutputWrite(line, output, state, (output, *by_output.get(output.lower(), ())))

    writes = []
    for i, line in enumerate(lines, 1):
        if _KRL_DECLARATION_RE.match(line):
            continue
        for m in _KRL_PORT_RE.finditer(line):
            output, end = _krl_port(line, m)
            if equals := _KRL_EQUALS_RE.match(line, end):
                writes.append(write(i, output, _krl_value(line, equals.end())))
        for m in _KRL_PULSE_RE.finditer(line):
            arguments = split_top_level(line[m.end() + 1:closing_end(line, m.end()) - 1])
            port = _KRL_PORT_RE.match(arguments[0])
            output = _krl_port(arguments[0], port)[0] if port else signals.get(arguments[0].lower(), (arguments[0],) * 2)[1]
            writes.append(write(i, output, _state(arguments[1]) if len(arguments) > 1 else UNKNOWN))
        for m in _KRL_ASSIGNMENT_RE.finditer(line):
            name, state = m.group(1), _krl_value(line, m.end())
            if name.lower() in signals:
                writes.append(write(i, signals[name.lower()][1], state))
            elif name.lower() not in declared and state == ON and signal_drives_process(name_words(name)):
                # Nothing in this file declares the name, so it can be a signal of $config.dat.
                writes.append(OutputWrite(i, name, state, (name,)))
    return writes


def _urscript_writes(clean: str, text: str) -> list[OutputWrite]:
    writes = []
    for i, (clean_line, line) in enumerate(zip(clean.splitlines(), text.splitlines()), 1):
        for m in _UR_OUTPUT_RE.finditer(line):
            # A Modbus signal has its name in quotes.
            arguments = split_top_level(clean_line[m.end() + 1:closing_end(line, m.end()) - 1])
            values = [_UR_ARGUMENT_NAME_RE.sub("", argument) for argument in arguments]
            output = values[0].strip("\"'")
            writes.append(OutputWrite(i, output, _state(values[1]) if len(values) > 1 else UNKNOWN, (output,)))
    return writes


_WRITES = {"rapid": _rapid_writes, "krl": _krl_writes, "urscript": _urscript_writes}


def output_writes(code: str, dialect: str) -> list[OutputWrite]:
    """Every write to a digital, group or analog output, in the order of the text."""
    return _WRITES[dialect](strip_comments(code, COMMENT_MARKER[dialect]), program_text(code, dialect))


# ---------------------------------------------------------------------------
# Where the process starts
# ---------------------------------------------------------------------------

def _comments_by_line(code: str, dialect: str, io_lines: set[int]) -> dict[int, list[str]]:
    """Comments that belong to each output line: its own and the block directly above a run of outputs."""
    parts = [split_line_comment(line, COMMENT_MARKER[dialect]) for line in code.splitlines()]
    found: dict[int, list[str]] = {}
    block: list[str] = []
    for i, (text, comment) in enumerate(parts, 1):
        if not text.strip():
            if comment:
                block = [*block, comment] if i > 1 and not parts[i - 2][0].strip() else [comment]
            else:
                block = []
            continue
        if i not in io_lines:
            block = []
            continue
        found[i] = [comment] if name_words(comment) else list(block)
    return found


def _calls(text: str, dialect: str) -> Iterable[tuple[int, str]]:
    """Process instructions and routine calls whose name says that the process starts."""
    for line, word in _called_words(text, dialect):
        if (dialect == "rapid" and _RAPID_PROCESS_RE.fullmatch(word)) or call_starts_process(name_words(word)):
            yield line, word


def _called_words(text: str, dialect: str) -> Iterable[tuple[int, str]]:
    if dialect == "rapid":
        yield from ((line, word) for line, word, _ in _rapid_statements(text))
        return
    call_re = _KRL_CALL_RE if dialect == "krl" else _UR_CALL_RE
    for i, line in enumerate(text.splitlines(), 1):
        if dialect == "krl" and _KRL_DECLARATION_RE.match(line):
            continue
        yield from ((i, m.group(1)) for m in call_re.finditer(line))


def _label(output: str) -> str:
    return f"output {output}" if output.isdigit() else output


def hazardous_activations(code: str, dialect: str, process_outputs: Sequence[str] = ()) -> list[Activation]:
    """Lines that switch an arc, laser or plasma torch on.

    ``process_outputs`` names the outputs that are known to drive the process, see
    :func:`task_process_outputs`. They count whatever their name or comment says.
    """
    found = {(line, name): None for line, name in _calls(program_text(code, dialect), dialect)}
    for write in _process_writes(code, dialect, output_writes(code, dialect), process_outputs):
        found[(write.line, _label(write.output))] = None
    return [Activation(line, name) for line, name in sorted(found)]


def _process_writes(code: str, dialect: str, writes: list[OutputWrite], process_outputs: Sequence[str]) -> list[OutputWrite]:
    """The writes that can switch the process on."""
    known = {output.lower() for output in process_outputs}
    comments = _comments_by_line(code, dialect, {write.line for write in writes})
    found = []
    for write in writes:
        words = [name_words(name) for name in write.names]
        by_name = write.output.lower() in known or any(map(signal_drives_process, words))
        by_comment = not any(map(says_another_thing, words)) and _said_by_comment(comments.get(write.line, []))
        if write.state != OFF and (by_name or by_comment):
            found.append(write)
    return found


def process_switches(code: str, dialect: str, process_outputs: Sequence[str] = ()) -> dict[int, tuple[str, bool]]:
    """Lines that switch the process, each with what it switches and whether that is on behind the line.

    A pulse ends by itself, so it is no switch.
    """
    text = program_text(code, dialect)
    lines = text.splitlines()
    found = {}
    for line, word in _called_words(text, dialect):
        is_on = bool(_RAPID_WELD_START_RE.fullmatch(word)) or call_starts_process(name_words(word))
        if is_on or _RAPID_WELD_END_RE.fullmatch(word) or call_stops_process(name_words(word)):
            found[line] = (_BY_CALL, is_on)
    writes = output_writes(code, dialect)
    drives = {write.output.lower() for write in _process_writes(code, dialect, writes, process_outputs)}
    for write in writes:
        if write.output.lower() in drives and not _PULSE_RE.search(lines[write.line - 1]):
            found[write.line] = (_label(write.output), write.state == ON)
    return found


def _said_by_comment(comments: list[str]) -> bool:
    return any(map(comment_starts_process, comments)) and not any(map(comment_says_dry_run, comments))


# ---------------------------------------------------------------------------
# Outputs that the Task IR gives to the process
# ---------------------------------------------------------------------------

def _output_name(port: int, dialect: str) -> str:
    """Name of an IR port in each language, the way the translators write it."""
    if dialect == "rapid":
        return f"{RAPID_DO_PREFIX}{port}"
    return str(max(1, port + load_cell().output_offset)) if dialect == "krl" else str(port)


def task_process_outputs(task: dict[str, Any], dialect: str) -> tuple[str, ...]:
    """Outputs that switch the arc of a welder or the beam of a laser in this task."""
    ports = {int((command.get("io_signal") or {}).get("port", 0)) for command in process_commands(task)}
    return tuple(_output_name(port, dialect) for port in sorted(ports))
