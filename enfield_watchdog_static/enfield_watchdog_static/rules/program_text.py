# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""The part of a program that runs: no comments and no text in quotes.

Every line and every character keeps its place, so a position in this text is also a
position in the program without comments.
"""

from __future__ import annotations

import re

from enfield_core.dialects import COMMENT_MARKER
from enfield_watchdog_static.rules.common import strip_comments

RAPID_STATEMENT_START = r"(?:^|;|\bTHEN\b|\bELSE\b|\bDO\b|:(?!=))\s*"
"""What stands in front of a RAPID statement. Use it with re.MULTILINE."""

KRL_STATEMENT_START = r"(?:^|\bTHEN\b|\bELSE\b|\bDO\b)\s*"
"""The same for KRL, which has one statement per line."""

_OPENING, _CLOSING = "([{", ")]}"

_STRING_RE = re.compile(r'"[^"\n]*"')
_RAPID_IF_RE = re.compile(rf"{RAPID_STATEMENT_START}IF\b(?=([^;]*);)", re.IGNORECASE | re.MULTILINE)
_THEN_RE = re.compile(r"\bTHEN\b", re.IGNORECASE)
_CONDITION_TOKEN_RE = re.compile(
    r"\s*(?:(?P<word>[A-Za-z_]\w*)|(?P<value>\d[\w.]*|\.\d+|\"[^\"]*\")|(?P<open>[(\[{])|(?P<operator>[-+*/<>=]+)|(?P<part>\.\w+))"
)
_JOINING_WORDS = frozenset({"and", "or", "xor", "div", "mod", "not"})


def blank_strings(clean: str) -> str:
    """Blank the text in quotes, so that a message never looks like an instruction."""
    return _STRING_RE.sub(lambda m: '"' + " " * (len(m.group(0)) - 2) + '"', clean)


def closing_end(text: str, start: int) -> int:
    """Position behind the bracket that opens at ``start``, or the end of a text that never closes it."""
    depth = 0
    for i in range(start, len(text)):
        depth += (text[i] in _OPENING) - (text[i] in _CLOSING)
        if depth == 0:
            return i + 1
    return len(text)


def split_top_level(text: str, separator: str = ",") -> list[str]:
    """Split at the separators that stand outside all brackets."""
    parts, depth, start = [], 0, 0
    for i, ch in enumerate(text):
        depth += (ch in _OPENING) - (ch in _CLOSING)
        if ch == separator and depth == 0:
            parts.append(text[start:i].strip())
            start = i + 1
    return [*parts, text[start:].strip()]


def value_at(text: str, start: int) -> str:
    """The value that starts at ``start``, up to the next comma or the bracket that closes the list around it."""
    depth = 0
    for i in range(start, len(text)):
        depth += (text[i] in _OPENING) - (text[i] in _CLOSING)
        if depth < 0 or (depth == 0 and text[i] == ","):
            return text[start:i].strip()
    return text[start:].strip()


def _condition_end(text: str) -> tuple[int, int] | None:
    """End of the condition and start of the statement behind it, in the text after IF."""
    position, complete = 0, False
    while m := _CONDITION_TOKEN_RE.match(text, position):
        word = (m.group("word") or "").lower()
        if complete and m.group("word") and word not in _JOINING_WORDS:
            return position, m.start("word")
        if m.group("open"):
            position, complete = closing_end(text, m.start("open")), True
        else:
            position, complete = m.end(), not (m.group("operator") or word in _JOINING_WORDS)
    return None


def _end_compact_conditions(text: str) -> str:
    """Put a semicolon behind the condition of ``IF condition statement;``, so that the statement is seen."""
    characters = list(text)
    for m in _RAPID_IF_RE.finditer(text):
        ends = None if _THEN_RE.search(m.group(1)) else _condition_end(m.group(1))
        if ends:
            condition, statement = (m.start(1) + end for end in ends)
            blank = next((i for i in range(condition, statement) if text[i] != "\n"), condition - 1)
            characters[blank] = ";"
    return "".join(characters)


def program_text(code: str, dialect: str) -> str:
    """The code without comments and without text in quotes. A compact RAPID IF ends with its condition."""
    text = blank_strings(strip_comments(code, COMMENT_MARKER[dialect]))
    return _end_compact_conditions(text) if dialect == "rapid" else text
