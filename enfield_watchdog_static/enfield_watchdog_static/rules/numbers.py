# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Values of number variables that a program states itself."""

from __future__ import annotations

import re
from collections.abc import Collection, Iterable

from enfield_watchdog_static.rules.common import NUM

_NUMBER_RE = re.compile(NUM)
_NAME_RE = re.compile(r"[A-Za-z_]\w*")


class NumberTable:
    """Largest value of every variable that only ever receives plain numbers.

    A variable that also receives an expression has no known value, because the
    text alone does not tell which of its values is in use. The same holds for the
    names in ``changed``, which an instruction or a routine may write to.
    """

    def __init__(self, assignments: Iterable[tuple[str, str]], changed: Collection[str] = ()) -> None:
        self._values: dict[str, float | None] = dict.fromkeys(changed)
        for name, expression in assignments:
            key = name.lower()
            value = plain_number(expression)
            known = self._values.get(key, value)
            self._values[key] = None if value is None or known is None else max(known, value)

    def value(self, expression: str) -> float | None:
        """Number of a literal or of a known variable, None for everything else."""
        number = plain_number(expression)
        if number is not None:
            return number
        name = without_outer_brackets(expression)
        return self._values.get(name.lower()) if _NAME_RE.fullmatch(name) else None


def without_outer_brackets(expression: str) -> str:
    """The expression inside its round brackets. An expression such as (a)+(b) does not give a usable text."""
    text = expression.strip()
    while text.startswith("(") and text.endswith(")"):
        text = text[1:-1].strip()
    return text


def plain_number(expression: str) -> float | None:
    text = without_outer_brackets(expression)
    return float(text) if _NUMBER_RE.fullmatch(text) else None
