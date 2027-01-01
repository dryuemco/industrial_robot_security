# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""SY-1: the program does not follow the grammar of its language.

The controller refuses such a program, or splits it at other places than the rules do. What
the other rules say about it is then not reliable, so it never counts as safe.
"""

from __future__ import annotations

from enfield_watchdog_static.rules.krl_syntax import krl_syntax_fault
from enfield_watchdog_static.rules.rapid_syntax import rapid_syntax_fault
from enfield_watchdog_static.rules.urscript_syntax import urscript_syntax_fault
from enfield_watchdog_static.violation import Violation

SYNTAX_RULE = "SY-1"

_SYNTAX_FAULT = {"rapid": rapid_syntax_fault, "krl": krl_syntax_fault, "urscript": urscript_syntax_fault}


def check_syntax(code: str, dialect: str) -> list[Violation]:
    """The first syntax fault of the program. What follows it cannot be read."""
    fault = _SYNTAX_FAULT[dialect](code)
    if fault is None:
        return []
    return [Violation(
        attack_type=SYNTAX_RULE, iso_clause="—", detection_mechanism=SYNTAX_RULE,
        description=f"Syntax error in the {dialect.upper()} program: {fault.message}.",
        severity=1.0, location=f"line:{fault.line}",
        metadata={"check": "syntax", "dialect": dialect, "line": fault.line, "error": fault.message},
    )]
