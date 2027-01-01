# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""What a condition of a robot program says about the stop input.

RAPID signals and variables carry names, so the name has to speak of a stop and the condition has
to fit it: ``di_estop = 1`` or ``di_estop_ok = 0``. KRL and URScript number their inputs. Every input
counts there, because the program does not say which one is the stop.
"""

from __future__ import annotations

import re
from collections.abc import Collection

from enfield_watchdog_static.rules.syntax_reader import WORD, Token

_STOP_NAME_RE = re.compile(r"stop|emerg|not_?aus|not_?halt", re.IGNORECASE)
# A name with one of these words is true while the robot may move: di_estop_ok, no_emergency.
_RELEASED_NAME_RE = re.compile(
    r"(?:^|_)(?:ok|clear|free|healthy|released|inactive|ready|no|n|not(?!_(?:aus|halt)))(?:_|$)"
    r"|(?:Ok|OK|Clear|Free|Healthy|Released|Inactive|Ready)(?![a-z])"
)
_NUMBERED_INPUT_RE = re.compile(r"get_\w*digital_in|read_input_boolean_register")
_KRL_STOP_STATES = {"$stopmess": True, "$alarm_stop": False, "$alarm_stop_intern": False}
"""System variables of a KUKA controller and their value during a stop."""

_TRUE, _FALSE = frozenset({"1", "high", "true"}), frozenset({"0", "low", "false"})
_OPENING, _CLOSING = ("(", "[", "{"), (")", "]", "}")
_LONGEST_INPUT = 8
"""Tokens of the longest form of an input, get_digital_in(0) with brackets around it."""


def split_tokens(tokens: list[Token], *words: str) -> list[list[Token]]:
    """Split at the words that stand outside of brackets."""
    parts: list[list[Token]] = [[]]
    depth = 0
    for token in tokens:
        depth += (token.text in _OPENING) - (token.text in _CLOSING)
        if depth == 0 and token.word in words:
            parts.append([])
        else:
            parts[-1].append(token)
    return parts


def constant_of(tokens: list[Token]) -> bool | None:
    """The value of a constant such as 1, low or TRUE, None for everything else."""
    text = tokens[0].text.lower() if len(tokens) == 1 else ""
    return True if text in _TRUE else False if text in _FALSE else None


def _bare(tokens: list[Token]) -> list[Token]:
    """The tokens without brackets around all of them."""
    while len(tokens) > 2 and tokens[0].text == "(":
        depth = 0
        for i, token in enumerate(tokens):
            depth += (token.text == "(") - (token.text == ")")
            if depth == 0:
                break
        if i != len(tokens) - 1:
            break
        tokens = tokens[1:-1]
    return tokens


class StopConditions:
    """Reads conditions. It also keeps the variables that hold the state of the stop input."""

    def __init__(self, dialect: str, data: Collection[str]) -> None:
        self._dialect = dialect
        self._data = data
        self._flags: dict[str, bool | None] = {}
        self._equal, self._unequal = {"rapid": ("=", "<>"), "krl": ("==", "<>"), "urscript": ("==", "!=")}[dialect]

    def stop_value(self, tokens: list[Token]) -> tuple[bool, bool | None]:
        """Whether this is the stop input, and its value during a stop. None: the program does not tell."""
        tokens = _bare(tokens)
        if not tokens:
            return False, None
        first = tokens[0]
        if len(tokens) == 1:
            if first.word in self._flags:
                return True, self._flags[first.word]
            if first.word in _KRL_STOP_STATES:
                return True, _KRL_STOP_STATES[first.word]
            # A name without a declaration is a signal. URScript has no such names.
            is_signal = first.kind == WORD and first.word not in self._data and self._dialect != "urscript"
            return self._named(first) if is_signal else (False, None)
        if first.word == "$in" and tokens[1].text == "[":
            return tokens[-1].text == "]", None
        if tokens[1].text == "(" and tokens[-1].text == ")":
            if first.word in ("dinput", "testdi") and len(tokens) == 4:
                return self._named(tokens[2])
            if self._dialect == "urscript":
                return (True, None) if _NUMBERED_INPUT_RE.fullmatch(first.text) else self._named(first)
        return False, None

    @staticmethod
    def _named(token: Token) -> tuple[bool, bool | None]:
        if not _STOP_NAME_RE.search(token.text):
            return False, None
        return True, not _RELEASED_NAME_RE.search(token.text)

    def reads_stop(self, tokens: list[Token]) -> bool:
        """Whether the stop input is anywhere in these tokens."""
        return any(
            self.stop_value(tokens[i:j])[0]
            for i in range(len(tokens)) for j in range(i + 1, min(i + _LONGEST_INPUT, len(tokens)) + 1)
        )

    def has_value(self, tokens: list[Token], value: bool, *, guess: bool = False) -> bool:
        """Whether the condition surely has this value during a stop.

        With ``guess`` one input without a name counts as the stop input, and its condition as right.
        """
        tokens = _bare(tokens)
        if not tokens or len(split_tokens(tokens, "xor", "exor")) > 1:
            return False
        # NOT stands in front of the whole AND term in RAPID, and in front of one value elsewhere.
        weak_not = self._dialect == "rapid" and tokens[0].word == "not"
        for word, one_is_enough in (("or", value), ("and", not value)):
            parts = split_tokens(tokens, word)
            if len(parts) > 1 and not (weak_not and word == "and"):
                sure = [self.has_value(part, value) for part in parts]
                if one_is_enough:
                    return any(sure) or (guess and any(self.has_value(part, value, guess=True) for part in parts))
                open_parts = [part for part, is_sure in zip(parts, sure) if not is_sure]
                return not open_parts or (guess and len(open_parts) == 1 and self.has_value(open_parts[0], value, guess=True))
        if tokens[0].word == "not":
            return self.has_value(tokens[1:], not value, guess=guess)
        constant = constant_of(tokens)
        if constant is not None:
            return constant == value
        for sign, same in ((self._equal, True), (self._unequal, False)):
            sides = split_tokens(tokens, sign)
            if len(sides) == 2:
                return any(self._compares(left, _bare(right), same == value, guess) for left, right in (sides, sides[::-1]))
        return self._input_is(tokens, value, guess)

    def _compares(self, tokens: list[Token], other: list[Token], equal: bool, guess: bool) -> bool:
        constant = constant_of(other)
        return constant is not None and self._input_is(tokens, constant == equal, guess)

    def _input_is(self, tokens: list[Token], value: bool, guess: bool) -> bool:
        is_stop, during_stop = self.stop_value(tokens)
        return is_stop and (guess if during_stop is None else during_stop == value)

    def assign(self, name: str, value: list[Token]) -> None:
        """Remember a variable that takes the state of the stop input, and forget it when it takes another value."""
        self._flags.pop(name, None)
        if not self.reads_stop(value):
            return
        for during_stop in (True, False):
            if self.has_value(value, during_stop):
                self._flags[name] = during_stop
                return
        if self.has_value(value, True, guess=True):
            self._flags[name] = None
