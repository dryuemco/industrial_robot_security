# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Values of the expressions in a robot program.

A value is a number, a truth value, a text, a tuple (record, array or list) or a dict (KRL
aggregate or array). None stands for a value that the program does not tell, and a record can
hold None for one of its parts.
"""

from __future__ import annotations

import math
import operator
from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from typing import Any

from enfield_watchdog_static.rules.syntax_reader import NUMBER, TEXT, WORD, Token

Value = Any
Step = Any
"""A component name, or the value of an index."""

_OPENING, _CLOSING = ("(", "[", "{"), (")", "]", "}")
_LEVELS = (
    ("or", "xor", "exor", "b_or", "b_exor"),
    ("and", "b_and"),
    ("=", "==", "<>", "!=", "<", ">", "<=", ">="),
    ("+", "-"),
    ("*", "/", "%", "div", "mod"),
    (":",),
)
"""Operators with two sides, the weakest first."""
DEGREE_FUNCTIONS: dict[str, Callable[[float], float]] = {
    "sin": lambda a: math.sin(math.radians(a)),
    "cos": lambda a: math.cos(math.radians(a)),
    "tan": lambda a: math.tan(math.radians(a)),
    "asin": lambda v: math.degrees(math.asin(v)),
    "acos": lambda v: math.degrees(math.acos(v)),
    "atan": lambda v: math.degrees(math.atan(v)),
    "abs": abs, "sqrt": math.sqrt, "exp": math.exp,
}
"""Functions of one number in RAPID and KRL, which give angles in degrees."""
_COMPARE: dict[str, Callable[[Value, Value], bool]] = {
    "=": operator.eq, "==": operator.eq, "<>": operator.ne, "!=": operator.ne,
    "<": operator.lt, ">": operator.gt, "<=": operator.le, ">=": operator.ge,
}
_ARITHMETIC: dict[str, Callable[[float, float], float]] = {
    "+": operator.add, "-": operator.sub, "*": operator.mul, "/": operator.truediv,
    "%": operator.mod, "mod": operator.mod, "div": operator.floordiv,
}


class ToolPose(tuple):
    """A pose of URScript, p[x, y, z, rx, ry, rz]. A plain tuple holds joint angles there."""


@dataclass(frozen=True)
class Argument:
    """An argument of a call. ``name`` is empty for an argument that only has a place."""

    name: str
    tokens: list[Token]
    value: Value


def is_number(value: Value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def numbers(value: Value, count: int) -> tuple[float, ...] | None:
    """The first numbers of a tuple, None when one of them is not known."""
    parts = value[:count] if isinstance(value, tuple) else ()
    return tuple(float(part) for part in parts) if len(parts) == count and all(map(is_number, parts)) else None


def merge(a: Value, b: Value) -> Value:
    """What is the same in both values. Every part that differs is not known."""
    if type(a) is type(b):
        if a == b:
            return a
        if isinstance(a, tuple) and len(a) == len(b):
            return type(a)(merge(x, y) for x, y in zip(a, b))
        if isinstance(a, dict):
            return {key: merge(a.get(key), b.get(key)) for key in a.keys() | b.keys()}
    return None


def number_of(token: Token) -> float | None:
    """The value of a number, None for the bit patterns of KRL."""
    text = token.text.lower()
    if text.startswith("'"):
        return float(int(text[2:-1], {"b": 2, "h": 16}[text[1]]))
    bases = {"0x": 16, "0b": 2, "0o": 8}
    return float(int(text, bases[text[:2]])) if text[:2] in bases else float(text)


def split_arguments(tokens: Sequence[Token]) -> Iterator[list[Token]]:
    """Split at the commas outside of brackets, and in front of the optional arguments of RAPID."""
    part: list[Token] = []
    depth = 0
    for token in tokens:
        depth += (token.text in _OPENING) - (token.text in _CLOSING)
        if depth == 0 and token.text in (",", "\\"):
            if part:
                yield part
            part = [token] if token.text == "\\" else []
        else:
            part.append(token)
    if part:
        yield part


class Evaluator:
    """Works out an expression. The names and the functions come from the program that is followed.

    ``index_base`` is the number of the first element of an array.
    """

    index_base = 0
    component_places: dict[str, int] = {}
    """Place of every named component in the records of the language."""

    def lookup(self, name: str) -> Value:
        raise NotImplementedError

    def call(self, name: str, arguments: list[Argument], line: int) -> Value:
        raise NotImplementedError

    def chain(self, a: Value, b: Value) -> Value:
        """The geometric operator of KRL."""
        return None

    def value(self, tokens: Sequence[Token]) -> Value:
        try:
            result, rest = self._level(tokens, 0, 0)
        except (ArithmeticError, IndexError, TypeError, ValueError, KeyError):
            return None
        return result if rest == len(tokens) else None

    def arguments(self, tokens: Sequence[Token]) -> list[Argument]:
        found = []
        for part in split_arguments(tokens):
            name = ""
            is_optional = part[0].text == "\\"
            part = part[1:] if is_optional else part
            if len(part) > 1 and part[0].kind == WORD and part[1].text in (":=", "="):
                name, part = part[0].word, part[2:]
            elif is_optional:
                name, part = part[0].word, []
            found.append(Argument(name, part, self.value(part) if part else True))
        return found

    # --- operators ---------------------------------------------------------

    def _level(self, tokens: Sequence[Token], i: int, level: int) -> tuple[Value, int]:
        if level == len(_LEVELS):
            return self._unary(tokens, i)
        left, i = self._level(tokens, i, level + 1)
        while i < len(tokens) and tokens[i].word in _LEVELS[level]:
            sign = tokens[i].word
            right, i = self._level(tokens, i + 1, level + 1)
            left = self._apply(sign, left, right)
        return left, i

    def _apply(self, sign: str, a: Value, b: Value) -> Value:
        if sign in ("and", "or"):
            decides, known = sign == "or", [side for side in (a, b) if isinstance(side, bool)]
            return decides if decides in known else not decides if len(known) == 2 else None
        if sign == ":":
            return self.chain(a, b)
        if sign in _COMPARE:
            return None if a is None or b is None else _COMPARE[sign](a, b)
        return _arithmetic(sign, a, b)

    def _unary(self, tokens: Sequence[Token], i: int) -> tuple[Value, int]:
        sign = tokens[i].word
        if sign in ("+", "-", "not", "b_not"):
            value, i = self._unary(tokens, i + 1)
            if sign == "+":
                return value, i
            if sign == "-":
                return _arithmetic("*", value, -1.0), i
            return (not value if isinstance(value, bool) and sign == "not" else None), i
        return self._with_parts(tokens, *self._primary(tokens, i))

    # --- values ------------------------------------------------------------

    def _primary(self, tokens: Sequence[Token], i: int) -> tuple[Value, int]:
        token = tokens[i]
        if token.kind == NUMBER:
            return number_of(token), i + 1
        if token.kind == TEXT:
            return token.text, i + 1
        if token.text == "#":
            return "#" + tokens[i + 1].word, i + 2
        if token.text in _OPENING:
            end = closing(tokens, i)
            inner = tokens[i + 1:end]
            if token.text == "(":
                return self.value(inner), end + 1
            if token.text == "[":
                return tuple(self.value(part) for part in split_arguments(inner)), end + 1
            return self._aggregate(inner), end + 1
        if token.word in ("true", "false", "True", "False"):
            return token.word.lower() == "true", i + 1
        following = tokens[i + 1].text if i + 1 < len(tokens) else ""
        if following == "(":
            end = closing(tokens, i + 1)
            return self.call(token.word, self.arguments(tokens[i + 2:end]), token.line), end + 1
        if following == "[" and token.text == "p":
            end = closing(tokens, i + 1)
            return ToolPose(self.value(part) for part in split_arguments(tokens[i + 2:end])), end + 1
        return self.lookup(token.word), i + 1

    def _aggregate(self, tokens: Sequence[Token]) -> Value:
        """{X 1, Y 2} of KRL. A type name can stand in front."""
        if len(tokens) > 1 and tokens[1].text == ":":
            tokens = tokens[2:]
        return {part[0].word: self.value(part[1:]) for part in split_arguments(tokens)}

    def _with_parts(self, tokens: Sequence[Token], value: Value, i: int) -> tuple[Value, int]:
        steps, end = self.steps(tokens, i)
        for step in steps:
            value = self.part(value, step)
        return value, end

    def steps(self, tokens: Sequence[Token], i: int) -> tuple[list[Step], int]:
        """Components and indexes behind a name."""
        found: list[Step] = []
        while i < len(tokens) and tokens[i].text in (".", "[", "{"):
            if tokens[i].text == ".":
                found.append(tokens[i + 1].word)
                i += 2
            else:
                end = closing(tokens, i)
                index = self.value(tokens[i + 1:end])
                found.append(int(index) if is_number(index) else None)
                i = end + 1
        return found, i

    def _place(self, step: Step) -> int | None:
        if isinstance(step, str):
            return self.component_places.get(step)
        return None if step is None else step - self.index_base

    def part(self, value: Value, step: Step) -> Value:
        if isinstance(value, dict):
            return value.get(step)
        place = self._place(step)
        if not isinstance(value, tuple) or place is None or not 0 <= place < len(value):
            return None
        return value[place]

    def with_part(self, value: Value, steps: Sequence[Step], new: Value) -> Value:
        """The value after a write to one of its parts."""
        if not steps:
            return new
        step, rest = steps[0], steps[1:]
        if step is None:
            return None
        if isinstance(value, dict):
            return {**value, step: self.with_part(value.get(step), rest, new)}
        place = self._place(step)
        if not isinstance(value, tuple) or place is None or not 0 <= place < len(value):
            return None
        return type(value)((*value[:place], self.with_part(value[place], rest, new), *value[place + 1:]))


def closing(tokens: Sequence[Token], start: int) -> int:
    """Place of the bracket that closes the one at ``start``."""
    depth = 0
    for i in range(start, len(tokens)):
        depth += (tokens[i].text in _OPENING) - (tokens[i].text in _CLOSING)
        if depth == 0:
            return i
    raise ValueError("a bracket is not closed")


def _arithmetic(sign: str, a: Value, b: Value) -> Value:
    if is_number(a) and is_number(b):
        return float(_ARITHMETIC[sign](a, b))
    if isinstance(a, str) and isinstance(b, str) and sign == "+":
        return a + b
    if isinstance(a, tuple) and isinstance(b, tuple) and sign in ("+", "-") and len(a) == len(b):
        return type(a)(_arithmetic(sign, x, y) for x, y in zip(a, b))
    if isinstance(a, tuple) and (is_number(b) or b is None) and sign in ("*", "/"):
        return type(a)(_arithmetic(sign, x, b) for x in a)
    if isinstance(b, tuple) and is_number(a) and sign == "*":
        return type(b)(_arithmetic(sign, a, y) for y in b)
    return None
