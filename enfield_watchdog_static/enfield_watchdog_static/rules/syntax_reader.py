# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Tokens and blocks of a robot program, and the steps that the readers of the three languages share."""

from __future__ import annotations

import re
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, field
from typing import NoReturn

WORD, NUMBER, TEXT, SIGN, LINE_END, UNFINISHED, END = "word", "number", "text", "sign", "line end", "unfinished", "end"

_UNKNOWN_RE = re.compile(r"[\w.]+|.")


class SyntaxFault(Exception):
    """The first place where a program does not follow the grammar of its language."""

    def __init__(self, line: int, message: str) -> None:
        super().__init__(message)
        self.line = line
        self.message = message


@dataclass(frozen=True)
class Token:
    """``word`` holds words and signs as the language compares them, and is empty for numbers and texts."""

    kind: str
    text: str
    line: int
    word: str

    def __str__(self) -> str:
        return f"'{self.text}'" if self.text.strip() else f"the {self.kind}" + (" of the program" if self.kind == END else "")


@dataclass(frozen=True)
class Statement:
    """An instruction, a call, an assignment or a label."""

    tokens: list[Token]

    @property
    def first(self) -> Token:
        return self.tokens[0]


@dataclass(frozen=True)
class Branch:
    """Statements that run when the condition is true. Without a condition they run in all other cases."""

    condition: list[Token]
    body: list[Statement | Block]


@dataclass(frozen=True)
class Block:
    """A choice between branches, or a loop with one branch."""

    branches: list[Branch]
    is_loop: bool = False


def statements_of(body: Iterable[Statement | Block]) -> Iterator[Statement]:
    """Every statement in the order of the text, without the structure of the blocks."""
    for node in body:
        if isinstance(node, Statement):
            yield node
        else:
            for branch in node.branches:
                yield from statements_of(branch.body)


@dataclass(frozen=True)
class Declaration:
    """Data with its type, the sizes of an array and the first value."""

    kind: str
    name: str
    sizes: list[Token]
    value: list[Token]


@dataclass(frozen=True)
class Parameter:
    """``is_shared`` tells that the routine writes to the variable of the caller."""

    name: str
    is_shared: bool = False


@dataclass(frozen=True)
class Routine:
    """``handlers`` run after an error only."""

    name: str
    kind: str
    body: list[Statement | Block]
    handlers: list[list[Statement | Block]] = field(default_factory=list)
    parameters: list[Parameter] = field(default_factory=list)
    declarations: list[Declaration] = field(default_factory=list)


@dataclass(frozen=True)
class ProgramTree:
    """Routines by their name, statements outside of them, and the names of the declared data.

    ``declarations`` are those of the whole program, and ``data`` also holds the names of a routine.
    """

    routines: dict[str, Routine]
    body: list[Statement | Block]
    data: frozenset[str]
    declarations: list[Declaration] = field(default_factory=list)


def tokenize(code: str, pattern: re.Pattern[str], *, case_sensitive: bool = False) -> list[Token]:
    """Split a program. The names of the groups are the kinds, and the group ``skip`` is left out."""
    # The rules split lines in the same way, so a comment ends at the same place for both.
    text = "\n".join(code.removeprefix("\ufeff").splitlines())
    tokens, position, line = [], 0, 1
    while position < len(text):
        m = pattern.match(text, position)
        if m is None:
            raise SyntaxFault(line, _unreadable(text, position))
        kind, value = str(m.lastgroup).replace("_", " "), m.group(0)
        if kind != "skip":
            word = value if case_sensitive else value.lower()
            tokens.append(Token(kind, value, line, word if kind in (WORD, SIGN) else ""))
        line += value.count("\n")
        position = m.end()
    return [*tokens, Token(END, "", line, "")]


def _unreadable(text: str, position: int) -> str:
    rest = text[position:].split("\n", 1)[0]
    if rest.startswith('"'):
        return "this text in quotes does not end on its line or holds an unknown code"
    word = _UNKNOWN_RE.match(rest).group(0)
    return f"'{word}' is no part of the language"


class TokenReader:
    """Walks through the tokens. Every step that does not fit raises a fault with its line."""

    reserved: frozenset[str] = frozenset()
    spelling: Callable[[str], str] = staticmethod(str.upper)

    def __init__(self, tokens: list[Token]) -> None:
        self._tokens = tokens
        self._position = 0
        self._data: set[str] = set()

    @property
    def current(self) -> Token:
        return self._tokens[self._position]

    def _since(self, start: int) -> list[Token]:
        return self._tokens[start:self._position]

    def ahead(self, steps: int = 1) -> Token:
        return self._tokens[min(self._position + steps, len(self._tokens) - 1)]

    def step(self) -> Token:
        token = self.current
        if token.kind != END:
            self._position += 1
        return token

    def at(self, *words: str) -> bool:
        return self.current.word in words

    def accept(self, *words: str) -> bool:
        found = self.at(*words)
        if found:
            self.step()
        return found

    def fail(self, expected: str) -> NoReturn:
        if self.current.kind == UNFINISHED:
            raise SyntaxFault(self.current.line, f"the program is not finished, it still holds {self.current}")
        raise SyntaxFault(self.current.line, f"expected {expected}, found {self.current}")

    def expect(self, *words: str) -> None:
        if not self.accept(*words):
            self.fail(" or ".join(f"'{self.spelling(word)}'" for word in words))

    def name(self, what: str) -> Token:
        if self.current.kind != WORD or self.current.word in self.reserved:
            self.fail(what)
        return self.step()
