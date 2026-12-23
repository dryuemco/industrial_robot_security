# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Syntax tree of the supported KRL subset. Names are stored in upper case."""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
from typing import Union


@dataclass(frozen=True)
class Literal:
    line: int
    type: str  # INT, REAL, BOOL, STRING, ENUM
    value: object


@dataclass(frozen=True)
class Struct:
    line: int
    type: str | None
    fields: tuple[tuple[str, Expr], ...]


@dataclass(frozen=True)
class Variable:
    """name[index].component.component"""

    line: int
    name: str
    index: Expr | None = None
    path: tuple[str, ...] = ()


@dataclass(frozen=True)
class Call:
    line: int
    name: str
    args: tuple[Expr | None, ...]


@dataclass(frozen=True)
class Unary:
    line: int
    op: str
    operand: Expr


@dataclass(frozen=True)
class Binary:
    line: int
    op: str
    left: Expr
    right: Expr


Expr = Union[Literal, Struct, Variable, Call, Unary, Binary]


@dataclass(frozen=True)
class Declaration:
    line: int
    type: str
    name: str
    size: int | None = None


@dataclass(frozen=True)
class Assign:
    line: int
    target: Variable
    value: Expr


@dataclass(frozen=True)
class CallStatement:
    line: int
    call: Call


@dataclass(frozen=True)
class Motion:
    line: int
    kind: str  # PTP, LIN, CIRC
    target: Expr
    via: Expr | None = None
    approximate: str | None = None


@dataclass(frozen=True)
class If:
    line: int
    condition: Expr
    then: tuple[Stmt, ...]
    otherwise: tuple[Stmt, ...]


@dataclass(frozen=True)
class Loop:
    line: int
    kind: str  # FOR, WHILE, REPEAT, LOOP
    body: tuple[Stmt, ...]
    condition: Expr | None = None
    counter: Variable | None = None
    first: Expr | None = None
    last: Expr | None = None
    step: Expr | None = None


@dataclass(frozen=True)
class Switch:
    line: int
    selector: Expr
    cases: tuple[tuple[tuple[Expr, ...], tuple[Stmt, ...]], ...]
    default: tuple[Stmt, ...]


@dataclass(frozen=True)
class Wait:
    line: int
    kind: str  # SEC, FOR
    value: Expr


@dataclass(frozen=True)
class InterruptDeclare:
    line: int
    priority: int
    condition: Expr
    handler: Call


@dataclass(frozen=True)
class InterruptSwitch:
    line: int
    action: str  # ON, OFF, ENABLE, DISABLE
    priority: int | None


@dataclass(frozen=True)
class Simple:
    line: int
    kind: str  # HALT, BRAKE, RETURN, EXIT, CONTINUE


Stmt = Union[
    Assign, CallStatement, Motion, If, Loop, Switch, Wait, InterruptDeclare, InterruptSwitch, Simple
]


@dataclass(frozen=True)
class RoutineDef:
    line: int
    name: str
    declarations: tuple[Declaration, ...]
    body: tuple[Stmt, ...]


@dataclass(frozen=True)
class Module:
    routines: tuple[RoutineDef, ...]

    @property
    def main(self) -> RoutineDef:
        return self.routines[0]

    def routine(self, name: str) -> RoutineDef | None:
        return next((r for r in self.routines if r.name == name), None)


def walk(statements: tuple[Stmt, ...]) -> Iterator[Stmt]:
    """All statements in source order, including nested ones."""
    for stmt in statements:
        yield stmt
        if isinstance(stmt, If):
            yield from walk(stmt.then)
            yield from walk(stmt.otherwise)
        elif isinstance(stmt, Loop):
            yield from walk(stmt.body)
        elif isinstance(stmt, Switch):
            for _, body in stmt.cases:
                yield from walk(body)
            yield from walk(stmt.default)
