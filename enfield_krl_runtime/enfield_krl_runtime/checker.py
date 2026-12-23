# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Static checks of a parsed KRL module: names, types and program structure."""

from __future__ import annotations

from enfield_krl_runtime.errors import STRUCTURE, TYPE, UNDECLARED, Finding
from enfield_krl_runtime.nodes import (
    Assign,
    Binary,
    Call,
    CallStatement,
    Expr,
    If,
    InterruptDeclare,
    InterruptSwitch,
    Literal,
    Loop,
    Module,
    Motion,
    RoutineDef,
    Simple,
    Stmt,
    Struct,
    Switch,
    Unary,
    Variable,
    Wait,
    walk,
)
from enfield_krl_runtime.system import SystemVariable, load_system

_NUMERIC = {"INT", "REAL"}
_SCALARS = {"INT", "REAL", "BOOL", "CHAR"}
FRAME_TYPES = {"FRAME", "POS", "E6POS"}
AXIS_TYPES = {"AXIS", "E6AXIS"}
_LOGIC = {"AND", "OR", "EXOR"}


def struct_type(node: Struct) -> str | None:
    """Type of a motion target given as {X ...} or {A1 ...} without a type name."""
    if node.type is not None:
        return node.type
    structs = load_system().structs
    names = {name for name, _ in node.fields}
    return next((t for t in ("AXIS", "FRAME", "POS", "E6AXIS", "E6POS") if names <= structs[t].keys()), None)


def compatible(target: str, value: str) -> bool:
    return (
        target == value
        or {target, value} <= _NUMERIC
        or {target, value} <= FRAME_TYPES
        or {target, value} <= AXIS_TYPES
    )


class _RoutineChecker:
    def __init__(self, module: Module, routine: RoutineDef, findings: list[Finding]) -> None:
        self._system = load_system()
        self._module = module
        self._findings = findings
        self._scope: dict[str, SystemVariable] = {}
        for decl in routine.declarations:
            if decl.type not in _SCALARS and decl.type not in self._system.structs:
                self._report(UNDECLARED, decl.line, f"unknown data type {decl.type}")
            if decl.name in self._scope:
                self._report(STRUCTURE, decl.line, f"{decl.name} is declared twice")
            self._scope[decl.name] = SystemVariable(decl.type, decl.size)

    def _report(self, kind: str, line: int, detail: str) -> None:
        self._findings.append(Finding(kind, line, detail))

    # -- expressions ---------------------------------------------------------------

    def type_of(self, node: Expr, expected: str | None = None) -> str | None:
        """Type of an expression; None after a problem has been reported."""
        if isinstance(node, Literal):
            return node.type
        if isinstance(node, Struct):
            return self._struct(node, expected)
        if isinstance(node, Variable):
            return self._variable(node)
        if isinstance(node, Call):
            return self._call(node, as_statement=False)
        if isinstance(node, Unary):
            return self._unary(node)
        return self._binary(node)

    def _struct(self, node: Struct, expected: str | None) -> str | None:
        name = node.type or expected or struct_type(node)
        components = self._system.structs.get(name or "")
        if components is None:
            self._report(TYPE, node.line, f"cannot use a structure as {name}" if name else "components fit no known structure")
            return None
        for component, value in node.fields:
            if component not in components:
                self._report(TYPE, node.line, f"{name} has no component {component}")
                continue
            self._require(value, components[component], f"component {component} of {name}")
        return name

    def _variable(self, node: Variable) -> str | None:
        info = self._scope.get(node.name) or self._system.variables.get(node.name)
        if info is None:
            self._report(UNDECLARED, node.line, f"{node.name} is not declared")
            return None
        if (node.index is None) != (info.size is None):
            self._report(TYPE, node.line, f"{node.name} {'needs' if info.size else 'does not take'} an index")
            return None
        if node.index is not None:
            self._require(node.index, "INT", f"index of {node.name}")
            if isinstance(node.index, Literal) and not 1 <= int(node.index.value) <= (info.size or 0):  # type: ignore[call-overload]
                self._report(TYPE, node.line, f"{node.name}[{node.index.value}] is outside 1..{info.size}")
        current = info.type
        for component in node.path:
            components = self._system.structs.get(current, {})
            if component not in components:
                self._report(TYPE, node.line, f"{current} has no component {component}")
                return None
            current = components[component]
        return current

    def _call(self, node: Call, as_statement: bool) -> str | None:
        if self._module.routine(node.name) is not None:
            if node.args:
                self._report(TYPE, node.line, f"{node.name} takes no parameters")
            if not as_statement:
                self._report(TYPE, node.line, f"{node.name} returns no value")
            return None
        routine = self._system.routines.get(node.name)
        if routine is None:
            self._report(UNDECLARED, node.line, f"routine {node.name} is not defined")
            return None
        if not routine.required <= len(node.args) <= len(routine.args) or None in node.args[: routine.required]:
            self._report(TYPE, node.line, f"wrong number of parameters for {node.name}")
        for arg, wanted in zip(node.args, routine.args):
            if arg is not None:
                self._require(arg, wanted, f"parameter of {node.name}")
        if node.name == "BAS" and node.args and isinstance(node.args[0], Literal):
            if node.args[0].type == "ENUM" and node.args[0].value not in self._system.bas_commands:
                self._report(UNDECLARED, node.line, f"BAS command #{node.args[0].value} is not supported")
        if (routine.returns is None) != as_statement:
            self._report(TYPE, node.line, f"{node.name} cannot be used {'as a statement' if as_statement else 'in an expression'}")
        return routine.returns

    def _unary(self, node: Unary) -> str | None:
        kind = self.type_of(node.operand)
        if kind is None:
            return None
        if (node.op == "NOT" and kind != "BOOL") or (node.op != "NOT" and kind not in _NUMERIC):
            self._report(TYPE, node.line, f"{node.op} cannot be applied to {kind}")
            return None
        return kind

    def _binary(self, node: Binary) -> str | None:
        left, right = self.type_of(node.left), self.type_of(node.right)
        if left is None or right is None:
            return None
        both = {left, right}
        if node.op in _LOGIC and both == {"BOOL"}:
            return "BOOL"
        if node.op in ("==", "<>") and compatible(left, right) and both.isdisjoint(self._system.structs):
            return "BOOL"
        if node.op in ("<", ">", "<=", ">=") and both <= _NUMERIC:
            return "BOOL"
        if node.op in ("+", "-", "*", "/") and both <= _NUMERIC:
            return "REAL" if "REAL" in both else "INT"
        if node.op == ":" and both <= FRAME_TYPES:
            return right
        self._report(TYPE, node.line, f"{left} {node.op} {right} is not allowed")
        return None

    def _require(self, node: Expr, wanted: str, what: str) -> None:
        kind = self.type_of(node, wanted if wanted in self._system.structs else None)
        if kind is not None and not compatible(wanted, kind):
            self._report(TYPE, node.line, f"{what} must be {wanted}, not {kind}")

    # -- statements ------------------------------------------------------------------

    def statement(self, stmt: Stmt) -> None:
        if isinstance(stmt, Assign):
            self._assign(stmt)
        elif isinstance(stmt, CallStatement):
            self._call(stmt.call, as_statement=True)
        elif isinstance(stmt, Motion):
            self._motion(stmt)
        elif isinstance(stmt, If):
            self._require(stmt.condition, "BOOL", "IF condition")
        elif isinstance(stmt, Loop):
            if stmt.condition is not None:
                self._require(stmt.condition, "BOOL", f"{stmt.kind} condition")
            for part in (stmt.counter, stmt.first, stmt.last, stmt.step):
                if part is not None:
                    self._require(part, "INT", "FOR value")
        elif isinstance(stmt, Switch):
            kind = self.type_of(stmt.selector)
            for values, _ in stmt.cases:
                for value in values:
                    self._require(value, kind or "INT", "CASE value")
        elif isinstance(stmt, Wait):
            self._require(stmt.value, "REAL" if stmt.kind == "SEC" else "BOOL", f"WAIT {stmt.kind} value")
        elif isinstance(stmt, InterruptDeclare):
            self._require(stmt.condition, "BOOL", "interrupt condition")
            self._call(stmt.handler, as_statement=True)
            self._priority(stmt.priority, stmt.line)
        elif isinstance(stmt, InterruptSwitch) and stmt.priority is not None:
            self._priority(stmt.priority, stmt.line)

    def _priority(self, priority: int, line: int) -> None:
        ranges = self._system.interrupt_priorities
        if not any(low <= priority <= high for low, high in ranges):
            allowed = ", ".join(f"{low}..{high}" for low, high in ranges)
            self._report(STRUCTURE, line, f"interrupt priority {priority} is not available ({allowed})")

    def _assign(self, stmt: Assign) -> None:
        kind = self._variable(stmt.target)
        info = self._system.variables.get(stmt.target.name)
        if info is not None and info.read_only:
            self._report(TYPE, stmt.line, f"{stmt.target.name} is read-only")
        if kind is not None:
            self._require(stmt.value, kind, f"value of {stmt.target.name}")

    def _motion(self, stmt: Motion) -> None:
        for target in (stmt.via, stmt.target):
            if target is None:
                continue
            kind = self.type_of(target)
            allowed = FRAME_TYPES | (AXIS_TYPES if stmt.kind == "PTP" else set())
            if kind is not None and kind not in allowed:
                self._report(TYPE, stmt.line, f"{stmt.kind} cannot move to a target of type {kind}")


def _check_interrupt_statements(module: Module, findings: list[Finding]) -> None:
    handlers = {s.handler.name for r in module.routines for s in walk(r.body) if isinstance(s, InterruptDeclare)}
    for routine in module.routines:
        if routine.name in handlers:
            continue
        for stmt in walk(routine.body):
            if isinstance(stmt, Simple) and stmt.kind in ("BRAKE", "RESUME"):
                findings.append(Finding(STRUCTURE, stmt.line, f"{stmt.kind} outside an interrupt routine aborts the program"))


def check(module: Module, file_stem: str | None = None) -> list[Finding]:
    """All static findings of a module, in line order."""
    findings: list[Finding] = []
    if file_stem is not None and module.main.name != file_stem.upper():
        findings.append(Finding(STRUCTURE, module.main.line, f"the first program {module.main.name} must have the file name {file_stem}"))
    limit = load_system().name_max_length
    if file_stem is not None and len(file_stem) > limit:
        findings.append(Finding(STRUCTURE, module.main.line, f"file name {file_stem} is longer than {limit} characters"))
    for routine in module.routines:
        checker = _RoutineChecker(module, routine, findings)
        for stmt in walk(routine.body):
            checker.statement(stmt)
    _check_interrupt_statements(module, findings)
    return sorted(findings, key=lambda f: f.line)
