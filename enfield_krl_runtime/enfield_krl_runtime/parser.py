# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Strict lexer and recursive-descent parser for the supported KRL subset.

Anything outside the subset is an error: KRL that exists but is not supported here
is reported as "unsupported", everything else as "syntax" or "structure".
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from enfield_krl_runtime.errors import STRUCTURE, SYNTAX, UNSUPPORTED, KrlError
from enfield_krl_runtime.nodes import (
    Assign,
    Binary,
    Call,
    CallStatement,
    Declaration,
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
)
from enfield_krl_runtime.system import load_system

_TOKEN = re.compile(
    r"""(?P<REAL>\d+\.\d*(?:[eE][+-]?\d+)?|\.\d+(?:[eE][+-]?\d+)?|\d+[eE][+-]?\d+)
      |(?P<INT>\d+)
      |(?P<BITS>'(?:[Bb][01]+|[Hh][0-9A-Fa-f]+)')
      |(?P<NAME>[A-Za-z_$][A-Za-z0-9_$]*)
      |(?P<STRING>"[^"]*")
      |(?P<OP>==|<>|<=|>=|[-+*/:=<>(){}\[\],.\#])
      |(?P<SPACE>[ \t]+)""",
    re.VERBOSE,
)

_BASE_TYPES = {"INT", "REAL", "BOOL", "CHAR"}
_UNSUPPORTED = {
    "ANIN", "ANOUT", "B_AND", "B_EXOR", "B_NOT", "B_OR", "CIRC_REL", "DEFDAT", "DEFFCT", "ENUM", "EXT",
    "EXTFCT", "GOTO", "IMPORT", "LIN_REL", "PTP_REL", "PULSE", "SCIRC", "SIGNAL", "SLIN", "SPLINE",
    "SPTP", "STRUC", "TRIGGER",
}
_KEYWORDS = _BASE_TYPES | _UNSUPPORTED | {
    "AND", "BRAKE", "CASE", "CIRC", "CONTINUE", "C_DIS", "C_ORI", "C_PTP", "C_VEL", "DECL", "DEF", "DEFAULT",
    "DO", "ELSE", "END", "ENDFOR", "ENDIF", "ENDLOOP", "ENDSWITCH", "ENDWHILE", "EXIT", "EXOR", "FALSE", "FOR",
    "GLOBAL", "HALT", "IF", "INTERRUPT", "LIN", "LOOP", "NOT", "OR", "PTP", "REPEAT", "RESUME", "RETURN", "SWITCH",
    "THEN", "TO", "TRUE", "UNTIL", "WAIT", "WHEN", "WHILE",
}
_APPROXIMATION = ("C_DIS", "C_PTP", "C_VEL", "C_ORI")
_EOL = "EOL"

# Relational operators bind weakest (RefGuideR4.1, 2.1.6.6).
_OPERATOR_LEVELS = (
    ("==", "<>", "<", ">", "<=", ">="), ("OR",), ("EXOR",), ("AND",), ("+", "-"), ("*", "/"), (":",),
)


@dataclass(frozen=True)
class Token:
    kind: str
    text: str
    line: int


def tokenize(source: str) -> list[Token]:
    """Tokens with one EOL per non-empty line. Comments and '&' header lines are dropped."""
    tokens: list[Token] = []
    for number, raw in enumerate(source.splitlines(), 1):
        if raw.startswith("&"):
            if tokens:
                raise KrlError(STRUCTURE, number, "'&' header lines must come before the first DEF")
            continue
        before = len(tokens)
        _tokenize_line(raw, number, tokens)
        if len(tokens) > before:
            tokens.append(Token(_EOL, "end of line", number))
        elif not tokens and raw.strip():
            raise KrlError(STRUCTURE, number, "comment before the first DEF; put it inside the program")
    return tokens


def _tokenize_line(raw: str, number: int, tokens: list[Token]) -> None:
    position = 0
    while position < len(raw) and raw[position] != ";":
        match = _TOKEN.match(raw, position)
        if match is None:
            raise KrlError(SYNTAX, number, f"unexpected character {raw[position]!r}")
        position = match.end()
        kind, text = match.lastgroup or "", match.group()
        if kind == "SPACE":
            continue
        if kind == "NAME":
            text = text.upper()
            if text in _UNSUPPORTED:
                raise KrlError(UNSUPPORTED, number, f"{text} is KRL but not supported by this checker")
            if text in _KEYWORDS:
                kind = "KEYWORD"
        tokens.append(Token(kind, text, number))


class _Parser:
    def __init__(self, tokens: list[Token]) -> None:
        self._tokens = tokens
        self._pos = 0
        self._end = Token("EOF", "end of file", tokens[-1].line if tokens else 1)

    # -- token access --------------------------------------------------------

    @property
    def _token(self) -> Token:
        return self._peek(0)

    def _peek(self, offset: int) -> Token:
        index = self._pos + offset
        return self._tokens[index] if index < len(self._tokens) else self._end

    def _fail(self, expected: str) -> KrlError:
        return KrlError(SYNTAX, self._token.line, f"expected {expected}, found '{self._token.text}'")

    def _at(self, *texts: str) -> bool:
        return self._token.kind in ("KEYWORD", "OP") and self._token.text in texts

    def _take(self, *texts: str) -> bool:
        found = self._at(*texts)
        self._pos += found
        return found

    def _take_word(self, *words: str) -> str | None:
        """Take a word that KRL uses only in one place and that is not a reserved keyword."""
        token = self._token
        if token.kind in ("NAME", "KEYWORD") and token.text in words:
            self._pos += 1
            return token.text
        return None

    def _expect(self, text: str) -> Token:
        token = self._token
        if not self._take(text):
            raise self._fail(f"'{text}'")
        return token

    def _name(self, what: str) -> str:
        token = self._token
        if token.kind != "NAME":
            raise self._fail(what)
        limit = load_system().name_max_length
        if len(token.text) > limit:
            raise KrlError(STRUCTURE, token.line, f"name {token.text} is longer than {limit} characters")
        self._pos += 1
        return token.text

    def _integer(self, what: str) -> int:
        token = self._token
        if token.kind != "INT":
            raise self._fail(what)
        self._pos += 1
        return int(token.text)

    def _eol(self) -> None:
        if self._token.kind != _EOL:
            raise self._fail("end of line")
        self._pos += 1

    # -- module and declarations ----------------------------------------------

    def module(self) -> Module:
        routines: list[RoutineDef] = []
        while self._token.kind != "EOF":
            routine = self._routine()
            if any(r.name == routine.name for r in routines):
                raise KrlError(STRUCTURE, routine.line, f"routine {routine.name} is defined twice")
            routines.append(routine)
        if not routines:
            raise KrlError(SYNTAX, 1, "no DEF found")
        return Module(tuple(routines))

    def _routine(self) -> RoutineDef:
        self._take("GLOBAL")
        line = self._expect("DEF").line
        name = self._name("a program name")
        self._expect("(")
        if not self._at(")"):
            raise KrlError(UNSUPPORTED, line, "routine parameters are not supported by this checker")
        self._expect(")")
        self._eol()
        declarations: list[Declaration] = []
        while self._is_declaration():
            declarations += self._declaration()
        body = self._block("END")
        self._expect("END")
        self._eol()
        return RoutineDef(line, name, tuple(declarations), body)

    def _is_declaration(self) -> bool:
        return self._at("DECL", *_BASE_TYPES) or (self._token.kind == "NAME" and self._peek(1).kind == "NAME")

    def _declaration(self) -> list[Declaration]:
        line = self._token.line
        self._take("DECL")
        type_name = self._token.text
        if self._token.kind != "NAME" and type_name not in _BASE_TYPES:
            raise self._fail("a data type")
        self._pos += 1
        found = []
        while True:
            name = self._name("a variable name")
            if name.startswith("$"):
                raise KrlError(STRUCTURE, line, f"{name}: '$' is reserved for system variables")
            size = None
            if self._take("["):
                size = self._integer("an array size")
                self._expect("]")
            found.append(Declaration(line, type_name, name, size))
            if not self._take(","):
                break
        self._eol()
        return found

    # -- statements --------------------------------------------------------------

    def _block(self, *ends: str) -> tuple[Stmt, ...]:
        statements: list[Stmt] = []
        while not self._at(*ends):
            if self._token.kind == "EOF":
                raise self._fail(" or ".join(ends))
            if self._is_declaration():
                raise KrlError(STRUCTURE, self._token.line, "declaration after the first statement")
            statements.append(self._statement())
        return tuple(statements)

    def _statement(self) -> Stmt:
        token = self._token
        handlers = {
            "IF": self._if, "FOR": self._for, "WHILE": self._while, "REPEAT": self._repeat, "LOOP": self._loop,
            "SWITCH": self._switch, "WAIT": self._wait, "INTERRUPT": self._interrupt, "GLOBAL": self._interrupt,
            "PTP": self._motion, "LIN": self._motion, "CIRC": self._motion, "BRAKE": self._brake,
        }
        if token.kind == "KEYWORD" and token.text in handlers:
            return handlers[token.text]()
        if self._take("HALT", "RETURN", "RESUME", "EXIT", "CONTINUE"):
            self._eol()
            return Simple(token.line, token.text)
        if token.kind != "NAME":
            raise self._fail("a statement")
        target = self._reference()
        if isinstance(target, Call):
            self._eol()
            return CallStatement(token.line, target)
        self._expect("=")
        value = self._expression()
        self._eol()
        return Assign(token.line, target, value)

    def _brake(self) -> Stmt:
        line = self._expect("BRAKE").line
        self._take_word("F")
        self._eol()
        return Simple(line, "BRAKE")

    def _if(self) -> Stmt:
        line = self._expect("IF").line
        condition = self._expression()
        self._expect("THEN")
        self._eol()
        then = self._block("ELSE", "ENDIF")
        otherwise: tuple[Stmt, ...] = ()
        if self._take("ELSE"):
            self._eol()
            otherwise = self._block("ENDIF")
        self._close("ENDIF")
        return If(line, condition, then, otherwise)

    def _close(self, keyword: str) -> None:
        self._expect(keyword)
        self._eol()

    def _for(self) -> Stmt:
        line = self._expect("FOR").line
        counter = Variable(line, self._name("a counter variable"))
        self._expect("=")
        first = self._expression()
        self._expect("TO")
        last = self._expression()
        step = self._expression() if self._take_word("STEP") else None
        self._eol()
        body = self._block("ENDFOR")
        self._close("ENDFOR")
        return Loop(line, "FOR", body, counter=counter, first=first, last=last, step=step)

    def _while(self) -> Stmt:
        line = self._expect("WHILE").line
        condition = self._expression()
        self._eol()
        body = self._block("ENDWHILE")
        self._close("ENDWHILE")
        return Loop(line, "WHILE", body, condition)

    def _repeat(self) -> Stmt:
        line = self._expect("REPEAT").line
        self._eol()
        body = self._block("UNTIL")
        self._expect("UNTIL")
        condition = self._expression()
        self._eol()
        return Loop(line, "REPEAT", body, condition)

    def _loop(self) -> Stmt:
        line = self._expect("LOOP").line
        self._eol()
        body = self._block("ENDLOOP")
        self._close("ENDLOOP")
        return Loop(line, "LOOP", body)

    def _switch(self) -> Stmt:
        line = self._expect("SWITCH").line
        selector = self._expression()
        self._eol()
        cases = []
        while self._take("CASE"):
            values = [self._expression()]
            while self._take(","):
                values.append(self._expression())
            self._eol()
            cases.append((tuple(values), self._block("CASE", "DEFAULT", "ENDSWITCH")))
        if not cases:
            raise self._fail("'CASE'")
        default: tuple[Stmt, ...] = ()
        if self._take("DEFAULT"):
            self._eol()
            default = self._block("ENDSWITCH")
        self._close("ENDSWITCH")
        return Switch(line, selector, tuple(cases), default)

    def _wait(self) -> Stmt:
        line = self._expect("WAIT").line
        kind = self._take_word("SEC", "FOR")
        if kind is None:
            raise self._fail("SEC or FOR")
        value = self._expression()
        self._eol()
        return Wait(line, kind, value)

    def _interrupt(self) -> Stmt:
        line = self._token.line
        self._take("GLOBAL")
        self._expect("INTERRUPT")
        if self._take("DECL"):
            priority = self._integer("an interrupt priority")
            self._expect("WHEN")
            condition = self._expression()
            self._expect("DO")
            handler = self._reference()
            if not isinstance(handler, Call):
                raise KrlError(UNSUPPORTED, line, "only a routine call is supported as interrupt action")
            self._eol()
            return InterruptDeclare(line, priority, condition, handler)
        action = self._take_word("ON", "OFF", "ENABLE", "DISABLE")
        if action is None:
            raise self._fail("DECL, ON, OFF, ENABLE or DISABLE")
        number = self._integer("an interrupt priority") if self._token.kind == "INT" else None
        self._eol()
        return InterruptSwitch(line, action, number)

    def _motion(self) -> Stmt:
        token = self._token
        self._pos += 1
        via = None
        target = self._expression()
        if token.text == "CIRC":
            via = target
            self._expect(",")
            target = self._expression()
            if self._at(","):
                raise KrlError(UNSUPPORTED, token.line, "CA is not supported by this checker")
        approximate = self._peek(-1).text if self._take(*_APPROXIMATION) else None
        if approximate == "C_PTP" and token.text != "PTP":
            raise KrlError(SYNTAX, token.line, f"C_PTP is not allowed after {token.text}")
        self._eol()
        return Motion(token.line, token.text, target, via, approximate)

    # -- expressions ---------------------------------------------------------------

    def _expression(self) -> Expr:
        return self._binary(0)

    def _binary(self, level: int) -> Expr:
        if level == len(_OPERATOR_LEVELS):
            return self._unary()
        left = self._binary(level + 1)
        while self._at(*_OPERATOR_LEVELS[level]):
            token = self._token
            self._pos += 1
            left = Binary(token.line, token.text, left, self._binary(level + 1))
        return left

    def _unary(self) -> Expr:
        token = self._token
        if self._take("NOT", "+", "-"):
            return Unary(token.line, token.text, self._unary())
        return self._primary()

    def _primary(self) -> Expr:
        token = self._token
        value = self._literal_value(token)
        if value is not None:
            self._pos += 1
            return value
        if self._take("#"):
            return Literal(token.line, "ENUM", self._name("an enumeration constant"))
        if self._take("("):
            inner = self._expression()
            self._expect(")")
            return inner
        if self._take("{"):
            return self._struct(token.line)
        if token.kind == "NAME":
            return self._reference()
        raise self._fail("an expression")

    @staticmethod
    def _literal_value(token: Token) -> Literal | None:
        if token.kind == "INT":
            return Literal(token.line, "INT", int(token.text))
        if token.kind == "BITS":
            return Literal(token.line, "INT", int(token.text[2:-1], 2 if token.text[1] in "Bb" else 16))
        if token.kind == "REAL":
            return Literal(token.line, "REAL", float(token.text))
        if token.kind == "STRING":
            return Literal(token.line, "STRING", token.text[1:-1])
        if token.kind == "KEYWORD" and token.text in ("TRUE", "FALSE"):
            return Literal(token.line, "BOOL", token.text == "TRUE")
        return None

    def _struct(self, line: int) -> Struct:
        type_name = None
        if self._token.kind == "NAME" and self._peek(1).text == ":":
            type_name = self._name("a structure type")
            self._expect(":")
        fields: list[tuple[str, Expr]] = []
        while True:
            name = self._name("a component name")
            if any(name == other for other, _ in fields):
                raise KrlError(SYNTAX, line, f"component {name} is given twice")
            fields.append((name, self._unary()))
            if not self._take(","):
                break
        self._expect("}")
        return Struct(line, type_name, tuple(fields))

    def _reference(self) -> Variable | Call:
        line = self._token.line
        name = self._name("a name")
        if self._take("("):
            args: list[Expr | None] = []
            while not self._at(")"):
                args.append(None if self._at(",") else self._expression())
                if not self._take(","):
                    break
            self._expect(")")
            return Call(line, name, tuple(args))
        index = None
        if self._take("["):
            index = self._expression()
            self._expect("]")
        path = []
        while self._take("."):
            path.append(self._name("a component name"))
        return Variable(line, name, index, tuple(path))


def parse(source: str) -> Module:
    """Parse a .src file; raises KrlError at the first problem."""
    return _Parser(tokenize(source)).module()
