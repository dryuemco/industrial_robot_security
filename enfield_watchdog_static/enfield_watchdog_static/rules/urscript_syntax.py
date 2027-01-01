# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Reads a URScript program by the grammar of the URScript manual.

The manual gives no formal grammar. Forms that it does not show and does not rule out
(semicolons between statements, a comma at the end of a list) are accepted.
"""

from __future__ import annotations

import re
from functools import lru_cache

from enfield_watchdog_static.rules.syntax_reader import (
    END, LINE_END, NUMBER, SIGN, TEXT, Block, Branch, Parameter, ProgramTree, Routine, Statement, SyntaxFault, Token,
    TokenReader, tokenize,
)

_TOKEN_RE = re.compile(
    r"""(?P<skip>[ \t\f\v]+|\#[^\n]*)
    |(?P<line_end>[\n;])
    |(?P<text>"[^"\n]*"|'[^'\n]*')
    |(?P<number>(?:0[xX][0-9A-Fa-f]+|(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)(?![\w.]))
    |(?P<word>[^\W\d]\w*)
    |(?P<sign>==|!=|<=|>=|\*\*|[-+*/%]=|//|[-+*/%=<>()\[\],:.$])""",
    re.VERBOSE,
)
_RESERVED = frozenset(
    "and break continue def elif else end enter_critical exit_critical False global halt if join kill local not or pass "
    "return run sec thread True while xor".split()
)
_BINARY = ("+", "-", "*", "/", "%", "==", "!=", "<", ">", "<=", ">=", "and", "or", "xor")
_UNARY = ("not", "+", "-")
_ALONE = ("break", "continue", "halt", "pass", "enter_critical", "exit_critical")
_BLOCK_WORDS = ("end", "elif", "else")


def _without_inner_line_ends(tokens: list[Token]) -> list[Token]:
    """A statement goes on in the next line while a bracket is open."""
    kept, depth = [], 0
    for token in tokens:
        if token.kind == SIGN:
            depth = max(0, depth + (token.text in "([") - (token.text in ")]"))
        if token.kind != LINE_END or depth == 0:
            kept.append(token)
    return kept


class _UrscriptReader(TokenReader):
    reserved = _RESERVED
    spelling = staticmethod(str)

    def __init__(self, tokens: list[Token]) -> None:
        super().__init__(tokens)
        self._routines: dict[str, Routine] = {}

    def program(self) -> ProgramTree:
        self._empty_lines()
        if self.current.kind == END:
            self.fail("a statement")
        body = []
        while self.current.kind != END:
            body += self._statement()
        return ProgramTree(self._routines, body, frozenset())

    def _empty_lines(self) -> None:
        while self.current.kind == LINE_END:
            self.step()

    def _block(self, *ends: str) -> list[Statement | Block]:
        self.expect(":")
        self._empty_lines()
        found = []
        while not self.at(*ends):
            found += self._statement()
        return found

    def _condition(self) -> list[Token]:
        start = self._position
        self._expression()
        return self._since(start)

    def _statement(self) -> list[Statement | Block]:
        """One statement. A function inside another one joins the routines and leaves an empty list."""
        start, kind = self._position, self.current.text
        found: list[Statement | Block] = []
        if self.accept("def", "thread", "sec"):
            name = self.name("the name of the function").text
            self.expect("(")
            parameters = []
            while not self.at(")"):
                parameters.append(Parameter(self.name("the name of a parameter").text))
                if self.accept("="):
                    self._expression()
                if not self.accept(","):
                    break
            self.expect(")")
            self._routines[name] = Routine(name, kind, self._block("end"), [], parameters)
            self.expect("end")
        elif self.accept("if"):
            branches = [Branch(self._condition(), self._block("elif", "else", "end"))]
            while self.accept("elif"):
                branches.append(Branch(self._condition(), self._block("elif", "else", "end")))
            if self.accept("else"):
                branches.append(Branch([], self._block("end")))
            self.expect("end")
            found = [Block(branches)]
        elif self.accept("while"):
            found = [Block([Branch(self._condition(), self._block("end"))], is_loop=True)]
            self.expect("end")
        elif self.accept("$"):
            while self.current.kind in (NUMBER, TEXT):
                self.step()
        else:
            self._simple_statement()
            found = [Statement(self._since(start))]
        if self.current.kind not in (LINE_END, END) and not self.at(*_BLOCK_WORDS):
            self.fail("the end of the statement")
        self._empty_lines()
        return found

    def _simple_statement(self) -> None:
        if self.accept(*_ALONE):
            return
        if self.accept("return"):
            if self.current.kind not in (LINE_END, END) and not self.at(*_BLOCK_WORDS):
                self._expression()
        elif self.accept("join", "kill"):
            self._expression()
        elif self.accept("run"):
            if not self._reference("a thread"):
                self.fail("the brackets of a call")
        elif self.accept("local", "global"):
            self.name("a name")
            if self.accept("="):
                self._expression()
        else:
            first = self.current
            called = self._reference("a statement")
            if self.accept("="):
                self._expression()
            elif not called:
                raise SyntaxFault(first.line, f"{first} is no statement")

    # --- values ------------------------------------------------------------

    def _expression(self) -> None:
        self._value()
        while self.accept(*_BINARY):
            self._value()

    def _value(self) -> None:
        while self.accept(*_UNARY):
            pass
        if self.current.kind in (NUMBER, TEXT):
            self.step()
        elif self.accept("True", "False"):
            pass
        elif self.accept("run"):
            self._reference("a thread")
        elif self.accept("("):
            self._expression()
            self.expect(")")
            self._trailers()
        elif self.at("["):
            self._list("[", "]")
            self._trailers()
        else:
            self._reference("a value")

    def _reference(self, what: str) -> bool:
        """A name with what follows it. True when it ends with a call."""
        name = self.name(what)
        if name.text == "p" and self.at("["):
            self._list("[", "]")
        return self._trailers()

    def _trailers(self) -> bool:
        called = False
        while self.at("(", "[", "."):
            called = self.at("(")
            if called:
                self._list("(", ")")
            elif self.accept("."):
                self.name("the name of a member")
            else:
                self._list("[", "]")
        return called

    def _list(self, begin: str, end: str) -> None:
        self.expect(begin)
        while not self.at(end):
            if begin == "(" and self.ahead().word == "=":
                self.name("the name of an argument")
                self.step()
            self._expression()
            if not self.accept(","):
                break
        self.expect(end)


@lru_cache(maxsize=4)
def read_urscript(code: str) -> ProgramTree:
    """The blocks of a program. Raises the first syntax fault."""
    return _UrscriptReader(_without_inner_line_ends(tokenize(code, _TOKEN_RE, case_sensitive=True))).program()


def urscript_syntax_fault(code: str) -> SyntaxFault | None:
    """The first syntax fault of a program, None when it follows the grammar."""
    try:
        read_urscript(code)
    except SyntaxFault as fault:
        return fault
    return None
