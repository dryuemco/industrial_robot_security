# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Reads a KRL program by the grammar of KSS 8.

KRL has one statement per line. Statements that no rule looks at (triggers, analog outputs,
asynchronous axes) are only checked for closed brackets, so a rare form is not refused.
"""

from __future__ import annotations

import re
from functools import lru_cache
from typing import Final

from enfield_core.motion_words import KRL_MOTION_WORDS
from enfield_watchdog_static.rules.syntax_reader import (
    END, LINE_END, NUMBER, TEXT, WORD, Block, Branch, Declaration, Parameter, ProgramTree, Routine, Statement, SyntaxFault,
    Token, TokenReader, tokenize,
)

LONGEST_NAME: Final = 24

_TOKEN_RE = re.compile(
    r"""(?P<skip>[ \t\f\v]+|;[^\n]*)
    |(?P<line_end>\n)
    |(?P<text>"[^"\n]*")
    |(?P<number>'(?:[Bb][01]+|[Hh][0-9A-Fa-f]+)'|(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?(?![\w.$]))
    |(?P<word>[^\W\d][\w$]*|\$\w[\w$]*)
    |(?P<unfinished>!)
    |(?P<sign>==|<>|<=|>=|[-+*/=:<>(){}\[\],.\#&])""",
    re.VERBOSE,
)
_HEADER_RE = re.compile(r"(?:[ \t]*(?:;[^\n]*|&[^\n]*)?\n)*")
_HEADER_LINE_RE = re.compile(r"^[ \t]*&[^\n]*", re.MULTILINE)

_RESERVED = frozenset(
    "and anin anout b_and b_exor b_not b_or brake case ccontinue confirm const continue decl def defdat default deffct do "
    "else end enddat endfct endfor endif endloop endspline endswitch endwhile enum exit exor ext extfct false for global "
    "goto halt if import interrupt loop not or repeat resume return signal struc switch then to trigger true until wait "
    "when while".split()
) | {word.lower() for word in KRL_MOTION_WORDS}
_BINARY = ("+", "-", "*", "/", ":", "==", "<>", "<", ">", "<=", ">=", "and", "or", "exor", "b_and", "b_or", "b_exor")
_UNARY = ("not", "b_not", "+", "-")
_TYPES = (
    "int", "real", "bool", "char", "axis", "e6axis", "frame", "pos", "e6pos", "load", "inertia", "fdat", "ldat", "pdat",
)
"""Types that the system knows. A declaration with another type needs DECL."""
_LINE_KINDS = (LINE_END, END)

_CIRCLES = ("circ", "circ_rel", "scirc", "scirc_rel")
_SPLINE_BLOCKS = ("spline", "ptp_spline")
_APPROXIMATIONS = ("c_ptp", "c_dis", "c_vel", "c_ori", "c_spl")
_ALONE = ("halt", "exit", "continue", "resume")
_LOOSE_STATEMENTS = (
    "trigger", "anin", "anout", "confirm", "const_vel", "time_block", "stop", "asycont", "asystop", "asycancel", "on_error_proceed",
)
"""Statements that only need closed brackets."""
_LOOSE_DECLARATIONS = ("ext", "extfct", "import", "signal", "enum", "struc")
_CLOSING = {"(": ")", "[": "]", "{": "}"}


class _KrlReader(TokenReader):
    reserved = _RESERVED

    def __init__(self, tokens: list[Token]) -> None:
        super().__init__(tokens)
        self._routines: dict[str, Routine] = {}
        self._declarations: list[Declaration] = []

    def name(self, what: str) -> Token:
        token = super().name(what)
        if len(token.text) > LONGEST_NAME and not token.text.startswith("$"):
            raise SyntaxFault(token.line, f"the name {token} has more than {LONGEST_NAME} characters")
        return token

    @property
    def _at_line_end(self) -> bool:
        return self.current.kind in _LINE_KINDS

    def _line_end(self) -> None:
        if not self._at_line_end:
            self.fail("the end of the line")
        self._empty_lines()

    def _empty_lines(self) -> None:
        while self.current.kind == LINE_END:
            self.step()

    # --- file --------------------------------------------------------------

    def file(self) -> ProgramTree:
        self._empty_lines()
        while True:
            self.accept("global")
            if self.accept("def"):
                self._routine("end")
            elif self.accept("deffct"):
                self._type()
                self._routine("endfct")
            elif self.accept("defdat"):
                self._data_list()
            else:
                self.fail("'DEF', 'DEFFCT' or 'DEFDAT'")
            if self.current.kind == END:
                return ProgramTree(self._routines, [], frozenset(self._data), self._declarations)

    def _type(self) -> None:
        self.name("a data type")
        if self.at("["):
            self._index()

    def _routine(self, end: str) -> None:
        name = self.name("the name of the routine").word
        parameters, declarations = [], []
        self.expect("(")
        while not self.at(")"):
            parameter = self.name("the name of a parameter").word
            if self.at("["):
                self._index()
            self.expect(":")
            parameters.append(Parameter(parameter, is_shared=self.at("out")))
            self.expect("in", "out")
            if not self.accept(","):
                break
        self.expect(")")
        self._line_end()
        while self._at_declaration:
            declarations += self._declaration()
            self._line_end()
        self._routines[name] = Routine(name, "def", self._statements(end), [], parameters, declarations)
        self._close(end)

    def _data_list(self) -> None:
        self.name("the name of the data list")
        self.accept("public")
        self._line_end()
        while not self.at("enddat"):
            if self._at_declaration:
                self._declarations += self._declaration()
            else:
                start = self._position
                self._reference()
                reference = self._since(start)
                self._assignment()
                if len(reference) == 1:
                    value = self._since(start)[2:]
                    self._declarations.append(Declaration("", reference[0].word, [], value))
            self._line_end()
        self._close("enddat")

    def _close(self, end: str) -> None:
        self.expect(end)
        self._line_end()

    # --- declarations ------------------------------------------------------

    @property
    def _at_declaration(self) -> bool:
        if self.at("global"):
            return self.ahead().word != "interrupt"
        return self.at("decl", "const", *_LOOSE_DECLARATIONS) or (self.at(*_TYPES) and self.ahead().kind == WORD)

    def _declaration(self) -> list[Declaration]:
        while self.accept("decl", "global", "const"):
            pass
        if self.accept(*_LOOSE_DECLARATIONS):
            self._rest_of_line()
            return []
        kind, found = self.name("a data type").word, []
        while True:
            name = self.name("the name of the data").word
            self._data.add(name)
            start = self._position
            if self.at("["):
                self._index()
            sizes = self._since(start)[1:-1]
            found.append(Declaration(kind, name, sizes, self._condition() if self.accept("=") else []))
            if not self.accept(","):
                return found

    # --- statements --------------------------------------------------------

    def _statements(self, *ends: str) -> list[Statement | Block]:
        found = []
        while not self.at(*ends):
            found.append(self._statement())
            self._line_end()
        return found

    def _block(self, end: str) -> list[Statement | Block]:
        self._line_end()
        body = self._statements(end)
        self.expect(end)
        return body

    def _condition(self) -> list[Token]:
        start = self._position
        self._expression()
        return self._since(start)

    def _statement(self) -> Statement | Block:
        start, word = self._position, self.current.word
        if self._at_declaration:
            self.fail("the declarations in front of the first statement")
        if self.accept("if"):
            return self._if()
        if self.accept("switch"):
            return self._switch()
        if self.accept("for"):
            self._reference()
            self.expect("=")
            self._expression()
            self.expect("to")
            self._expression()
            if self.accept("step"):
                self._expression()
            return Block([Branch(self._since(start), self._block("endfor"))], is_loop=True)
        if self.accept("while"):
            condition = self._condition()
            return Block([Branch(condition, self._block("endwhile"))], is_loop=True)
        if self.accept("loop"):
            return Block([Branch([], self._block("endloop"))], is_loop=True)
        if self.accept("repeat"):
            body = self._block("until")
            self._expression()
            return Block([Branch([], body)], is_loop=True)
        if word in _SPLINE_BLOCKS:
            self.step()
            self._motion_options()
            head = Statement(self._since(start))
            body = self._block("endspline")
            self._motion_options()
            return Block([Branch([], [head, *body])])
        if self.accept("goto"):
            self.name("a label")
        elif self.accept("return"):
            if not self._at_line_end:
                self._expression()
        elif self.accept("wait"):
            self.expect("sec", "for")
            self._expression()
        elif self.at("global", "interrupt"):
            self._interrupt()
        elif self.accept("brake"):
            self.accept("f")
        elif self.accept(*_ALONE):
            pass
        elif word in _MOTIONS:
            self._motion()
        elif self.accept(*_LOOSE_STATEMENTS):
            self._rest_of_line()
        else:
            self._call_or_assignment()
        return Statement(self._since(start))

    def _call_or_assignment(self) -> None:
        if self.current.kind != WORD or self.current.word in _RESERVED:
            self.fail("a statement")
        if self.ahead().word == ":" and self.ahead(2).kind in _LINE_KINDS:
            self.name("a label")
            self.step()
        elif not self._reference():
            self._assignment()

    def _assignment(self) -> None:
        self.expect("=")
        self._expression()

    def _if(self) -> Block:
        condition = self._condition()
        self.expect("then")
        self._line_end()
        branches = [Branch(condition, self._statements("else", "endif"))]
        if self.accept("else"):
            self._line_end()
            branches.append(Branch([], self._statements("endif")))
        self.expect("endif")
        return Block(branches)

    def _switch(self) -> Block:
        self._expression()
        self._line_end()
        if not self.at("case"):
            self.fail("'CASE'")
        branches = []
        while self.accept("case"):
            start = self._position
            self._expression()
            while self.accept(","):
                self._expression()
            values = self._since(start)
            self._line_end()
            branches.append(Branch(values, self._statements("case", "default", "endswitch")))
        if self.accept("default"):
            self._line_end()
            branches.append(Branch([], self._statements("endswitch")))
        self.expect("endswitch")
        return Block(branches)

    def _interrupt(self) -> None:
        self.accept("global")
        self.expect("interrupt")
        if self.accept("decl"):
            self._expression()
            self.expect("when")
            self._expression()
            self.expect("do")
            self._statement()
            return
        self.expect("on", "off", "enable", "disable")
        if not self._at_line_end:
            self._expression()

    def _motion(self) -> None:
        circle = self.step().word in _CIRCLES
        self._expression()
        if circle:
            self.expect(",")
            self._expression()
            if self.accept(","):
                self.expect("ca")
                self._expression()
        self._motion_options()

    def _motion_options(self) -> None:
        while not self._at_line_end:
            if self.accept("with"):
                while True:
                    self._reference()
                    self._assignment()
                    if not self.accept(","):
                        break
            elif self.accept("#"):
                self.expect("base", "tool")
            else:
                self.expect(*_APPROXIMATIONS)
                self.accept(",")

    def _rest_of_line(self) -> None:
        if self._at_line_end:
            self.fail("the rest of the statement")
        open_brackets: list[str] = []
        while not self._at_line_end:
            word = self.current.word
            if word in _CLOSING:
                open_brackets.append(_CLOSING[word])
            elif word in _CLOSING.values() and (not open_brackets or open_brackets.pop() != word):
                self.fail("closed brackets")
            self.step()
        if open_brackets:
            self.expect(open_brackets[-1])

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
        elif self.accept("true", "false"):
            pass
        elif self.accept("#"):
            if self.current.kind != WORD:
                self.fail("the name of a constant")
            self.step()
        elif self.accept("("):
            self._expression()
            self.expect(")")
        elif self.accept("{"):
            self._components()
        else:
            self._reference()

    def _components(self) -> None:
        if self.ahead().word == ":":
            self.name("a data type")
            self.step()
        while True:
            self.name("the name of a component")
            if self.at("["):
                self._index()
            self._expression()
            if not self.accept(","):
                break
        self.expect("}")

    def _reference(self) -> bool:
        """Data or a call. True when it ends with a call."""
        self.name("a name")
        while self.at("[", "."):
            if self.accept("."):
                if self.current.kind != WORD:
                    self.fail("the name of a component")
                self.step()
            else:
                self._index()
        if not self.accept("("):
            return False
        while not self.at(")"):
            if not self.at(","):
                self._expression()
            if not self.accept(","):
                break
        self.expect(")")
        return True

    def _index(self) -> None:
        self.expect("[")
        while not self.at("]"):
            if not self.at(","):
                self._expression()
            if not self.accept(","):
                break
        self.expect("]")


_MOTIONS = tuple(word.lower() for word in KRL_MOTION_WORDS if word.lower() not in _SPLINE_BLOCKS)


@lru_cache(maxsize=4)
def read_krl(code: str) -> ProgramTree:
    """The blocks of a program. Raises the first syntax fault."""
    code = "\n".join(code.removeprefix("\ufeff").splitlines()) + "\n"
    # The lines with & stand in front of the first routine and belong to the editor.
    header = _HEADER_RE.match(code).group(0)
    return _KrlReader(tokenize(_HEADER_LINE_RE.sub("", header) + code[len(header):], _TOKEN_RE)).file()


def krl_syntax_fault(code: str) -> SyntaxFault | None:
    """The first syntax fault of a program, None when it follows the grammar."""
    try:
        read_krl(code)
    except SyntaxFault as fault:
        return fault
    return None
