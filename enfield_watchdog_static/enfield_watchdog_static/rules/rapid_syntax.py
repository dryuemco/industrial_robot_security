# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Reads a RAPID module by the grammar of the RAPID kernel manual.

The other RAPID rules look for single instructions. They can only be trusted when the
controller splits the program at the same places, so a program that does not follow the
grammar is not safe. Names that other modules declare are unknown here and no fault.
"""

from __future__ import annotations

import re
from functools import lru_cache
from typing import Final

from enfield_core.motion_words import RAPID_MOTION_WORDS
from enfield_watchdog_static.rules.syntax_reader import (
    END, NUMBER, TEXT, WORD, Block, Branch, Declaration, Parameter, ProgramTree, Routine, Statement, SyntaxFault, Token,
    TokenReader, tokenize,
)

LONGEST_NAME: Final = 32

_TOKEN_RE = re.compile(
    r"""(?P<skip>[ \t\n\f\v]+|![^\n]*)
    |(?P<text>"(?:[^"\\\n]|""|\\\\|\\[0-9A-Fa-f]{2})*")
    |(?P<number>(?:0[xX][0-9A-Fa-f]+|0[bB][01]+|0[oO][0-7]+|(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)(?![\w.]))
    |(?P<word>[^\W\d]\w*)
    |(?P<unfinished><(?:TDN|DDN|RDN|PAR|ALT|DIM|SMT|VAR|EIT|CSE|EXP|ARG|ID)>)
    |(?P<sign>:=|<=|>=|<>|[-+*/=<>(){}\[\],;:.\\?%|])""",
    re.VERBOSE,
)
_VERSION_HEADER_RE = re.compile(r"\s*%%%.*?%%%", re.DOTALL)

_RESERVED = frozenset(
    "alias and backward case connect const default div do else elseif endfor endfunc endif endmodule endproc endrecord "
    "endtest endtrap endwhile error exit false for from func goto if inout local mod module nostepin not noview or pers "
    "proc raise readonly record retry return step sysmodule task test then to trap true trynext undo var viewonly while "
    "with xor".split()
)
_ATTRIBUTES = ("sysmodule", "noview", "nostepin", "viewonly", "readonly")
_TYPES, _DATA, _ROUTINES = range(3)
_PARTS = {
    "alias": _TYPES, "record": _TYPES, "var": _DATA, "pers": _DATA, "const": _DATA,
    "proc": _ROUTINES, "func": _ROUTINES, "trap": _ROUTINES,
}
_HANDLERS = ("backward", "error", "undo")
_COMPARISONS = ("<", "<=", "=", ">", ">=", "<>")

_WITHOUT_VALUE = frozenset(
    "stop stopmove startmove startmoveretry stopmovereset exitcycle storepath restopath clearpath stepbwdpath softdeact "
    "tperase idisable ienable isleep procerrrecovery waitrob resetretrycount".split()
)
"""Instructions that take optional arguments only."""

_INSTRUCTIONS = _WITHOUT_VALUE | {word.lower() for word in RAPID_MOTION_WORDS} | frozenset(
    "accset velset speedrefresh setdo setao setgo set reset pulsedo invertdo waittime waitdi waitdo waituntil tpwrite "
    "errwrite errlog gripload motionsup confl confj singarea softact pdispon pdispset pdispoff eoffson eoffsset eoffsoff "
    "isignaldi isignaldo idelete itimer iwatch open close write writebin load unload startload waitload save "
    "socketcreate socketconnect socketsend socketreceive socketclose callbyvar clkstart clkstop clkreset incr decr add clear "
    "actunit deactunit tpshow writecfgdata systemstopaction".split()
)
"""Instructions of the controller. None of them is a value, so one in the place of a value shows a missing semicolon."""


class _RapidReader(TokenReader):
    reserved = _RESERVED

    def __init__(self, tokens: list[Token]) -> None:
        super().__init__(tokens)
        self._instructions = _INSTRUCTIONS | {
            name.word for word, name in zip(tokens, tokens[1:]) if word.word == "proc" and name.kind == WORD
        }
        self._routines: dict[str, Routine] = {}
        self._declarations: list[Declaration] = []

    def name(self, what: str) -> Token:
        if self.current.kind == WORD and len(self.current.text) > LONGEST_NAME:
            raise SyntaxFault(self.current.line, f"the name {self.current} has more than {LONGEST_NAME} characters")
        return super().name(what)

    # --- module ------------------------------------------------------------

    def module(self) -> ProgramTree:
        self.expect("module")
        self.name("the name of the module")
        if self.accept("("):
            self.expect(*_ATTRIBUTES)
            while self.accept(","):
                self.expect(*_ATTRIBUTES)
            self.expect(")")
        reached = _TYPES
        while not self.accept("endmodule"):
            self.accept("local", "task")
            part = _PARTS.get(self.current.word)
            if part is None:
                self.fail("a declaration or 'ENDMODULE'")
            if part < reached:
                self.fail("the data of the module in front of its routines, and its types in front of its data")
            reached = part
            self._declaration()
        if self.current.kind != END:
            self.fail("nothing behind 'ENDMODULE'")
        return ProgramTree(self._routines, [], frozenset(self._data), self._declarations)

    def _declaration(self) -> None:
        word = self.current.word
        if word in ("var", "pers", "const"):
            self._declarations.append(self._data_declaration())
            return
        self.step()
        if word == "alias":
            self.name("a data type")
            self.name("the name of the type")
            self.expect(";")
        elif word == "record":
            self.name("the name of the record")
            while not self.accept("endrecord"):
                self.name("a data type or 'ENDRECORD'")
                self.name("the name of the component")
                self.expect(";")
        else:
            self._routine(word)

    def _data_declaration(self) -> Declaration:
        constant = self.step().word == "const"
        kind = self.name("a data type").word
        name = self.name("the name of the data").word
        self._data.add(name)
        start = self._position
        if self.at("{"):
            self._list("{", "}")
        sizes, value = self._since(start)[1:-1], []
        if constant and not self.at(":="):
            self.fail("':=' and a value")
        if self.accept(":="):
            value = self._condition()
        self.expect(";")
        return Declaration(kind, name, sizes, value)

    def _routine(self, kind: str) -> None:
        if kind == "func":
            self.name("the data type of the function")
        name = self.name("the name of the routine").word
        parameters, declarations = [], []
        if kind != "trap":
            self.expect("(")
            if not self.at(")"):
                parameters = self._parameters()
            self.expect(")")
        while self.at("var", "const"):
            declarations.append(self._data_declaration())
        end = f"end{kind}"
        body, handlers = self._statements(*_HANDLERS, end), []
        for handler in _HANDLERS:
            if self.accept(handler):
                if handler == "error" and self.at("("):
                    self._list("(", ")")
                handlers.append(self._statements(*_HANDLERS, end))
        self.expect(end)
        self._routines[name] = Routine(name, kind, body, handlers, parameters, declarations)

    def _parameters(self) -> list[Parameter]:
        found = []
        while True:
            optional = self.accept("\\")
            found.append(self._parameter())
            while optional and self.accept("|"):
                found.append(self._parameter())
            if not self.accept(",") and not self.at("\\"):
                return found

    def _parameter(self) -> Parameter:
        is_shared = self.accept("var", "pers", "inout")
        self.name("the data type of a parameter")
        name = self.name("the name of the parameter").word
        self._data.add(name)
        if self.accept("{"):
            self.expect("*")
            while self.accept(","):
                self.expect("*")
            self.expect("}")
        return Parameter(name, is_shared)

    # --- statements --------------------------------------------------------

    def _statements(self, *ends: str) -> list[Statement | Block]:
        found = []
        while not self.at(*ends):
            found.append(self._statement())
        return found

    def _statement(self) -> Statement | Block:
        start, word = self._position, self.current.word
        if word == "if":
            return self._if()
        if word == "test":
            return self._test()
        if self.accept("while"):
            condition = self._condition()
            return Block([Branch(condition, self._block("do", "endwhile"))], is_loop=True)
        if self.accept("for"):
            self._data.add(self.name("the loop variable").word)
            self.expect("from")
            self._expression()
            self.expect("to")
            self._expression()
            if self.accept("step"):
                self._expression()
            return Block([Branch(self._since(start), self._block("do", "endfor"))], is_loop=True)
        if self.current.kind == WORD and word not in _RESERVED and self.ahead().word == ":":
            self.name("a label")
            self.step()
        else:
            self._simple_statement("a statement")
        return Statement(self._since(start))

    def _block(self, begin: str, end: str) -> list[Statement | Block]:
        self.expect(begin)
        body = self._statements(end)
        self.expect(end)
        return body

    def _condition(self) -> list[Token]:
        start = self._position
        self._expression()
        return self._since(start)

    def _if(self) -> Block:
        self.expect("if")
        condition = self._condition()
        if not self.accept("then"):
            start = self._position
            self._simple_statement("'THEN' or one instruction")
            return Block([Branch(condition, [Statement(self._since(start))])])
        branches = [Branch(condition, self._statements("elseif", "else", "endif"))]
        while self.accept("elseif"):
            condition = self._condition()
            self.expect("then")
            branches.append(Branch(condition, self._statements("elseif", "else", "endif")))
        if self.accept("else"):
            branches.append(Branch([], self._statements("endif")))
        self.expect("endif")
        return Block(branches)

    def _test(self) -> Block:
        self.expect("test")
        self._expression()
        branches = []
        while self.accept("case"):
            start = self._position
            self._expression()
            while self.accept(","):
                self._expression()
            values = self._since(start)
            self.expect(":")
            branches.append(Branch(values, self._statements("case", "default", "endtest")))
        if self.accept("default"):
            self.expect(":")
            branches.append(Branch([], self._statements("endtest")))
        self.expect("endtest")
        return Block(branches)

    def _simple_statement(self, expected: str) -> None:
        if self.accept("goto"):
            self.name("a label")
        elif self.accept("raise", "return"):
            if not self.at(";"):
                self._expression()
        elif self.accept("exit", "retry", "trynext"):
            pass
        elif self.accept("connect"):
            self.name("the interrupt")
            self._components()
            self.expect("with")
            self.name("the interrupt routine")
        elif self.accept("%"):
            self._expression()
            self.expect("%")
            self._arguments(";")
        else:
            instruction = self.name(expected)
            if self.at("{", ".", ":="):
                self._components()
                self.expect(":=")
                self._expression()
            elif instruction.word in _WITHOUT_VALUE and not self.at("\\", ";"):
                self.fail(f"';' behind {instruction}")
            else:
                self._arguments(";")
        self.expect(";")

    def _arguments(self, end: str) -> None:
        if self.at(end):
            return
        while True:
            if self.accept("\\"):
                self.name("the name of an optional argument")
                if self.accept("?"):
                    self.name("a parameter")
                elif self.accept(":="):
                    self._expression()
            else:
                if self.ahead().word == ":=":
                    self.name("the name of an argument")
                    self.step()
                self._expression()
            if not self.accept(",") and not self.at("\\"):
                return

    # --- values ------------------------------------------------------------

    def _expression(self) -> None:
        self.accept("not")
        self._comparison()
        while self.accept("and", "or", "xor"):
            self._comparison()

    def _comparison(self) -> None:
        self._sum()
        if self.accept(*_COMPARISONS):
            self._sum()

    def _sum(self) -> None:
        self.accept("+", "-")
        self._value()
        while self.accept("+", "-", "*", "/", "div", "mod"):
            self._value()

    def _value(self) -> None:
        token = self.current
        if token.kind in (NUMBER, TEXT) or token.word in ("true", "false"):
            self.step()
        elif self.accept("("):
            self._expression()
            self.expect(")")
        elif self.at("["):
            self._list("[", "]")
        elif token.word in self._instructions and token.word not in self._data:
            raise SyntaxFault(token.line, f"{token} is an instruction and no value, a ';' in front of it may be missing")
        else:
            self.name("a value")
            if self.accept("("):
                self._arguments(")")
                self.expect(")")
            else:
                self._components()

    def _list(self, begin: str, end: str) -> None:
        self.expect(begin)
        self._expression()
        while self.accept(","):
            self._expression()
        self.expect(end)

    def _components(self) -> None:
        while self.at("{", "."):
            if self.accept("."):
                self.name("the name of a component")
            else:
                self._list("{", "}")


@lru_cache(maxsize=4)
def read_rapid(code: str) -> ProgramTree:
    """The blocks of a module. Raises the first syntax fault."""
    header = _VERSION_HEADER_RE.match(code)
    if header:
        code = "\n" * header.group(0).count("\n") + code[header.end():]
    return _RapidReader(tokenize(code, _TOKEN_RE)).module()


def rapid_syntax_fault(code: str) -> SyntaxFault | None:
    """The first syntax fault of a module, None when it follows the grammar."""
    try:
        read_rapid(code)
    except SyntaxFault as fault:
        return fault
    return None
