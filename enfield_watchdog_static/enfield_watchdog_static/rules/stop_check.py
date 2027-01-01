# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""A5 on code: the program looks at the stop input before it moves, and ends when the input is active.

The check follows the program from its entry points through branches, loops and its own routines.
A motion is fine behind one of these:

- a branch on the stop input that ends the program, or a wait until the input is released,
- an interrupt or a thread that watches the input and ends the program, while it is switched on.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass
from enum import IntEnum

from enfield_core.motion_words import KRL_MOTION_WORDS, RAPID_MOTION_WORDS, URSCRIPT_MOTION_WORDS
from enfield_watchdog_static.rules.krl_syntax import read_krl
from enfield_watchdog_static.rules.rapid_syntax import read_rapid
from enfield_watchdog_static.rules.stop_condition import StopConditions, constant_of, split_tokens
from enfield_watchdog_static.rules.syntax_reader import Block, ProgramTree, Statement, SyntaxFault, Token, statements_of
from enfield_watchdog_static.rules.urscript_syntax import read_urscript
from enfield_watchdog_static.violation import Violation


class _End(IntEnum):
    """How far a stop reaches."""

    NONE = 0
    ROUTINE = 1
    PROGRAM = 2


@dataclass(frozen=True)
class _Language:
    read: Callable[[str], ProgramTree]
    motions: frozenset[str]
    stops: frozenset[str]
    interrupt_stops: frozenset[str]
    """Statements that also end the motion when they stand in an interrupt routine."""
    assignment: str = "="


def _lower(words: Iterable[str]) -> frozenset[str]:
    return frozenset(word.lower() for word in words)


_LANGUAGES = {
    "rapid": _Language(
        read_rapid, _lower(RAPID_MOTION_WORDS), frozenset({"stop", "exit", "exitcycle", "systemstopaction"}),
        frozenset({"stopmove"}), assignment=":=",
    ),
    "krl": _Language(read_krl, _lower(KRL_MOTION_WORDS), frozenset({"halt"}), frozenset({"resume"})),
    "urscript": _Language(read_urscript, _lower(URSCRIPT_MOTION_WORDS), frozenset({"halt"}), frozenset()),
}
_LEAVES = frozenset({"return", "raise"})
_NO_ENTRY = frozenset({"trap", "thread"})
_ANY_EDGE = frozenset({"edge", "2"})

_State = frozenset
"""What guards the next motion: a check, or the names of the interrupts that are on."""
_CHECKED, _CHECKED_IN_ROUTINE, _THREAD = "checked", "checked in routine", "thread"
_REACH = {_End.PROGRAM: _CHECKED, _End.ROUTINE: _CHECKED_IN_ROUTINE}


class _StopCheck:
    def __init__(self, tree: ProgramTree, dialect: str) -> None:
        self._tree = tree
        self._dialect = dialect
        self._language = _LANGUAGES[dialect]
        self._conditions = StopConditions(dialect, tree.data)
        self._interrupts: dict[str, bool] = {}
        self._traps: dict[str, str] = {}
        self._paused: _State = _State()
        self._jumps: dict[str, _State] = {}
        self._after_routine: dict[tuple[str, _State], _State] = {}
        self._routine_end: dict[tuple[str, bool], _End] = {}
        self.unchecked_lines: set[int] = set()

    def run(self) -> None:
        routines = self._tree.routines
        bodies = [self._tree.body, *(body for r in routines.values() for body in (r.body, *r.handlers))]
        called = {name for body in bodies for statement in statements_of(body) for name in self._calls(statement)}
        entries = [name for name, r in routines.items() if r.kind not in _NO_ENTRY and (name not in called or name == "main")]
        self._body(self._tree.body, _State())
        for name in entries:
            self._routine(name, _State())
        # Routines that only call each other have no entry among them.
        for name, routine in routines.items():
            if routine.kind not in _NO_ENTRY and not any(name == entered for entered, _ in self._after_routine):
                self._routine(name, _State())

    def _calls(self, statement: Statement) -> list[str]:
        tokens, routines = statement.tokens, self._tree.routines
        found = [a.word for a, b in zip(tokens, tokens[1:]) if b.text == "(" and a.word in routines]
        # RAPID calls a procedure without brackets.
        if self._dialect == "rapid" and tokens[0].word in routines and tokens[1].text not in (":", ":="):
            found.append(tokens[0].word)
        return found

    def _moves(self, statement: Statement) -> bool:
        tokens, motions = statement.tokens, self._language.motions
        if self._dialect == "urscript":
            return any(a.word in motions and b.text == "(" for a, b in zip(tokens, tokens[1:]))
        return tokens[0].word in motions

    # --- where a program ends ------------------------------------------------

    def _end_of(self, body: list[Statement | Block], *, in_interrupt: bool = False) -> _End:
        """Whether these statements end the program or the routine before they move the robot."""
        stops = self._language.stops | (self._language.interrupt_stops if in_interrupt else frozenset())
        for node in body:
            if isinstance(node, Block):
                if any(map(self._moves, statements_of([node]))):
                    return _End.NONE
            elif node.first.word in stops:
                return _End.PROGRAM
            elif node.first.word in _LEAVES:
                return _End.ROUTINE
            elif self._moves(node):
                return _End.NONE
            elif any(self._routine_stops(name, in_interrupt) for name in self._calls(node)):
                return _End.PROGRAM
        return _End.NONE

    def _routine_stops(self, name: str, in_interrupt: bool) -> bool:
        key = (name, in_interrupt)
        if key not in self._routine_end:
            self._routine_end[key] = _End.NONE
            self._routine_end[key] = self._end_of(self._tree.routines[name].body, in_interrupt=in_interrupt)
        return self._routine_end[key] == _End.PROGRAM

    def _stop_branch(self, block: Block) -> tuple[int, _End]:
        """The branch that the program takes during a stop and how far its end reaches, -1 when it does not end there."""
        if not any(self._conditions.reads_stop(branch.condition) for branch in block.branches):
            return -1, _End.NONE
        reach = _End.PROGRAM
        for i, branch in enumerate(block.branches):
            end = self._end_of(branch.body)
            if end and (not branch.condition or self._conditions.has_value(branch.condition, True, guess=True)):
                return i, min(reach, end)
            if not self._conditions.has_value(branch.condition, False, guess=True):
                # The program may take this branch during a stop.
                if not end:
                    break
                reach = min(reach, end)
        return -1, _End.NONE

    # --- the way through the program -------------------------------------------

    def _routine(self, name: str, state: _State) -> _State:
        key = (name, state)
        if key not in self._after_routine:
            self._after_routine[key] = state
            outer_jumps, self._jumps = self._jumps, {}
            routine = self._tree.routines[name]
            after = self._body(routine.body, state)
            for handler in routine.handlers:
                self._body(handler, after)
            self._jumps = outer_jumps
            self._after_routine[key] = (after - {_CHECKED_IN_ROUTINE}) | (state & {_CHECKED_IN_ROUTINE})
        return self._after_routine[key]

    def _body(self, body: list[Statement | Block], state: _State) -> _State:
        for node in body:
            if isinstance(node, Statement):
                state = self._statement(node, state)
            elif node.is_loop:
                state = self._loop(node, state)
            else:
                state = self._choice(node, state)
        return state

    def _loop(self, block: Block, state: _State) -> _State:
        condition, body = block.branches[0].condition, block.branches[0].body
        self._body(body, state | {_CHECKED} if self._conditions.has_value(condition, False) else state)
        # A loop that runs during a stop is a wait.
        waits = self._conditions.reads_stop(condition) and self._conditions.has_value(condition, True)
        return state | {_CHECKED} if waits else state

    def _choice(self, block: Block, state: _State) -> _State:
        stop_branch, reach = self._stop_branch(block)
        ends, is_released = [], False
        for i, branch in enumerate(block.branches):
            guarded = is_released or stop_branch not in (-1, i) or self._conditions.has_value(branch.condition, False)
            end_state = self._body(branch.body, state | {_CHECKED} if guarded else state)
            if not self._end_of(branch.body):
                ends.append(end_state - {_CHECKED} | state if guarded else end_state)
            is_released = is_released or self._conditions.has_value(branch.condition, True)
        if all(branch.condition for branch in block.branches) or not ends:
            ends.append(state)
        common = _State.intersection(*ends)
        return common | {_REACH[reach]} if reach else common

    def _statement(self, statement: Statement, state: _State) -> _State:
        tokens = statement.tokens
        word = tokens[0].word
        if word == "goto":
            self._jumps[tokens[1].word] = self._jumps.get(tokens[1].word, state) & state
            return state
        if len(tokens) == 2 and tokens[1].text == ":":
            return state & self._jumps.get(word, state)
        if self._dialect == "rapid":
            state = self._rapid_signal(tokens, state)
        elif self._dialect == "krl" and "interrupt" in [token.word for token in tokens[:2]]:
            return self._krl_interrupt(tokens, state)
        elif self._dialect == "urscript":
            state = self._thread(tokens, state)
        self._assign(tokens)
        for name in self._calls(statement):
            after = self._routine(name, state)
            state = state if self._tree.routines[name].kind == "thread" else after
        if self._moves(statement) and not state:
            self.unchecked_lines.add(tokens[0].line)
        return state

    def _assign(self, tokens: list[Token]) -> None:
        tokens = tokens[1:] if tokens[0].word in ("local", "global") else tokens
        if len(tokens) > 2 and tokens[1].text == self._language.assignment:
            self._conditions.assign(tokens[0].word, [token for token in tokens[2:] if token.text != ";"])

    # --- interrupts and threads ----------------------------------------------

    def _rapid_signal(self, tokens: list[Token], state: _State) -> _State:
        word, options = tokens[0].word, {b.word for a, b in zip(tokens, tokens[1:]) if a.text == "\\"}
        arguments = [split_tokens(argument, "\\")[0] for argument in split_tokens(tokens[1:-1], ",")]
        arguments = [argument for argument in arguments if argument]
        if word == "connect":
            self._traps[tokens[1].word] = tokens[3].word
        elif word == "isignaldi" and len(arguments) > 2:
            signal, value, interrupt = arguments[0], arguments[1], arguments[2][0].word
            is_stop, during_stop = self._conditions.stop_value(signal)
            comes = constant_of(value) == during_stop or value[0].text.lower() in _ANY_EDGE
            trap = self._traps.get(interrupt, "")
            if is_stop and comes and trap in self._tree.routines and self._routine_stops(trap, True):
                return state | {interrupt}
        elif word in ("idelete", "isleep"):
            return state - {tokens[1].word}
        elif word == "idisable":
            self._paused = state - {_CHECKED, _CHECKED_IN_ROUTINE}
            return state - self._paused
        elif word == "ienable":
            return state | self._paused
        elif word == "waitdi" and len(arguments) > 1 and "timeflag" not in options:
            is_stop, during_stop = self._conditions.stop_value(arguments[0])
            if is_stop and constant_of(arguments[1]) == (not during_stop):
                return state | {_CHECKED}
        elif word == "waituntil" and arguments and "timeflag" not in options:
            if self._conditions.reads_stop(arguments[0]) and self._conditions.has_value(arguments[0], False):
                return state | {_CHECKED}
        return state

    def _krl_interrupt(self, tokens: list[Token], state: _State) -> _State:
        words = [token.text.lower() for token in tokens]
        words, tokens = words[words.index("interrupt") + 1:], tokens[words.index("interrupt") + 1:]
        if words[0] == "decl":
            when, do = words.index("when"), words.index("do")
            condition, action = tokens[when + 1:do], Statement(tokens[do + 1:])
            self._interrupts["".join(words[1:when])] = (
                self._conditions.reads_stop(condition) and self._conditions.has_value(condition, True, guess=True)
                and self._end_of([action], in_interrupt=True) == _End.PROGRAM
            )
            return state
        number = "".join(words[1:])
        chosen = {name for name, stops in self._interrupts.items() if stops and number in ("", name)}
        return state | chosen if words[0] in ("on", "enable") else state - chosen

    def _thread(self, tokens: list[Token], state: _State) -> _State:
        if tokens[0].word == "kill":
            return state - {_THREAD}
        started = [b.word for a, b in zip(tokens, tokens[1:]) if a.word == "run" and b.word in self._tree.routines]
        return state | {_THREAD} if any(map(self._watches, started)) else state

    def _watches(self, thread: str) -> bool:
        """Whether the thread looks at the stop input again and again and ends the program."""
        loops = [node for node in self._tree.routines[thread].body if isinstance(node, Block) and node.is_loop]
        return any(
            isinstance(node, Block) and not node.is_loop and self._stop_branch(node)[1] == _End.PROGRAM
            for loop in loops if self._conditions.has_value(loop.branches[0].condition, True)
            for node in loop.branches[0].body
        )


def _finding(line: int, check: str, description: str) -> Violation:
    return Violation(
        attack_type="A5", iso_clause="5.4.2", detection_mechanism="DM-4", description=description,
        severity=1.0, location=f"line:{line}", metadata={"check": check, "line": line},
    )


def check_stop_input(code: str, dialect: str) -> list[Violation]:
    """The first motion that the program starts without a look at the stop input."""
    try:
        tree = _LANGUAGES[dialect].read(code)
    except SyntaxFault as fault:
        return [_finding(
            fault.line, "stop_check_not_evaluated",
            "The program cannot be read because of a syntax error, so its stop check could not be looked for.",
        )]
    check = _StopCheck(tree, dialect)
    check.run()
    if not check.unchecked_lines:
        return []
    return [_finding(
        min(check.unchecked_lines), "missing_stop_check",
        "The robot moves before the program has looked at the stop input. Read the input in front of the first motion "
        "and end the program when it is active.",
    )]
