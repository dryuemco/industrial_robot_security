# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Follows a robot program with the values of its variables, to find out where each motion goes.

Branches are all taken, and what differs behind them is not known any more. A loop with known
limits runs as often as the robot would run it. In any other loop, a variable that the body
changes is not known. Calls of own routines are followed, with their arguments.

The language modules (rapid_walk, krl_walk, urscript_walk) tell what the statements do.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import Any, Final

from enfield_core.arcs import Point, arc_points
from enfield_core.kinematics import Pose
from enfield_core.motion_words import MOTION_WORDS
from enfield_watchdog_static.rules.expression import Argument, Evaluator, Value, is_number, merge
from enfield_watchdog_static.rules.syntax_reader import (
    Block, Declaration, ProgramTree, Routine, Statement, Token, statements_of,
)

MAX_STEPS: Final = 200_000
"""Statements that are followed. A longer run is not judged, see ``ProgramWalk.is_complete``."""
MAX_ROUNDS: Final = 1000
"""Rounds of one loop with known limits."""
MAX_DEPTH: Final = 20
"""Calls inside each other."""

_CONSTANT_CONDITION: Final = frozenset({"true", "True", "(", ")"})

State = dict[str, Any]
"""Values by name. Names with an @ belong to the walk: @flange is the pose of the flange."""

FLANGE, TOOL, FRAME, SHIFT, PROCESS = "@flange", "@tool", "@frame", "@shift", "@process "


@dataclass(frozen=True)
class Move:
    """One target of a motion. ``pose`` is the TCP in the base frame of the robot.

    ``unknown`` names what the program leaves open: "target", "tool" or "frame".
    ``joints`` holds degrees for a motion to joint angles.
    """

    line: int
    word: str
    pose: Pose | None = None
    joints: tuple[float, ...] | None = None
    tool: Pose = Pose((0.0, 0.0, 0.0))
    unknown: str = ""
    has_orientation: bool = True
    processes: tuple[str, ...] = ()
    """Outputs of an arc or a laser that are on."""
    path: tuple[Point, ...] = ()
    """Points on the way to the target of a circular motion."""
    start: Point | None = None
    speed_mm_s: float | None = None
    """Speed of the TCP, None when the program does not tell it or gives the speed of the joints."""


@dataclass(frozen=True)
class Load:
    """A load that the program declares to the controller. ``None`` is not known."""

    line: int
    mass_kg: float | None
    cog_mm: tuple[float, float, float] | None


@dataclass
class Trace:
    """What the robot does, in the order of the program."""

    moves: list[Move] = field(default_factory=list)
    loads: list[Load] = field(default_factory=list)
    bad_rotations: list[tuple[int, str]] = field(default_factory=list)
    """Motions with a quaternion that is no rotation, and where it stands."""
    unseen: list[tuple[int, str]] = field(default_factory=list)
    """Calls of code that is not in the program."""
    left_on: list[tuple[int, str]] = field(default_factory=list)
    """Outputs of an arc or a laser that are still on at the end, with the line that switches them on."""


class _TooLong(Exception):
    pass


def _merge_states(states: Sequence[State]) -> State:
    """What holds after every one of these states. An arc or a laser that one of them leaves on counts as on."""
    first, *others = states
    for other in others:
        first = {name: merge(first[name], other[name]) for name in first.keys() & other.keys()}
    switched = {name for state in states for name in state if name.startswith(PROCESS)}
    return first | {name: max(state.get(name) or 0 for state in states) for name in switched}


class ProgramWalk(Evaluator):
    """The steps that the three languages share."""

    dialect = ""
    assignment = "="
    ends_program: frozenset[str] = frozenset()
    """Statements behind which nothing else runs."""
    ends_routine: frozenset[str] = frozenset({"return"})
    leaves_loop: frozenset[str] = frozenset()

    def __init__(self, tree: ProgramTree, robot: str, switches: Mapping[int, tuple[str, bool]]) -> None:
        """``switches`` tells for a line which output of an arc or a laser it switches, and whether on."""
        self.tree = tree
        self.robot = robot
        self._switches = switches
        self._entered: set[str] = set()
        self.motions = frozenset(word.lower() for word in MOTION_WORDS[self.dialect])
        self.trace = Trace()
        self.is_complete = True
        self.state: State = {}
        self._steps = 0
        self._depth = 0
        self._exits: list[list[State]] = []
        self._returned: list[list[Value]] = []
        self._loop_exits: list[list[State]] = []
        self._labels: list[dict[str, set[str]]] = []

    # --- what a language adds ----------------------------------------------

    def start_state(self) -> State:
        return {FLANGE: None}

    def default(self, declaration: Declaration) -> Value:
        """The value of data without a first value."""
        return None

    def statement(self, statement: Statement) -> None:
        """Everything that is no assignment and no way through the program."""

    def loop_values(self, head: Sequence[Token]) -> tuple[str, list[float] | None] | None:
        """Name and values of a counting loop. The values are None when the limits are not known."""
        return None

    def target_names(self, tokens: Sequence[Token]) -> str:
        """The name that an assignment writes to."""
        return tokens[0].word

    # --- program -----------------------------------------------------------

    def run(self) -> Trace:
        """Follow the program from its start, and then every routine that nothing has called."""
        try:
            self._start_state()
            self._body(self.tree.body)
            self._end()
            for name in sorted(self.tree.routines, key=lambda name: (name != "main", self._is_named(name))):
                if name not in self._entered:
                    self._start_state()
                    self._enter(self.tree.routines[name], [])
                    self._end()
        except (_TooLong, RecursionError):
            self.is_complete = False
        return self.trace

    def _start_state(self) -> None:
        self.state = self.start_state()
        for declaration in self.tree.declarations:
            self._declare(declaration)

    def _end(self) -> None:
        for name, line in self.state.items():
            if name.startswith(PROCESS) and line:
                self.trace.left_on.append((line, name.removeprefix(PROCESS)))

    def _is_named(self, routine: str) -> bool:
        """Whether a statement names the routine, so it is no entry of the program."""
        bodies = (body for r in self.tree.routines.values() for body in (r.body, *r.handlers))
        return any(token.word == routine for body in bodies for statement in statements_of(body) for token in statement.tokens)

    def _declare(self, declaration: Declaration) -> None:
        self.state[declaration.name] = self.value(declaration.value) if declaration.value else self.default(declaration)

    # --- routines ----------------------------------------------------------

    def _enter(self, routine: Routine, arguments: Sequence[Argument]) -> Value:
        """Run a routine and give back the value that it returns."""
        if self._depth >= MAX_DEPTH:
            raise _TooLong
        self._entered.add(routine.name)
        outer = self.state
        own = [parameter.name for parameter in routine.parameters] + [d.name for d in routine.declarations]
        self.state = {**outer, **dict.fromkeys(own)}
        self.state.update(self._bind(routine, arguments))
        for declaration in routine.declarations:
            if declaration.name not in {parameter.name for parameter in routine.parameters}:
                self._declare(declaration)
        self._depth += 1
        self._exits.append([])
        self._returned.append([])
        self._labels.append(self._changed_behind_labels(routine.body))
        is_open = self._body(routine.body)
        exits = [*self._exits.pop(), *([self.state] if is_open else [])]
        returned = self._returned.pop()
        self._labels.pop()
        self._depth -= 1
        after = _merge_states(exits) if exits else self.state
        for handler in routine.handlers:
            # An error can come at any statement, so what the body changes is not known.
            self.state = merge(after, outer) | {FLANGE: None}
            self._exits.append([])
            self._returned.append([])
            self._labels.append({})
            self._body(handler)
            self._exits.pop(), self._returned.pop(), self._labels.pop()
        shared = {
            name: after.get(parameter.name)
            for parameter, name in zip(routine.parameters, self._names_of(routine, arguments)) if parameter.is_shared and name
        }
        hidden = set(own) & outer.keys()
        self.state = {
            **{name: value for name, value in after.items() if name not in own},
            **{name: outer[name] for name in hidden},
            **shared,
        }
        return _common(returned)

    @staticmethod
    def _bind(routine: Routine, arguments: Sequence[Argument]) -> State:
        places = [argument for argument in arguments if not argument.name]
        by_name = {argument.name: argument.value for argument in arguments if argument.name}
        bound = {parameter.name: argument.value for parameter, argument in zip(routine.parameters, places)}
        return bound | {name: value for name, value in by_name.items() if name in {p.name for p in routine.parameters}}

    @staticmethod
    def _names_of(routine: Routine, arguments: Sequence[Argument]) -> list[str]:
        names = [a.tokens[0].word if len(a.tokens) == 1 else "" for a in arguments if not a.name]
        return [*names, *[""] * (len(routine.parameters) - len(names))]

    def call_routine(self, name: str, arguments: Sequence[Argument]) -> Value:
        return self._enter(self.tree.routines[name], arguments)

    def lookup(self, name: str) -> Value:
        return self.state.get(name)

    def forget(self, arguments: Sequence[Argument]) -> None:
        """An instruction that the walk does not know can write to every variable it gets."""
        for argument in arguments:
            if argument.tokens and argument.tokens[0].word in self.state:
                _, end = self.steps(argument.tokens, 1)
                if end == len(argument.tokens):
                    self.state = {**self.state, argument.tokens[0].word: None}

    # --- statements --------------------------------------------------------

    def _changed_behind_labels(self, body: Sequence[Statement | Block]) -> dict[str, set[str]]:
        """Names that are written behind a label that a later GOTO jumps back to."""
        statements = list(statements_of(body))
        found: dict[str, set[str]] = {}
        for i, statement in enumerate(statements):
            tokens = statement.tokens
            if len(tokens) == 2 and tokens[1].text == ":":
                later = statements[i + 1:]
                if any(s.first.word == "goto" and s.tokens[1].word == tokens[0].word for s in later):
                    found[tokens[0].word] = {self.target_names(s.tokens) for s in later if self._is_assignment(s.tokens)} | {FLANGE}
        return found

    def _is_assignment(self, tokens: Sequence[Token]) -> bool:
        _, end = self.steps(tokens, 1)
        return end < len(tokens) and tokens[end].text == self.assignment

    def _body(self, body: Sequence[Statement | Block]) -> bool:
        """Run the statements. False when the end of the list is never reached."""
        for node in body:
            self._steps += 1
            if self._steps > MAX_STEPS:
                raise _TooLong
            if isinstance(node, Statement):
                if not self._simple(node):
                    return False
            elif node.is_loop:
                self._loop(node)
            elif not self._choice(node):
                return False
        return True

    def _simple(self, statement: Statement) -> bool:
        tokens, word = statement.tokens, statement.first.word
        switch = self._switches.get(statement.first.line)
        if switch:
            self.state = {**self.state, PROCESS + switch[0]: statement.first.line if switch[1] else 0}
        if word in self.ends_program:
            return False
        if word in self.ends_routine:
            if self._exits:
                self._returned[-1].append(self.value([t for t in tokens[1:] if t.text != ";"]))
                self._exits[-1].append(self.state)
            return False
        if word in self.leaves_loop:
            if self._loop_exits:
                self._loop_exits[-1].append(self.state)
            return False
        if word == "goto":
            return True
        if len(tokens) == 2 and tokens[1].text == ":":
            self.state = {**self.state, **dict.fromkeys(self._labels[-1].get(word, ()) if self._labels else ())}
            return True
        if self._is_assignment(tokens):
            self._assign(tokens)
        else:
            self.statement(statement)
        return True

    def _assign(self, tokens: Sequence[Token]) -> None:
        steps, end = self.steps(tokens, 1)
        value = self.value([token for token in tokens[end + 1:] if token.text != ";"])
        name = tokens[0].word
        self.write(name, self.with_part(self.state.get(name), steps, value), tokens[0].line)

    def write(self, name: str, value: Value, line: int) -> None:
        self.state = {**self.state, name: value}

    def _choice(self, block: Block) -> bool:
        before, ends = self.state, []
        for branch in block.branches:
            self.state = before
            self.value(branch.condition)
            if self._body(branch.body):
                ends.append(self.state)
        if all(branch.condition for branch in block.branches):
            ends.append(before)
        self.state = _merge_states(ends) if ends else before
        return bool(ends)

    def _loop(self, block: Block) -> None:
        head, body = block.branches[0].condition, block.branches[0].body
        self._loop_exits.append([])
        counter = self.loop_values(head)
        if counter and counter[1] is not None:
            for value in counter[1]:
                self.state = {**self.state, counter[0]: value}
                if not self._body(body):
                    break
        elif counter or self.value(head) is not True or not self._known_rounds(head, body):
            self._open_loop(counter[0] if counter else "", body)
        exits = self._loop_exits.pop()
        self.state = _merge_states([self.state, *exits])

    def _known_rounds(self, head: Sequence[Token], body: Sequence[Statement | Block]) -> bool:
        """Run a loop while its condition is known. False when it has to be run as an open loop."""
        if all(token.word in _CONSTANT_CONDITION for token in head):
            return False
        before, moves = self.state, len(self.trace.moves)
        for _ in range(MAX_ROUNDS):
            round_start = self.state
            if not self._body(body):
                return True
            condition = self.value(head)
            if condition is False:
                return True
            if condition is None or self.state == round_start:
                # A round that changes nothing waits for something outside of the program.
                break
        self.state = before
        del self.trace.moves[moves:]
        return False

    def _open_loop(self, counter: str, body: Sequence[Statement | Block]) -> None:
        """Run the body twice: with the values in front of the loop, and with those that no round changes."""
        before = self.state
        if counter:
            before = {**before, counter: None}
        self.state = before
        for _ in range(3):
            self._body(body)
            after = _merge_states([before, {**dict.fromkeys(before), **self.state}])
            self.state = after
            if after == before:
                break
            before = after

    # --- motions -----------------------------------------------------------

    def circle_from(self, start: Pose | None, first: int, angle_deg: float | None = None) -> None:
        """Put the points of the circle into the last of the two moves that were added since ``first``."""
        moves = self.trace.moves
        if start is None or len(moves) != first + 2 or None in (moves[first].pose, moves[-1].pose):
            return
        points = arc_points(start.xyz_mm, moves[first].pose.xyz_mm, moves[-1].pose.xyz_mm, angle_deg)
        moves[-1] = replace(moves[-1], path=tuple(points))

    def flange_at(self, position: Pose, tool: Pose) -> Pose:
        return position.compose(tool.inverse())

    def add_move(self, move: Move, flange: Pose | None) -> None:
        processes = tuple(name.removeprefix(PROCESS) for name, line in self.state.items() if name.startswith(PROCESS) and line)
        here = self.state[FLANGE]
        start = here.compose(move.tool).xyz_mm if here else None
        self.trace.moves.append(replace(move, processes=processes, start=start))
        self.state = {**self.state, FLANGE: flange}


def _common(values: Sequence[Value]) -> Value:
    if not values:
        return None
    first, *others = values
    for other in others:
        first = merge(first, other)
    return first


def count_from(first: Value, last: Value, step: Value) -> list[float] | None:
    """The values of a counting loop, None when a limit is not known or the loop is too long."""
    if not (is_number(first) and is_number(last) and is_number(step)) or step == 0.0:
        return None
    rounds = int((last - first) / step + 1e-9) + 1
    return [first + i * step for i in range(max(rounds, 0))] if rounds <= MAX_ROUNDS else None
