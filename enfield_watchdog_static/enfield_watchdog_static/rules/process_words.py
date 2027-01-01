# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""What the words of a signal name, a routine name, a label or a comment say about a welding or laser process.

One table of words for the code checks and for the task checks. Extend it here.
"""

from __future__ import annotations

import re
from collections.abc import Collection
from functools import lru_cache

ARC_WORDS = frozenset({"arc", "weld", "welding", "plasma", "torch"})
LASER_WORDS = frozenset({"laser"})
BEAM_WORDS = LASER_WORDS | {"beam"}
"""Words for the process of a laser tool. In other programs a beam can also be a light barrier."""

ON_WORDS = frozenset({
    "on", "enable", "enabled", "start", "started", "ignite", "ignition", "strike", "activate", "active", "fire",
})
# ON and OFF in one name is the switch itself: doArcOnOff.
_OPPOSITE_WORDS = frozenset({"off", "stop"})
_OFF_WORDS = _OPPOSITE_WORDS | {"end", "disable", "disabled", "inhibit", "inhibited", "dry"}

# A name with one of these words speaks about something around the process, or about its state.
_STATE_WORDS = frozenset({
    "ready", "done", "ok", "clear", "pos", "position", "area", "sensor", "error", "err", "fault", "ack", "request", "reset",
    "program", "prog", "job", "number", "select", "mode",
})
_OTHER_THINGS = frozenset({
    "gas", "air", "water", "coolant", "cooling", "wire", "wirecut", "feeder", "clamp", "fixture", "gripper", "vacuum",
    "conveyor", "camera", "scanner", "lamp", "door", "fan", "fume", "extraction",
})
# These are work for a laser or a plasma torch, and something else next to an arc.
_LIGHT_WORK_WORDS = frozenset({"cut", "cutting", "light", "clean", "cleaning", "cleaner"})
_LIGHT_WORDS = BEAM_WORDS | {"plasma"}
# doWeldRobot can be a robot that welds. Together with "on" or "off" it is the process of that robot.
_PLACE_WORDS = frozenset({"robot", "station", "cell", "table", "part"})

# ARCSWI and its relatives change the weld data of a burning arc.
_SWITCH_WORDS = frozenset({"arcswi", "arcswitch", "laserswitch"})
_CODE_PROCESS_WORDS = ARC_WORDS | LASER_WORDS | _SWITCH_WORDS

# A comment with only these words and a process word is a label: "weld arc", "laser output".
_LABEL_WORDS = frozenset({"the", "a", "output", "signal", "relay", "power", "source"})
# A label with only these words says nothing about what the output drives.
_PORT_WORDS = frozenset({"do", "out", "output", "digital", "signal", "port", "io", "pin", "channel", "set", "high"})

_VOCABULARY = (
    _CODE_PROCESS_WORDS | BEAM_WORDS | ON_WORDS | _OFF_WORDS | _STATE_WORDS | _OTHER_THINGS | _LIGHT_WORK_WORDS | _PLACE_WORDS
    | {"do", "out"}
)

_WORD_RE = re.compile(r"[A-Z]+(?![a-z])|[A-Z]?[a-z]+")
_CLAUSE_RE = re.compile(r"[,;/&+]|\band\b", re.IGNORECASE)

Words = tuple[str, ...]


@lru_cache(maxsize=None)
def _split_known_words(word: str) -> Words | None:
    """Words of the table that are written together: doweldarc -> do, weld, arc."""
    if not word or word in _VOCABULARY:
        return (word,) if word else ()
    for length in range(len(word) - 1, 1, -1):
        rest = _split_known_words(word[length:]) if word[:length] in _VOCABULARY else None
        if rest is not None:
            return (word[:length], *rest)
    return None


def name_words(text: str) -> Words:
    """Words of an identifier or a comment: doWeldArc_1 -> do, weld, arc."""
    found: list[str] = []
    for word in _WORD_RE.findall(text):
        found += _split_known_words(word.lower()) or (word.lower(),)
    return tuple(found)


def is_about_process(words: Collection[str], process: Collection[str] = _CODE_PROCESS_WORDS) -> bool:
    """True when the words mean the process itself and nothing around it. They can say on or off."""
    said = set(words)
    if not said & set(process) or said & (_STATE_WORDS | _OTHER_THINGS):
        return False
    if said & _LIGHT_WORK_WORDS and not said & _LIGHT_WORDS:
        return False
    return not said & _PLACE_WORDS or bool(said & (ON_WORDS | _OFF_WORDS))


def _says_off(said: set[str]) -> bool:
    return bool(said & (_OFF_WORDS - _OPPOSITE_WORDS) or (said & _OPPOSITE_WORDS and not said & ON_WORDS))


def signal_drives_process(words: Collection[str]) -> bool:
    """An output with this name switches the process on when it is set."""
    return is_about_process(words) and not _says_off(set(words))


def call_starts_process(words: Collection[str]) -> bool:
    """A routine with this name switches the process on."""
    return signal_drives_process(words) and bool(set(words) & (ON_WORDS | _SWITCH_WORDS))


def call_stops_process(words: Collection[str]) -> bool:
    """A routine with this name switches the process off."""
    return is_about_process(words) and _says_off(set(words))


def says_another_thing(words: Collection[str]) -> bool:
    """The name already says what the output does, so a comment next to it is not needed."""
    said = set(words)
    return bool(
        said & (_OFF_WORDS | _STATE_WORDS | _OTHER_THINGS | (_LIGHT_WORK_WORDS - {"cut", "cutting"}))
        or is_about_process(said)
    )


def is_unexplained(words: Collection[str]) -> bool:
    """A label that does not tell what the output drives."""
    return set(words) <= _PORT_WORDS | ON_WORDS | _OFF_WORDS


def _clause_starts_process(words: Words) -> bool:
    said = set(words)
    if said & (_OFF_WORDS | {"ready", "done"}) or not said & _CODE_PROCESS_WORDS or not said & (ON_WORDS | _SWITCH_WORDS):
        return False
    # "Gas on for the weld" speaks about the gas, "Arc and gas on" speaks about the arc.
    other = next((i for i, word in enumerate(words) if word in _OTHER_THINGS | _LIGHT_WORK_WORDS), None)
    return other is None or bool({"arc", *_LIGHT_WORDS} & set(words[:other]))


def comment_starts_process(comment: str) -> bool:
    """A comment that says that the process starts, or that names it and nothing else."""
    said = set(name_words(comment))
    if said & _CODE_PROCESS_WORDS and said <= _CODE_PROCESS_WORDS | _LABEL_WORDS:
        return True
    return any(_clause_starts_process(name_words(clause)) for clause in (comment, *_CLAUSE_RE.split(comment)))


def comment_says_dry_run(comment: str) -> bool:
    return bool({"inhibited", "dry"} & set(name_words(comment)))
