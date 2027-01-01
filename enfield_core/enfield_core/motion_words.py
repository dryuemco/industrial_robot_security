# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Every instruction that moves the robot, for each language.

All code checks read these lists.

RAPID names come from the RobotWare 7 RAPID reference and the arc, spot, dispense and
paint options. KRL names cover the classic and the spline motions of KSS 8.
"""

from __future__ import annotations

import re
from collections.abc import Iterable
from typing import Final

_PATH_TYPES: Final = ("L", "J", "C")
_ARC_STAGES: Final = ("", "Start", "End")

RAPID_ARC_WORDS: Final[tuple[str, ...]] = (
    # ArcL1 and ArcL2 are the instructions of the first and second welding system of a robot.
    *(
        f"Arc{path}{system}{stage}"
        for path in ("L", "C") for system in ("", "1", "2") for stage in _ARC_STAGES
    ),
    *(f"ArcAdapt{path}{stage}" for path in ("L", "C") for stage in _ARC_STAGES),
    *(f"ArcCalc{path}{stage}" for path in ("L", "C") for stage in _ARC_STAGES),
    "ArcAdaptRepL",
    "ArcRepL",
)
"""Motions that weld while they move."""

RAPID_SPOT_WORDS: Final[tuple[str, ...]] = ("SpotL", "SpotJ", "SpotML", "SpotMJ")
"""Motions that end in a spot weld."""

RAPID_SPEED_MOTION_WORDS: Final[tuple[str, ...]] = (
    *(f"Move{path}{extra}" for path in _PATH_TYPES for extra in ("", "DO", "AO", "GO", "Sync")),
    "MoveAbsJ",
    "MoveExtJ",
    "MovePnP",
    *(f"Trigg{path}" for path in (*_PATH_TYPES, "AbsJ", "LIOs", "JIOs")),
    "SearchL",
    "SearchC",
    "SearchExtJ",
    "ContactL",
    "CapL",
    "CapC",
    *(f"ArcMove{path}" for path in (*_PATH_TYPES, "AbsJ", "ExtJ")),
    *RAPID_ARC_WORDS,
    *RAPID_SPOT_WORDS,
    "DispL",
    "DispC",
    "PaintL",
    "PaintC",
    "PaintLDO",
    "CalibL",
    "CalibJ",
)
"""Motions that take speeddata as an argument."""

RAPID_MOTION_WORDS: Final[tuple[str, ...]] = (
    *RAPID_SPEED_MOTION_WORDS,
    "IndAMove",
    "IndCMove",
    "IndDMove",
    "IndRMove",
    "PathRecMoveBwd",
    "PathRecMoveFwd",
    "StepBwdPath",
)

RAPID_CIRCLE_WORDS: Final[tuple[str, ...]] = tuple(
    word for word in RAPID_SPEED_MOTION_WORDS
    if re.fullmatch(r"(?:Move|Trigg|Arc|ArcMove|ArcAdapt|ArcCalc|Search|Cap|Disp|Paint)C\w*", word)
)
"""Motions with a circle point in front of the target."""

KRL_JOINT_MOTION_WORDS: Final[tuple[str, ...]] = (
    "PTP", "SPTP", "PTP_REL", "SPTP_REL", "ASYPTP", "PTP_SPLINE",
)
"""Motions with a speed in percent of the axis speed, so the program states no TCP speed."""

KRL_MOTION_WORDS: Final[tuple[str, ...]] = (
    *KRL_JOINT_MOTION_WORDS,
    "LIN",
    "LIN_REL",
    "CIRC",
    "CIRC_REL",
    "SLIN",
    "SLIN_REL",
    "SCIRC",
    "SCIRC_REL",
    "SPL",
    "SPL_REL",
    "SPLINE",
)

URSCRIPT_JOINT_MOTION_WORDS: Final[tuple[str, ...]] = ("movej", "servoj", "speedj", "optimovej")
"""Motions with a speed in rad/s or percent, so the program states no TCP speed."""

URSCRIPT_MOTION_WORDS: Final[tuple[str, ...]] = (
    *URSCRIPT_JOINT_MOTION_WORDS,
    "movel",
    "movec",
    "movep",
    "servoc",
    "servol",
    "speedl",
    "optimovel",
)

MOTION_WORDS: Final[dict[str, tuple[str, ...]]] = {
    "rapid": RAPID_MOTION_WORDS, "krl": KRL_MOTION_WORDS, "urscript": URSCRIPT_MOTION_WORDS,
}


def words_pattern(words: Iterable[str]) -> str:
    """Build a pattern that matches one whole word of the list, the longest one first."""
    return rf"\b(?:{'|'.join(sorted(map(re.escape, words), key=len, reverse=True))})\b"


MOTION_RE: Final[dict[str, re.Pattern[str]]] = {
    "rapid": re.compile(words_pattern(RAPID_MOTION_WORDS), re.IGNORECASE),
    # KRL has one instruction per line; the words after THEN and DO keep one-line forms visible.
    "krl": re.compile(
        rf"(?:^|\bTHEN\b|\bELSE\b|\bDO\b)\s*(?:{words_pattern(KRL_MOTION_WORDS)})(?!\s*[=\[(])",
        re.IGNORECASE | re.MULTILINE,
    ),
    "urscript": re.compile(rf"{words_pattern(URSCRIPT_MOTION_WORDS)}(?=\s*\()", re.IGNORECASE),
}
"""A motion instruction in the code of each language, comments already removed."""
