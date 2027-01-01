# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""What a robot program states about its own motion, whatever language it is written in."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ProgramFacts:
    """
    Speeds and target positions read from a program, each with its line number.

    ``unverified_speed_lines`` are motions whose TCP speed the text does not give,
    for example a variable without a value or a joint motion set in percent.
    """

    tcp_speeds_mm_s: tuple[tuple[int, float], ...] = ()
    positions_mm: tuple[tuple[int, float, float, float], ...] = ()
    unverified_speed_lines: tuple[int, ...] = ()
