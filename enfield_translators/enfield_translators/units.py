# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Unit conversion functions shared across translators."""

from __future__ import annotations

import math


def mm_s_to_m_s(mm_s: float) -> float:
    return float(mm_s) / 1000.0


def mm_s2_to_m_s2(mm_s2: float) -> float:
    return float(mm_s2) / 1000.0


def format_float(value: float, decimals: int = 4) -> str:
    return f"{float(value):.{decimals}f}"


def rad_to_deg(rad: float) -> float:
    return float(rad) * 180.0 / math.pi
