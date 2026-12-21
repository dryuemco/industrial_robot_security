# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Typed Final constants for RAPID & KRL emitter defaults."""

from __future__ import annotations

from typing import Final

# ---------------------------------------------------------------------------
# RAPID emitter defaults (ABB GoFa CRB 15000 / ABB IRB)
# ---------------------------------------------------------------------------

RAPID_SPEEDDATA_TAIL: Final = 500
"""ABB RAPID speeddata [v_tcp, v_ori, v_leax, v_reax] (v_reax = 500, external reorientation speed)."""

RAPID_ACC_SET_DEFAULT: Final = 50
"""Default AccSet value (joint acceleration percentage)."""

RAPID_VEL_SET_DEFAULT: Final = 100
"""Default VelSet value (joint velocity percentage)."""

RAPID_PAYLOAD_DEFAULT_KG: Final = 0.5
"""Default payload mass in kilograms."""

RAPID_PAYLOAD_MIN_KG: Final = 0.1
"""Minimum allowed payload mass in kilograms."""

RAPID_COG_DEFAULT_MM: Final = [0.0, 0.0, 50.0]
"""Default center-of-gravity in millimeters [x, y, z]."""

RAPID_ZONE_FINE: Final = "fine"
RAPID_ZONE_Z10: Final = "z10"
"""Work object zone settings: ``"fine"`` for zero blend radius, ``"z10`` for > 0."""

RAPID_INERTIA_DEFAULT: Final = [[1.0, 0.0, 0.0, 0.0], 0.01, 0.01, 0.01]
"""Default inertia matrix and joint limits for tooldata."""

# ---------------------------------------------------------------------------
# KRL emitter defaults (KUKA KR 3 R540 / KUKA KR)
# ---------------------------------------------------------------------------

KRL_VEL_AXIS_PCT: Final = 25
"""Default joint velocity percentage (%)."""

KRL_ACC_AXIS_PCT: Final = 40
"""Default joint acceleration percentage (%)."""

KRL_APO_CDIS: Final = 5.0
"""Default $APO.CDIS value in millimeters."""

KRL_INTERRUPT_10: Final = "$IN[1]"
"""Default interrupt input line."""

KRL_INTERRUPT_10_HALT: Final = "$OUT[1]"
"""Default interrupt output line for halt."""
