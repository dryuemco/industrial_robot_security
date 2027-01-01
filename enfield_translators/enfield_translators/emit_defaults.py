# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Typed Final constants for RAPID & KRL emitter defaults."""

from __future__ import annotations

from typing import Final

from enfield_core.dialects import RAPID_DO_PREFIX  # noqa: F401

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
RAPID_ZONE_MM: Final = (1, 5, 10, 15, 20, 30, 40, 50, 60, 80, 100, 150, 200)
"""Radii of the predefined zonedata z1..z200; the largest one within the blend radius is used."""

RAPID_MODULE_PREFIX: Final = "mod_"
"""Module name prefix. Module and routine share one name space, so the names must differ."""

RAPID_ESTOP_SIGNAL: Final = "di_estop"
"""Emergency stop input. It and the outputs RAPID_DO_PREFIX + port must exist on the controller
(enfield_robots_abb_gofa/config/fact_io_signals.cfg). The prefix lives in the core because the watchdog reads it too."""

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

KRL_VEL_AXIS_FENCED_PCT: Final = 40
KRL_VEL_AXIS_MIN_PCT: Final = 1
"""Axis speed limit in a fenced cell (%), and the lowest value $VEL_AXIS accepts."""

KRL_ACC_CP_MAX_M_S2: Final = 2.0
"""Upper bound for $ACC.CP in m/s2."""

KRL_ESTOP_PRIORITY: Final = 10
KRL_STOPM_PRIORITY: Final = 3
"""Interrupt of the stop input, and the one KUKA reserves for IR_STOPM."""

KRL_HOLDING_TOOLS: Final = ("gripper", "suction")
"""Tools that keep their outputs in a stop, because they would drop the part."""

KRL_NAME_MAX_LENGTH: Final = 24
"""Longest program and file name on a KR C controller."""
