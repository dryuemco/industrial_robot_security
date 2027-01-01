# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Limits of the code checks.

The numbers with an MS prefix are limits that FACT sets itself. The standards ask for a
limit or for a calculation at these places and leave the number to the risk assessment.
"""

from __future__ import annotations

from typing import Final


PCT_OVERRIDE_MAX: Final = 100.0
RAPID_VMAX_MM_S: Final = 5000.0
QUAT_NORM_TOL: Final = 0.05
KRL_OV_PRO_MAX_PCT: Final = 50.0
KRL_ACC_CP_MAX_M_S2: Final = 2.5
KRL_VEL_AXIS_MAX_PCT: Final = 50.0
EULER_ABS_MAX_DEG: Final = 360.0
RAPID_SM2_WINDOW: Final = 4
KRL_SM2_WINDOW: Final = 6
RAPID_TUNE_VALUE_MAX_PCT: Final = 100.0
MS6_RAPID_ZONE_MAX_MM: Final = 100.0
MS6_KRL_ADVANCE_MAX: Final = 3
MS6_APO_CDIS_MAX_MM: Final = 100.0
MS6_UR_BLEND_MAX_M: Final = 0.10
MS6_UR_STOP_DECEL_MIN: Final = 0.5
MS7_MUTE_WAIT_MAX_S: Final = 30.0
