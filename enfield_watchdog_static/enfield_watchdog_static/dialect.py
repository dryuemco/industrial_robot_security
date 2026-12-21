# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Automatic robot programming language dialect detection (URScript / RAPID / KRL)."""

from __future__ import annotations

import re

SUPPORTED_DIALECTS = ("urscript", "rapid", "krl")

_RAPID_MARKERS = (
    re.compile(r"(?im)^\s*MODULE\b"),
    re.compile(r"(?im)^\s*ENDMODULE\b"),
    re.compile(r"(?im)^\s*PROC\s+\w+\s*\("),
    re.compile(r"(?im)^\s*ENDPROC\b"),
    re.compile(r"\b(?:MoveL|MoveJ|MoveC|MoveAbsJ|ArcLStart|ArcL|WaitTime|StopMove|AccSet|VelSet|SpeedRefresh)\b"),
    re.compile(r"\b(?:tooldata|wobjdata|speeddata|robtarget|jointtarget|loaddata)\b", re.IGNORECASE),
)

_KRL_MARKERS = (
    re.compile(r"(?im)^\s*DEF\s+\w+\s*\("),
    re.compile(r"(?im)^\s*END\s*$"),
    re.compile(r"(?im)^\s*(?:DECL\s+)?(?:E6POS|E6AXIS|FRAME|LOAD)\b"),
    re.compile(r"\$(?:VEL\.CP|VEL_AXIS|ACC\.CP|ACC_AXIS|OV_PRO|TOOL|BASE|LOAD|POS_ACT|AXIS_ACT|OUT|IN|STOPMESS)\b", re.IGNORECASE),
    re.compile(r"(?im)^\s*(?:PTP|LIN|CIRC|PTP_REL|LIN_REL)\s+"),
    re.compile(r"\bBAS\s*\(\s*#", re.IGNORECASE),
)

_URSCRIPT_MARKERS = (
    re.compile(r"(?im)^\s*def\s+\w+\s*\(\s*\)\s*:"),
    re.compile(r"\b(?:movej|movel|movec|servoj|speedl|speedj)\s*\(", re.IGNORECASE),
    re.compile(r"\b(?:set_tcp|set_payload|set_digital_out|get_actual_tcp_pose|textmsg|popup)\s*\(", re.IGNORECASE),
    re.compile(r"\bp\s*\["),
)


def detect_dialect(code: str, filename: str = "") -> str:
    """Detect whether ``code`` is URScript, ABB RAPID, or KUKA KRL.

    Falls back to ``"urscript"`` when ambiguous to preserve legacy behavior.
    """
    ext = filename.lower().rsplit(".", 1)[-1] if "." in filename else ""
    if ext in ("mod", "prg", "sys"):
        return "rapid"
    if ext in ("src", "dat", "sub"):
        return "krl"
    if ext == "script":
        return "urscript"

    rapid_score = sum(1 for rx in _RAPID_MARKERS if rx.search(code))
    krl_score = sum(1 for rx in _KRL_MARKERS if rx.search(code))
    ur_score = sum(1 for rx in _URSCRIPT_MARKERS if rx.search(code))

    if rapid_score > krl_score and rapid_score > ur_score and rapid_score > 0:
        return "rapid"
    if krl_score > rapid_score and krl_score > ur_score and krl_score > 0:
        return "krl"
    return "urscript"
