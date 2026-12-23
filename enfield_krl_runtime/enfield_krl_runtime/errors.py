# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Error kinds and the finding record shared by parser, checker and simulator."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

SYNTAX = "syntax"
UNSUPPORTED = "unsupported"
UNDECLARED = "undeclared"
TYPE = "type"
STRUCTURE = "structure"
AXIS_LIMIT = "axis_limit"
OVERSPEED = "overspeed"
ACCELERATION = "acceleration"
AXIS_SPEED = "axis_speed"
VALUE_RANGE = "value_range"
NOT_INITIALISED = "not_initialised"
PAYLOAD = "payload"
DEADLOCK = "deadlock"
MOTION_AFTER_STOP = "motion_after_stop"


@dataclass(frozen=True)
class Finding:
    kind: str
    line: int
    detail: str

    def __str__(self) -> str:
        return f"line {self.line}: {self.kind}: {self.detail}"

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


class KrlError(Exception):
    """A problem that ends parsing or execution."""

    def __init__(self, kind: str, line: int, detail: str) -> None:
        self.finding = Finding(kind, line, detail)
        super().__init__(str(self.finding))
