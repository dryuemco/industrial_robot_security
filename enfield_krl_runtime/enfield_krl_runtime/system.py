# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Loader for config/krl_system.json: types, system variables and routines known to the checker."""

from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

CONFIG_PATH = Path(__file__).parent / "config" / "krl_system.json"


@dataclass(frozen=True)
class SystemVariable:
    type: str
    size: int | None = None
    read_only: bool = False
    range: tuple[float, float] | None = None


@dataclass(frozen=True)
class Routine:
    args: tuple[str, ...]
    required: int
    returns: str | None = None


@dataclass(frozen=True)
class InitMov:
    """Speeds that BAS(#INITMOV) leaves behind."""

    vel_cp_m_s: float
    acc_cp_m_s2: float
    axis_percent: int
    apo_cdis_mm: float


@dataclass(frozen=True)
class KrlSystem:
    robot: str
    name_max_length: int
    interrupt_priorities: tuple[tuple[int, int], ...]
    max_interrupts: int
    max_statements: int
    acc_cp_max_m_s2: float
    axis_accel_deg_s2: float
    initmov: InitMov
    structs: dict[str, dict[str, str]]
    variables: dict[str, SystemVariable]
    routines: dict[str, Routine]
    bas_commands: frozenset[str]


@lru_cache(maxsize=1)
def load_system() -> KrlSystem:
    data: dict[str, Any] = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    return KrlSystem(
        robot=data["robot"],
        name_max_length=data["name_max_length"],
        interrupt_priorities=tuple((a, b) for a, b in data["interrupt_priorities"]),
        max_interrupts=data["max_interrupts"],
        max_statements=data["max_statements"],
        acc_cp_max_m_s2=data["acc_cp_max_m_s2"],
        axis_accel_deg_s2=data["axis_accel_deg_s2"],
        initmov=InitMov(**data["initmov"]),
        structs=data["structs"],
        variables={
            name: SystemVariable(
                info["type"],
                info.get("size"),
                info.get("read_only", False),
                tuple(info["range"]) if "range" in info else None,
            )
            for name, info in data["system_variables"].items()
        },
        routines={
            name: Routine(tuple(info["args"]), info["required"], info.get("returns"))
            for name, info in data["routines"].items()
        },
        bas_commands=frozenset(data["bas_commands"]),
    )
