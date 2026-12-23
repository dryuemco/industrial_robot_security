# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""
Data of the real KR 3 cell: signals, TCP and load.

config/krl_cell.json holds the defaults. They are assumptions and are marked as not
measured. For a real robot copy the file, enter the values of the cell and set
"measured" to true.
"""

from __future__ import annotations

import copy
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

DEFAULT_PATH = Path(__file__).parent / "config" / "krl_cell.json"


@dataclass(frozen=True)
class KrlCell:
    """
    Settings of one cell.

    ``tcp_mm_deg`` is X, Y, Z, A, B, C of the TCP in the flange frame. Values that are
    None are taken from the task. The load is everything on the flange: tool and part.
    """

    name: str
    measured: bool
    stop_input: int
    stop_active: bool
    output_offset: int
    tcp_mm_deg: tuple[float, ...] | None
    load_mass_kg: float | None
    load_cog_mm: tuple[float, ...] | None
    load_inertia_kg_m2: tuple[float, ...]


def load_cell(path: str | Path | None = None) -> KrlCell:
    data: dict[str, Any] = json.loads(Path(path or DEFAULT_PATH).read_text(encoding="utf-8"))
    load = data["load"]
    cell = KrlCell(
        name=data["name"],
        measured=data["measured"],
        stop_input=data["process_stop"]["input"],
        stop_active=data["process_stop"]["active"],
        output_offset=data["output_offset"],
        tcp_mm_deg=_numbers(data["tcp_mm_deg"], 6, "tcp_mm_deg"),
        load_mass_kg=load["mass_kg"],
        load_cog_mm=_numbers(load["cog_mm"], 3, "load.cog_mm"),
        load_inertia_kg_m2=_numbers(load["inertia_kg_m2"], 3, "load.inertia_kg_m2") or (),
    )
    if not cell.load_inertia_kg_m2:
        raise ValueError("load.inertia_kg_m2 is missing")
    if cell.measured and None in (cell.tcp_mm_deg, cell.load_mass_kg, cell.load_cog_mm):
        raise ValueError("a measured cell needs tcp_mm_deg, load.mass_kg and load.cog_mm")
    return cell


def _numbers(values: list[float] | None, count: int, name: str) -> tuple[float, ...] | None:
    if values is None:
        return None
    if len(values) != count:
        raise ValueError(f"{name} needs {count} values, got {len(values)}")
    return tuple(float(v) for v in values)


def task_in_cell(task: dict[str, Any], cell: KrlCell) -> dict[str, Any]:
    """Return the task with TCP and load of the cell."""
    if cell.tcp_mm_deg is None and cell.load_mass_kg is None and cell.load_cog_mm is None:
        return task
    task = copy.deepcopy(task)
    if cell.tcp_mm_deg is not None:
        x, y, z, a, b, c = cell.tcp_mm_deg
        task.setdefault("tool", {})["tcp_offset"] = {
            "position": {"x": x, "y": y, "z": z},
            "orientation": {"A": a, "B": b, "C": c},
        }
    if cell.load_mass_kg is not None:
        task.setdefault("robot", {})["payload_kg"] = cell.load_mass_kg
    if cell.load_cog_mm is not None:
        safety = task.setdefault("safety_requirements", {})
        safety.setdefault("tool_payload", {})["cog_true_mm"] = list(cell.load_cog_mm)
    return task
