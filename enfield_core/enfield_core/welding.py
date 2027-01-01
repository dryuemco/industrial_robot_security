# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Heat input, WPS file and qualified range (EN 1011-1, ISO 15609-1, ISO 15614-1)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

from enfield_core.json_fields import JsonFields, read_json_object

BASE_DIR = Path(__file__).parent
PROCESSES_PATH = BASE_DIR / "config" / "welding_processes.json"
EXAMPLE_PROCEDURE_PATH = BASE_DIR / "config" / "examples" / "welding_procedure_example.json"

HEAT_INPUT_MARGIN = 0.25  # level 2 margin of ISO 15614-1 around the heat input of the test piece
J_TO_KJ = 1e-3
QUALIFICATION_LEVELS = (1, 2)


@dataclass(frozen=True)
class Range:
    """Closed interval [low, high]; high may be math.inf."""

    low: float
    high: float

    def contains(self, value: float, rel_tol: float = 0.0) -> bool:
        if math.isnan(value):
            return False
        return self.low * (1 - rel_tol) <= value <= self.high * (1 + rel_tol)


@dataclass(frozen=True)
class Qualification:
    record_id: str
    level: int
    test_heat_input_kj_per_mm: float
    impact_requirements: bool
    hardness_requirements: bool


@dataclass(frozen=True)
class WeldingProcedure:
    wps_id: str
    status: str
    process: str
    current_a: Range
    voltage_v: Range
    wire_feed_m_min: Range
    travel_speed_mm_s: Range
    gas_flow_l_min: Range
    shielding_gas: str
    heat_input_kj_per_mm: Range
    qualification: Qualification | None


@lru_cache(maxsize=None)
def _processes() -> dict[str, dict[str, Any]]:
    return read_json_object(PROCESSES_PATH)["processes"]


def thermal_efficiency(process: str) -> float:
    """Return the factor k of EN 1011-1 for a process number of ISO 4063."""
    known = _processes()
    if process not in known:
        raise ValueError(f"unknown welding process: {process}")
    return float(known[process]["thermal_efficiency"])


def heat_input_kj_per_mm(
    k: float, voltage_v: float, current_a: float, travel_speed_mm_s: float
) -> float:
    """Calculate the heat input k * U * I / v of EN 1011-1 in kJ/mm, with v in mm/s."""
    names = ("k", "voltage_v", "current_a", "travel_speed_mm_s")
    values = (k, voltage_v, current_a, travel_speed_mm_s)
    for name, value in zip(names, values):
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if travel_speed_mm_s <= 0:
        raise ValueError("travel_speed_mm_s must be greater than zero")
    return k * voltage_v * current_a / travel_speed_mm_s * J_TO_KJ


def qualified_heat_input_range(q: Qualification) -> Range:
    """Return the heat input that the test qualifies; math.inf stands for no upper limit."""
    tested = q.test_heat_input_kj_per_mm
    if q.level == 1:
        return Range(0.0, tested)
    return Range(
        low=tested * (1 - HEAT_INPUT_MARGIN) if q.hardness_requirements else 0.0,
        high=tested * (1 + HEAT_INPUT_MARGIN) if q.impact_requirements else math.inf,
    )


def _range(raw: JsonFields, key: str, above: float | None = None) -> Range:
    return Range(*raw.pair(key, minimum=0.0, above=above))


def _qualification(data: Any, path: str) -> Qualification:
    raw = JsonFields(data, Qualification, path)
    if type(raw["level"]) is not int or raw["level"] not in QUALIFICATION_LEVELS:
        raise ValueError(f"{path}level must be one of {list(QUALIFICATION_LEVELS)}")
    return Qualification(
        record_id=raw.text("record_id"),
        level=raw["level"],
        test_heat_input_kj_per_mm=raw.number("test_heat_input_kj_per_mm", above=0.0),
        impact_requirements=raw.flag("impact_requirements"),
        hardness_requirements=raw.flag("hardness_requirements"),
    )


def load_welding_procedure(source: Path | str | dict[str, Any]) -> WeldingProcedure:
    """Read a WPS from a JSON file or a dict; a fault raises ValueError with the field name."""
    raw = JsonFields(read_json_object(source), WeldingProcedure, optional=("schema_version",))
    process = raw.text("process")
    thermal_efficiency(process)  # refuses an unknown process
    record = raw["qualification"]
    return WeldingProcedure(
        wps_id=raw.text("wps_id"),
        status=raw.text("status"),
        process=process,
        current_a=_range(raw, "current_a"),
        voltage_v=_range(raw, "voltage_v"),
        wire_feed_m_min=_range(raw, "wire_feed_m_min"),
        travel_speed_mm_s=_range(raw, "travel_speed_mm_s", above=0.0),
        gas_flow_l_min=_range(raw, "gas_flow_l_min"),
        shielding_gas=raw.text("shielding_gas"),
        heat_input_kj_per_mm=_range(raw, "heat_input_kj_per_mm"),
        qualification=None if record is None else _qualification(record, "qualification."),
    )
