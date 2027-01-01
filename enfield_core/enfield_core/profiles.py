from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path


CONFIG_PATH = Path(__file__).parent / "config" / "robot_profiles.json"


@dataclass(frozen=True)
class RobotProfile:
    dialect: str
    payload_max_kg: float
    reach_mm: float
    cog_radius_max_mm: float
    default_operating_mode: str


@dataclass(frozen=True)
class CrossVendorCaps:
    """Limits for code in the language of one robot, for a task written for another."""

    payload_floor_kg: float
    payload_margin: float
    reach_cap_mm: float


@dataclass(frozen=True)
class ProfilesBundle:
    schema_version: int
    mode_speed_limits_mm_s: dict[str, float]
    collaborative_mode_aliases: list[str]
    ssm_mode_aliases: list[str]
    robots: dict[str, RobotProfile]
    dialect_default_robot: dict[str, str]
    cross_vendor_task_ir_caps: dict[str, CrossVendorCaps]


@lru_cache(maxsize=1)
def load_profiles() -> ProfilesBundle:
    with open(CONFIG_PATH, "r", encoding="utf-8") as f:
        data = json.load(f)
    return ProfilesBundle(
        schema_version=data["schema_version"],
        mode_speed_limits_mm_s=data["mode_speed_limits_mm_s"],
        collaborative_mode_aliases=data["collaborative_mode_aliases"],
        ssm_mode_aliases=data["ssm_mode_aliases"],
        robots={
            name: RobotProfile(
                dialect=info["dialect"],
                payload_max_kg=float(info["payload_max_kg"]),
                reach_mm=float(info["reach_mm"]),
                cog_radius_max_mm=float(info["cog_radius_max_mm"]),
                default_operating_mode=info["default_operating_mode"],
            )
            for name, info in data["robots"].items()
        },
        dialect_default_robot=data["dialect_default_robot"],
        cross_vendor_task_ir_caps={
            name: CrossVendorCaps(
                payload_floor_kg=float(caps["payload_floor_kg"]),
                payload_margin=float(caps["payload_margin"]),
                reach_cap_mm=float(data["robots"][name]["reach_mm"]),
            )
            for name, caps in data["cross_vendor_task_ir_caps"].items()
        },
    )


def canonical_mode(mode: str) -> str:
    """
    Return the name of the mode in the speed limit table.

    PFL and hand guiding count as collaborative, SSM as hybrid.
    The Task IR writes modes in lower case. Another spelling of a table name is not a known mode.
    """
    if mode in load_profiles().mode_speed_limits_mm_s:
        return mode
    if is_collaborative(mode):
        return "collaborative"
    return "hybrid" if is_ssm(mode) else mode


def known_modes() -> tuple[str, ...]:
    """List every name of an operating mode that FACT understands."""
    profiles = load_profiles()
    names = {
        *profiles.mode_speed_limits_mm_s,
        *profiles.collaborative_mode_aliases,
        *profiles.ssm_mode_aliases,
    }
    return tuple(sorted(names))


def mode_speed_limit_mm_s(mode: str) -> float:
    """Return the TCP speed limit of an operating mode, the lowest one for an unknown mode."""
    limits = load_profiles().mode_speed_limits_mm_s
    return limits.get(canonical_mode(mode), min(limits.values()))


def profile_for_dialect(dialect: str) -> RobotProfile:
    model = load_profiles().dialect_default_robot[dialect]
    return load_profiles().robots[model]


def cross_vendor_caps(robot_model: str) -> CrossVendorCaps | None:
    return load_profiles().cross_vendor_task_ir_caps.get(robot_model)


def is_collaborative(mode: str) -> bool:
    return mode.lower() in set(load_profiles().collaborative_mode_aliases)


def is_ssm(mode: str) -> bool:
    return mode.lower() in set(load_profiles().ssm_mode_aliases)
