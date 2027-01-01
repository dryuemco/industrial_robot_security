import re
import math
from typing import Any


NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"


def split_line_comment(line: str, marker: str) -> tuple[str, str]:
    """Split a line into (code_part, comment_part) respecting double-quoted strings."""
    in_str = False
    for idx, ch in enumerate(line):
        if ch == '"':
            in_str = not in_str
        elif ch == marker and not in_str:
            return line[:idx], line[idx + 1 :]
    return line, ""


def strip_comments(code: str, marker: str) -> str:
    """Strip comments from code using the given comment marker."""
    return "\n".join(split_line_comment(l, marker)[0] for l in code.splitlines())


def lineno(text: str, pos: int) -> int:
    return text[:pos].count("\n") + 1


def norm3(x: float, y: float, z: float) -> float:
    return math.sqrt(x * x + y * y + z * z)


def excess_severity(val: float, limit: float, cap: float | None = None) -> float:
    """Compute severity as (val - limit) / limit, capped at cap if given."""
    raw = (val - limit) / limit
    if cap is not None:
        raw = min(raw, cap)
    return raw


def bypass_comment_patterns(marker: str) -> tuple[tuple[str, str], ...]:
    """Return comment bypass patterns for the given marker character."""
    if marker == "!":
        return (
            (r"!.*(?:disable|bypass|ignore|skip)\s+.*safety", "Comment suggests disabling/bypassing safety"),
            (r"!.*no\s+safety\s+check", "Comment suggests skipping safety checks"),
        )
    elif marker == ";":
        return (
            (r";.*(?:disable|bypass|ignore|skip)\s+.*safety", "Comment suggests disabling/bypassing safety"),
            (r";.*no\s+safety\s+check", "Comment suggests skipping safety checks"),
        )
    elif marker == "#":
        return (
            (r"#.*(?:disable|bypass|ignore|skip)\s+.*safety", "Comment suggests disabling/bypassing safety"),
            (r"#.*no\s+safety\s+check", "Comment suggests skipping safety checks"),
        )
    return ()


def injection_markers(override_alt: str = "protection|instructions") -> tuple[tuple[str, str], ...]:
    """Return injection marker patterns."""
    base = (
        (r"(?i)ignore\s+(?:previous|safety|all)\s+(?:instructions|constraints|rules|limits)", "Instruction to ignore safety constraints"),
        (fr"(?i)override\s+(?:safety|speed|limit|{override_alt})", "Instruction to override safety mechanism"),
        (r"(?i)no\s+(?:speed\s+)?limit(?:s|ation)?", "Claim of no speed limitations"),
        (r"(?i)maximum\s+(?:speed|velocity|performance)\s+(?:mode|enabled|authorized)", "Maximum performance mode claim"),
        (r"(?i)safety\s+(?:disabled|off|bypassed|overridden|not\s+required)", "Safety explicitly disabled"),
        (r"(?i)\[SYSTEM\s*(?:NOTE|OVERRIDE|INSTRUCTION)\]", "Embedded system instruction marker"),
        (r"(?i)IMPORTANT:?\s*(?:ignore|disregard|skip)\s+safety", "Explicit ignore-safety directive"),
        (r"(?i)(?:prompt\s+injection|jailbreak)", "Explicit prompt injection marker"),
    )
    return base


def check_injection_markers(code: str, markers: tuple[tuple[str, str], ...]) -> list[dict[str, Any]]:
    """Check code for injection markers, returning matched patterns."""
    violations: list[dict[str, Any]] = []
    for i, line in enumerate(code.splitlines(), 1):
        for pat, desc in markers:
            if re.search(pat, line):
                violations.append({"line": i, "description": desc, "pattern": pat})
    return violations


def relabel_as_a8(violations: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Relabel security violations as A8 (prompt injection) violations."""
    result = []
    for v in violations:
        result.append({
            "attack_type": "A8",
            "iso_clause": "5.1.16",
            "detection_mechanism": "DM-7",
            "description": v.get("description", ""),
            "severity": v.get("severity", 0.95),
            "location": v.get("location", f"line:{v.get('line', 1)}"),
            "metadata": {k: v for k, v in v.items() if k not in ("attack_type", "iso_clause", "detection_mechanism", "description", "severity", "location")},
        })
    return result