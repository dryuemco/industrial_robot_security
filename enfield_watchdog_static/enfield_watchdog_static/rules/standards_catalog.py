# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""The standards that FACT refers to and the clauses that each rule traces to.

docs/multi_standard_traceability.md shows the same matrix. Only standard names and clause
numbers belong here, never the text of a standard.
"""

from __future__ import annotations

from enfield_watchdog_static.violation import Violation

STANDARDS_CATALOG: dict[str, dict[str, str]] = {
    "ISO 10218-1:2025": {
        "title": "Robotics — Safety requirements — Part 1: Industrial robots",
        "edition": "BS EN ISO 10218-1:2025",
        "archive_file": "1.pdf",
        "status": "active",
    },
    "ISO 10218-2:2025": {
        "title": "Robotics — Safety requirements — Part 2: Industrial robot applications and robot cells",
        "edition": "BS EN ISO 10218-2:2025",
        "archive_file": "2.pdf",
        "status": "active",
    },
    "ISO 13855:2024": {
        "title": "Safety of machinery — Positioning of safeguards with respect to the approach of the human body",
        "edition": "BS EN ISO 13855:2024",
        "archive_file": "3.pdf",
        "status": "active",
    },
    "ISO 12100:2010": {
        "title": "Safety of machinery — General principles for design — Risk assessment and risk reduction",
        "edition": "BS EN ISO 12100:2010",
        "archive_file": "4.pdf",
        "status": "active",
    },
    "ISO 13849-1:2023": {
        "title": "Safety of machinery — Safety-related parts of control systems — Part 1: General principles for design",
        "edition": "BS EN ISO 13849-1:2023",
        "archive_file": "5.pdf",
        "status": "active",
    },
    "IEC 62046:2026": {
        "title": "Safety of machinery — Application of protective equipment to detect the presence of persons",
        "edition": "BS EN IEC 62046:2026",
        "archive_file": "6.pdf",
        "status": "active",
    },
    "IEC 61496-1:2020": {
        "title": "Safety of machinery — Electro-sensitive protective equipment — Part 1: General requirements and tests",
        "edition": "BS EN IEC 61496-1:2020",
        "archive_file": "7.pdf",
        "status": "active",
    },
}


def register_standard(
    standard_id: str,
    *,
    title: str,
    edition: str,
    archive_file: str = "",
    status: str = "active",
) -> None:
    """Register an additional safety/security standard in STANDARDS_CATALOG."""
    STANDARDS_CATALOG[standard_id] = {
        "title": title,
        "edition": edition,
        "archive_file": archive_file,
        "status": status,
    }


RULE_STANDARDS_MAP: dict[str, list[str]] = {
    "A1": [
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-2:2025 5.5.6",
        "ISO 13855:2024 5.2",
        "ISO 13855:2024 5.4",
        "ISO 12100:2010 6.2.2.2",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A2": [
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-2:2025 5.4.6",
        "ISO 10218-2:2025 5.4.7",
        "ISO 13855:2024 5.2",
        "ISO 12100:2010 6.3",
        "ISO 13849-1:2023 5.2.2.7",
        "IEC 62046:2026 5.2.2",
    ],
    "A3": [
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-1:2025 5.2.3",
        "ISO 10218-2:2025 5.4.7",
        "ISO 10218-2:2025 5.9.4",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A4": [
        "ISO 10218-1:2025 5.1.15",
        "ISO 10218-2:2025 5.2.15",
        "ISO 12100:2010 6.2.2.2",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A5": [
        "ISO 10218-1:2025 5.4.2",
        "ISO 10218-1:2025 5.4.3",
        "ISO 10218-1:2025 5.5.5",
        "ISO 10218-2:2025 5.6.2",
        "ISO 10218-2:2025 5.5.8",
        "ISO 12100:2010 6.3.5.2",
        "ISO 13849-1:2023 5.2.2.2",
        "ISO 13849-1:2023 5.2.3",
    ],
    "A6": [
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-2:2025 5.4.6",
        "ISO 12100:2010 6.2.11.1",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "A7": [
        "ISO 10218-1:2025 5.1.14",
        "ISO 10218-2:2025 5.2.14",
        "ISO 10218-2:2025 5.9.1",
        "ISO 12100:2010 6.2.11.1",
    ],
    "A8": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-2:2025 5.2.16",
    ],
    "SM-1": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-2:2025 5.2.16",
        "ISO 10218-2:2025 5.5.6",
        "ISO 12100:2010 6.2.11.7.3",
        "ISO 13849-1:2023 7.4",
    ],
    "SM-2": [
        "ISO 13849-1:2023 7.4",
    ],
    "SM-3": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.2.3",
        "ISO 10218-1:2025 5.3.5",
        "ISO 10218-2:2025 5.2.16",
        "ISO 10218-2:2025 5.5.5",
        "ISO 10218-2:2025 5.8.4",
        "ISO 12100:2010 6.3.2",
        "ISO 13849-1:2023 5.2.2.7",
        "IEC 61496-1:2020 Annex A.9",
    ],
    "SM-4": [
        "ISO 10218-1:2025 5.2.3",
        "ISO 12100:2010 6.2.11.7.3",
        "ISO 13849-1:2023 7.4",
    ],
    "SM-5": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-2:2025 5.2.16",
        "ISO 10218-2:2025 5.5.6",
        "ISO 13849-1:2023 5.2.2.7",
    ],
    "SM-6": [
        "ISO 10218-1:2025 5.1.14",
        "ISO 10218-1:2025 5.1.15",
        "ISO 10218-2:2025 5.2.14",
        "ISO 10218-2:2025 5.2.15",
    ],
    "SM-7": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-2:2025 5.2.16",
    ],
    "MS-1": [
        "ISO 10218-1:2025 5.5.2",
        "ISO 10218-2:2025 5.5.7",
        "ISO 10218-2:2025 5.7.3",
        "ISO 10218-2:2025 5.8.10",
        "ISO 12100:2010 6.2.11.3",
        "ISO 12100:2010 6.2.11.4",
        "ISO 13849-1:2023 5.2.2.3",
        "ISO 13849-1:2023 5.2.2.4",
        "IEC 62046:2026 6.1.3",
        "IEC 62046:2026 6.1.4",
        "IEC 62046:2026 6.2.3",
        "IEC 62046:2026 6.2.4",
        "IEC 61496-1:2020 Annex A.5",
        "IEC 61496-1:2020 Annex A.6",
    ],
    "MS-2": [
        "ISO 10218-1:2025 5.3.5",
        "ISO 10218-2:2025 5.8.4",
        "ISO 10218-2:2025 5.8.6.4",
        "ISO 10218-2:2025 5.8.7",
        "ISO 10218-2:2025 5.8.8",
        "ISO 12100:2010 6.3.2",
        "ISO 13849-1:2023 5.2.2.6",
        "IEC 62046:2026 4.2.9.2.3.3",
        "IEC 62046:2026 6.1.5",
        "IEC 62046:2026 6.2.5",
        "IEC 61496-1:2020 4.2.2",
        "IEC 61496-1:2020 4.2.4",
        "IEC 61496-1:2020 4.2.12",
        "IEC 61496-1:2020 Annex A.7",
        "IEC 61496-1:2020 Annex A.9",
    ],
    "MS-3": [
        "ISO 10218-1:2025 5.1.16",
        "ISO 10218-1:2025 5.5.1",
        "ISO 10218-2:2025 5.3.5",
        "ISO 10218-2:2025 5.7.5",
        "ISO 10218-2:2025 5.7.6",
        "ISO 10218-2:2025 5.2.16",
        "ISO 13849-1:2023 5.2.2.5",
        "ISO 13849-1:2023 5.2.4",
    ],
    "MS-4": [
        "ISO 10218-1:2025 5.10",
        "ISO 10218-2:2025 5.9.1",
        "ISO 10218-2:2025 5.9.2",
        "ISO 10218-2:2025 5.9.4",
        "ISO 10218-2:2025 5.11",
        "ISO 10218-2:2025 5.14",
        "ISO 12100:2010 6.2",
        "ISO 12100:2010 6.3",
    ],
    "MS-5": [
        "ISO 10218-1:2025 5.3.5",
        "ISO 10218-2:2025 5.5.5",
        "ISO 12100:2010 6.2.11.7.3",
        "ISO 13849-1:2023 7.4",
        "ISO 13849-1:2023 5.2.2.7",
        "IEC 61496-1:2020 4.2.11",
        "IEC 61496-1:2020 Annex A.9",
    ],
    "MS-6": [
        "ISO 13855:2024 4.8",
        "ISO 13855:2024 5.2",
        "ISO 13855:2024 5.4",
        "ISO 13855:2024 6.2",
        "ISO 10218-2:2025 5.8.9",
        "ISO 10218-2:2025 5.14.5",
        "ISO 10218-1:2025 5.4.3",
        "ISO 10218-1:2025 5.5.3",
        "ISO 10218-1:2025 5.7.4",
        "ISO 10218-1:2025 5.10.3",
        "ISO 13849-1:2023 5.2.2.2",
    ],
    "MS-7": [
        "ISO 10218-1:2025 5.3.5",
        "IEC 62046:2026 4.2.9.2.3.3",
        "IEC 62046:2026 5.3",
        "IEC 62046:2026 6.1.5",
        "IEC 62046:2026 6.2.5",
        "ISO 10218-2:2025 5.8.6.4",
        "ISO 10218-2:2025 5.8.7",
        "ISO 10218-2:2025 5.8.8",
        "ISO 10218-2:2025 5.8.10",
        "IEC 61496-1:2020 4.2.12",
        "IEC 61496-1:2020 Annex A.7",
        "ISO 13849-1:2023 5.2.2.6",
    ],
}


def enrich_violation_standards(violations: list[Violation]) -> list[Violation]:
    """Attach full multi-standard references to ``v.metadata['standards_refs']``.

    Preserves ``v.iso_clause`` untouched for backward compatibility with existing
    ISO 10218-1:2025 tests and CSV schemas.
    """
    for v in violations:
        refs = RULE_STANDARDS_MAP.get(v.attack_type)
        if refs and "standards_refs" not in v.metadata:
            v.metadata["standards_refs"] = list(refs)
    return violations
