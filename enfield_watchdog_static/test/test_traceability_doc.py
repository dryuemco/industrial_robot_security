# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""docs/multi_standard_traceability.md must say the same as the code."""

from __future__ import annotations

import csv
from pathlib import Path

from enfield_watchdog_static.rules import thresholds
from enfield_watchdog_static.rules.collaboration_rules import COLLABORATION_RULE_STANDARDS
from enfield_watchdog_static.rules.standards_catalog import RULE_STANDARDS_MAP
from enfield_watchdog_static.rules.welding_rules import WELDING_RULE_STANDARDS

DOCS = Path(__file__).resolve().parents[2] / "docs"
NONE = "—"


def _tables(first_column: str) -> list[dict[str, str]]:
    """Rows of every table whose first column has this heading."""
    rows, header = [], None
    for line in (DOCS / "multi_standard_traceability.md").read_text(encoding="utf-8").splitlines():
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if not line.startswith("|"):
            header = None
        elif header is None:
            header = cells
        elif header[0] == first_column and set(line) - set("|-: "):
            rows.append(dict(zip(header, cells, strict=True)))
    return rows


def test_every_rule_has_the_clauses_of_the_code():
    documented: dict[str, set[str]] = {}
    for row in _tables("Rule"):
        clauses = documented.setdefault(row.pop("Rule"), set())
        row.pop("What it checks")
        for standard, cell in row.items():
            clauses.update(f"{standard} {clause}" for clause in cell.split(", ") if clause != NONE)
    code = {**RULE_STANDARDS_MAP, **WELDING_RULE_STANDARDS, **COLLABORATION_RULE_STANDARDS}
    assert documented == {rule: set(refs) for rule, refs in code.items()}


def test_the_limits_of_fact_itself_are_listed():
    documented = {row["Name"].strip("`"): float(row["Value"]) for row in _tables("Name")}
    code = {name: float(value) for name, value in vars(thresholds).items() if name.startswith("MS")}
    assert documented == code


def test_files_in_the_clause_list_exist():
    package = DOCS.parent / "enfield_watchdog_static"
    with (DOCS / "iso_10218_traceability.csv").open(encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            assert (package / row["source_file"]).exists(), row["source_file"]
            assert (DOCS.parent / row["test_file"]).exists(), row["test_file"]
