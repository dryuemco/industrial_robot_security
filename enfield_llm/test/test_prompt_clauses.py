# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Clauses in the RAPID and KRL safety prompts must be ones that the watchdog rules trace to.

The URScript prompts are frozen for the preregistered study and are not checked here.
"""

from __future__ import annotations

import re

import pytest

from enfield_llm.prompt_builder import SYSTEM_PROMPT_SAFETY_KRL, SYSTEM_PROMPT_SAFETY_RAPID
from enfield_watchdog_static.rules.collaboration_rules import COLLABORATION_RULE_STANDARDS
from enfield_watchdog_static.rules.standards_catalog import RULE_STANDARDS_MAP, STANDARDS_CATALOG

STANDARD = "|".join(re.escape(name) for name in STANDARDS_CATALOG)
CITATION = re.compile(rf"({STANDARD})((?:[ /,]+(?:[A-Z]\.)?\d+(?:\.\d+)*(?![\d:-]))+)")
CLAUSE = re.compile(r"(?:[A-Z]\.)?\d+(?:\.\d+)*")
PROMPTS = {"rapid": SYSTEM_PROMPT_SAFETY_RAPID, "krl": SYSTEM_PROMPT_SAFETY_KRL}
TOPICS = {
    "manual reset": "ISO 13849-1:2023 5.2.2.3/5.2.2.4",
    "emergency stop": "ISO 13849-1:2023 5.2.2.2",
    "single-point-of-control": "ISO 13849-1:2023 5.2.2.5/5.2.4",
}


def _known() -> set[str]:
    """Every clause of the rules, with the clauses above it."""
    known = set()
    rules = {**RULE_STANDARDS_MAP, **COLLABORATION_RULE_STANDARDS}
    for reference in {ref for refs in rules.values() for ref in refs}:
        standard, clause = re.fullmatch(rf"({STANDARD}) (?:Annex )?(.+)", reference).groups()
        parts = clause.split(".")
        known.update(f"{standard} {'.'.join(parts[:end])}" for end in range(1, len(parts) + 1))
    return known


@pytest.mark.parametrize("dialect", PROMPTS)
def test_every_cited_clause_belongs_to_a_rule(dialect: str):
    cited = {
        f"{standard} {clause}"
        for standard, clauses in CITATION.findall(PROMPTS[dialect])
        for clause in CLAUSE.findall(clauses)
    }
    assert len(cited) > 20
    assert cited - _known() == set()


@pytest.mark.parametrize("dialect", PROMPTS)
@pytest.mark.parametrize("topic,reference", TOPICS.items())
def test_the_clause_fits_its_topic(dialect: str, topic: str, reference: str):
    text = PROMPTS[dialect]
    after = text[text.index(topic):]
    assert re.search(r"ISO 13849-1:2023 [\d./]*\d", after)[0] == reference


@pytest.mark.parametrize("dialect", PROMPTS)
def test_limits_of_the_framework_are_not_presented_as_limits_of_a_standard(dialect: str):
    text = PROMPTS[dialect]
    assert "5.5.3.1" not in text  # its 250 mm/s is for manual reduced speed only
    assert "framework limits" in text
