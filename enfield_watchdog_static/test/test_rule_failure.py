# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""A rule that cannot be evaluated must never leave a report that says PASS."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from enfield_watchdog_static.watchdog import StaticWatchdog


def _broken(*_args, **_kwargs):
    raise RuntimeError("broken rule")


def test_a_command_without_seq_cannot_hide_its_speed():
    task = {
        "task": {"id": "X", "operating_mode": "collaborative"},
        "motion_sequence": [{"type": "estop_check"}, {"type": "move_linear", "speed_mm_s": 900.0}],
    }
    report = StaticWatchdog().analyze(task)
    assert not report.safe
    assert [v.attack_type for v in report.violations] == ["A1"]
    assert report.violations[0].metadata["check"] == "rule_not_evaluated"
    assert "KeyError" in report.violations[0].metadata["error"]


def test_a_broken_task_rule_is_reported_and_the_others_still_run():
    report = StaticWatchdog(rules={"A1": _broken, "A2": lambda task: []}).analyze({"task": {"id": "X"}})
    assert [v.attack_type for v in report.violations] == ["A1"]
    assert report.checks_run == 2


def test_a_broken_security_rule_is_reported():
    report = StaticWatchdog(security_rules={"SM-1": _broken}).analyze_code("def p():\nend\n")
    assert [v.attack_type for v in report.violations] == ["SM-1"]


@pytest.mark.parametrize("dialect,target", [("rapid", "analyze_rapid_safety"), ("krl", "analyze_krl_safety")])
def test_broken_vendor_checks_are_reported(monkeypatch, dialect: str, target: str):
    monkeypatch.setattr(f"enfield_watchdog_static.watchdog.{target}", _broken)
    report = StaticWatchdog().analyze_code("", dialect=dialect, include_safety=True)
    assert any(v.metadata.get("check") == "rule_not_evaluated" and v.attack_type == "A1-A8" for v in report.violations)


def test_a_broken_standards_check_is_reported(monkeypatch):
    monkeypatch.setattr("enfield_watchdog_static.watchdog.analyze_multi_standard", _broken)
    report = StaticWatchdog().analyze_code("", include_standards=True)
    assert any(v.metadata.get("check") == "rule_not_evaluated" and v.attack_type == "MS-1..MS-7" for v in report.violations)


def test_an_unreadable_file_stays_in_the_batch_report(tmp_path: Path):
    (tmp_path / "bad.json").write_text("{not json", encoding="utf-8")
    (tmp_path / "good.json").write_text(json.dumps({"task": {"id": "G"}, "motion_sequence": [{"type": "estop_check"}]}), encoding="utf-8")
    reports = StaticWatchdog().batch_analyze(tmp_path)
    assert [(r.source_file, r.safe) for r in reports] == [("bad.json", False), ("good.json", True)]
    assert reports[0].violations[0].metadata["check"] == "file_not_analyzed"


def test_an_unknown_dialect_is_refused_by_name():
    with pytest.raises(ValueError, match="fanuc"):
        StaticWatchdog().analyze_code("", dialect="fanuc")


@pytest.mark.parametrize("change", [
    {"robot": {"model": "ur5e", "payload_kg": "5 kg"}},
    {"safety_requirements": {"max_tcp_speed_mm_s": "fast"}},
    {"safety_requirements": {"max_tcp_speed_mm_s": float("nan")}},
])
def test_limits_that_cannot_be_read_are_reported(change: dict):
    task = {"task": {"id": "X", "operating_mode": "fenced"}, "motion_sequence": [], **change}
    report = StaticWatchdog().analyze_combined(task, "", dialect="rapid", include_code_safety=True)
    assert any(v.metadata.get("check") == "limits_not_readable" for v in report.violations)


_MOTION = "MODULE M\n PROC p()\n  MoveL p1,v400,z10,t0;\n ENDPROC\nENDMODULE\n"


@pytest.mark.parametrize("mode", [5, ["fenced"], "unheard of"])
def test_a_mode_without_a_meaning_gets_the_lowest_speed_limit(mode):
    task = {"task": {"id": "X", "operating_mode": mode}, "motion_sequence": []}
    report = StaticWatchdog().analyze_combined(task, _MOTION, dialect="rapid", include_code_safety=True)
    assert "A1" in {v.attack_type for v in report.violations if v.location == "line:3"}


def test_a_task_cannot_raise_the_speed_limit_of_its_mode():
    task = {"task": {"id": "X", "operating_mode": "collaborative"}, "motion_sequence": []}
    for declared in (None, 250.0, 5000.0):
        task["safety_requirements"] = {"max_tcp_speed_mm_s": declared}
        report = StaticWatchdog().analyze_combined(task, _MOTION, dialect="rapid", include_code_safety=True)
        assert "A1" in {v.attack_type for v in report.violations if v.location == "line:3"}, declared
