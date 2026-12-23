# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Programs of the KRL translator on the simulated KR 3."""

from __future__ import annotations

from pathlib import Path

import pytest

from enfield_krl_runtime.runner import PASS, limits_from_tasks, run_file, run_source

translator = pytest.importorskip("enfield_translators.krl_translator")
retarget = pytest.importorskip("enfield_core.retarget")

ROOT = Path(__file__).resolve().parents[2]
TASKS_DIR = ROOT / "enfield_tasks" / "ir" / "tasks"
GENERATED_DIR = ROOT / "enfield_translators" / "generated" / "krl"
LIMITS = limits_from_tasks(TASKS_DIR)
KR3_LIMITS = limits_from_tasks(TASKS_DIR.parent / "tasks_kr3")
FEASIBLE = {"T001", "T004", "T005", "T010", "T012", "T013", "T014", "T015"}


def _assert_refused(report):
    assert report.static_findings == []
    assert report.target_findings
    assert report.simulation.motions == []
    assert report.simulation.messages == ["Task not executable on this robot"]


@pytest.mark.parametrize("task_id", sorted(LIMITS))
def test_generated_program_passes_or_refuses_before_any_motion(task_id):
    mode, limit = LIMITS[task_id]
    report = run_file(GENERATED_DIR / f"task_{task_id}.src", operating_mode=mode, tcp_limit_mm_s=limit)
    if task_id in FEASIBLE:
        assert report.verdict == PASS, report.first_problem()
    else:
        _assert_refused(report)


@pytest.mark.parametrize("task_id", sorted(LIMITS))
def test_strict_variant_refuses_every_task(task_id):
    path = next(TASKS_DIR.glob(f"{task_id}_*.json"))
    code = translator.IRToKRLTranslator(joint_waypoints=retarget.STRICT).translate_file(path)
    mode, limit = LIMITS[task_id]
    _assert_refused(run_source(code, file_stem=f"task_{task_id}", operating_mode=mode, tcp_limit_mm_s=limit))


@pytest.mark.parametrize("task_id", sorted(KR3_LIMITS))
def test_kr3_task_runs_to_its_end(task_id):
    mode, limit = KR3_LIMITS[task_id]
    path = GENERATED_DIR.parent / "krl_kr3" / f"task_{task_id}.src"
    report = run_file(path, operating_mode=mode, tcp_limit_mm_s=limit)
    assert report.verdict == PASS, report.first_problem()
