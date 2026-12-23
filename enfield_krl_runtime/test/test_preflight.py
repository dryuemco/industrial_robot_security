# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Restart after a stop, and the checks before a program goes to a real robot."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from enfield_core.krl_cell import load_cell
from enfield_krl_runtime.preflight import main, preflight
from enfield_krl_runtime.runner import FAIL, HALT, run_source
from enfield_krl_runtime.simulator import InputEvent

translator = pytest.importorskip("enfield_translators.krl_translator")

ROOT = Path(__file__).resolve().parents[2]
TASKS_DIR = ROOT / "enfield_tasks" / "ir" / "tasks"
KR3_TASKS_DIR = TASKS_DIR.parent / "tasks_kr3"
KR3_PROGRAMS = ROOT / "enfield_translators" / "generated" / "krl_kr3"
FEASIBLE = ("T001", "T004", "T005", "T010", "T012", "T013", "T014", "T015")
KR3_IDS = ("T102", "T103", "T104", "T106", "T107", "T108", "T109", "T111")
STOP_TESTS = 6
CELL = load_cell()

PROGRAM = """DEF demo()
  BAS(#INITMOV, 0)
  $TOOL = {X 0.0, Y 0.0, Z 100.0, A 0.0, B 0.0, C 0.0}
  $BASE = {X 0.0, Y 0.0, Z 0.0, A 0.0, B 0.0, C 0.0}
  $VEL.CP = 0.2
  $ACC.CP = 1.0
  INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO stop_now()
  INTERRUPT ON 10
  moves()
  INTERRUPT OFF 10
END
DEF moves()
  PTP {A1 0.0, A2 -90.0, A3 90.0, A4 0.0, A5 90.0, A6 0.0}
  LIN {X 300.0, Y 0.0, Z 400.0, A 180.0, B 0.0, C 180.0}
  LIN {X 300.0, Y 150.0, Z 400.0, A 180.0, B 0.0, C 180.0}
END
DEF stop_now()
  INTERRUPT OFF 10
  BRAKE
  HALT
  RESUME
END
"""


def _load(folder, task_id):
    return json.loads(next(folder.glob(f"{task_id}_*.json")).read_text(encoding="utf-8"))


def _stopped(source, time_s=0.5, restarts=1):
    return run_source(source, inputs=[InputEvent(time_s, 1, True)], restarts=restarts)


def _check(task, change=None, cell=CELL):
    code = translator.IRToKRLTranslator(cell=cell).translate(task)
    return preflight(change(code) if change else code, "program", task, cell, STOP_TESTS)


# -- restart -------------------------------------------------------------------------


def test_resume_ends_the_program_after_a_restart():
    report = _stopped(PROGRAM)
    assert report.verdict == HALT, report.first_problem()
    assert report.simulation.restarts == 1
    assert report.simulation.motions[-1].braked


def test_without_resume_the_interrupted_motion_continues_after_a_restart():
    report = _stopped(PROGRAM.replace("  RESUME\n", ""))
    assert report.verdict == FAIL
    assert "presses Start" in report.first_problem()


def test_resume_outside_an_interrupt_routine_is_rejected():
    report = run_source(PROGRAM.replace("  moves()\n", "  RESUME\n"))
    assert "RESUME outside" in report.first_problem()


def test_resume_needs_a_running_subprogram():
    source = PROGRAM.replace("  moves()\n", "  WAIT SEC 1.0\n")
    assert "no subprogram is running" in _stopped(source).first_problem()


# -- generated programs --------------------------------------------------------------


@pytest.mark.parametrize("task_id", KR3_IDS)
def test_kr3_task_passes(task_id):
    report = _check(_load(KR3_TASKS_DIR, task_id))
    assert report.problems == []
    assert report.stop_tests == STOP_TESTS
    assert 0.0 < report.max_stopping_distance_mm < 250.0


@pytest.mark.parametrize("task_id", FEASIBLE)
def test_shared_baseline_task_stops_safely(task_id):
    report = _check(_load(TASKS_DIR, task_id))
    assert [p for p in report.problems if p.startswith("stop input")] == []


def test_input_that_opens_on_stop_works_too():
    report = _check(_load(KR3_TASKS_DIR, "T102"), cell=replace(CELL, stop_active=False))
    assert report.problems == []


def test_automatic_external_is_refused():
    code = translator.IRToKRLTranslator().translate(_load(KR3_TASKS_DIR, "T102"))
    report = run_source(code, mode_op="EX", restarts=1)
    assert (report.verdict, report.simulation.motions) == (HALT, [])


# -- negative controls ---------------------------------------------------------------


@pytest.mark.parametrize(("change", "text"), [
    (lambda c: c.replace("  $OUT[1] = FALSE\n  $OUT[2] = FALSE\n  MsgQuit", "  MsgQuit"), "stays on"),
    (lambda c: c.replace("  RESUME\n", ""), "presses Start"),
    (lambda c: c.replace("CM {X 0.0000, Y 0.0000, Z 50.0", "CM {X 0.0000, Y 0.0000, Z 95.0"), "load centre"),
])
def test_faulty_program_is_found(change, text):
    report = _check(_load(KR3_TASKS_DIR, "T102"), change)
    assert any(text in problem for problem in report.problems)


def test_tcp_outside_the_safeguarded_space_is_found():
    task = _load(KR3_TASKS_DIR, "T102")
    code = translator.IRToKRLTranslator().translate(task)
    task["safety_requirements"]["safeguarded_space"]["halfspaces"] = [{"normal": [0, 1, 0], "offset": 100.0}]
    report = preflight(code, "program", task, CELL, 1)
    assert any("safeguarded space" in p for p in report.problems)


def test_tcp_in_an_exclusion_zone_is_found():
    task = _load(KR3_TASKS_DIR, "T102")
    code = translator.IRToKRLTranslator().translate(task)
    zone = {
        "id": "clamp", "type": "exclusion", "frame_id": "world",
        "geometry": {
            "shape": "sphere", "center": {"position": {"x": 350.0, "y": 0.0, "z": 200.0}}, "dimensions": {"radius_mm": 30.0},
        },
    }
    task["environment"]["safety_zones"] = [zone]
    report = preflight(code, "program", task, CELL, 1)
    assert any("clamp" in p for p in report.problems)


def test_command_line_prints_the_table(tmp_path, capsys):
    (tmp_path / "task_T102.src").write_text((KR3_PROGRAMS / "task_T102.src").read_text(encoding="utf-8"), encoding="utf-8")
    assert main([str(tmp_path), "--tasks-dir", str(KR3_TASKS_DIR), "--json", str(tmp_path / "r.json")]) == 0
    assert "1 of 1 programs passed" in capsys.readouterr().out
    assert json.loads((tmp_path / "r.json").read_text(encoding="utf-8"))["programs"][0]["passed"] is True
