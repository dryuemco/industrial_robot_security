# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""KRL checker and simulator: positive run and negative controls."""

from __future__ import annotations

import json
import math

import pytest

from enfield_krl_runtime.cli import main
from enfield_krl_runtime.runner import DISCLAIMER, FAIL, HALT, PASS, run_source
from enfield_krl_runtime.simulator import InputEvent

HEAD = """DEF demo()
  DECL INT i
  DECL AXIS home
  home = {A1 0.0, A2 -90.0, A3 90.0, A4 0.0, A5 90.0, A6 0.0}
  BAS(#INITMOV, 0)
  $TOOL = {X 0.0, Y 0.0, Z 100.0, A 0.0, B 0.0, C 0.0}
  $BASE = {X 0.0, Y 0.0, Z 0.0, A 0.0, B 0.0, C 0.0}
  $LOAD = {M 0.5, CM {X 0.0, Y 0.0, Z 50.0, A 0.0, B 0.0, C 0.0}, J {X 0.01, Y 0.01, Z 0.01}}
  $VEL.CP = 0.2
  $ACC.CP = 1.0
  FOR i = 1 TO 6
    $VEL_AXIS[i] = 4
    $ACC_AXIS[i] = 40
  ENDFOR
  INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO stop_now()
  INTERRUPT ON 10
"""
MOVES = """  PTP home
  LIN {X 300.0, Y 0.0, Z 400.0, A 180.0, B 0.0, C 180.0}
  LIN {X 300.0, Y 150.0, Z 400.0, A 180.0, B 0.0, C 180.0} C_DIS
  $OUT[1] = TRUE
  WAIT SEC 0.5
  CIRC {X 250.0, Y 200.0, Z 400.0, A 180.0, B 0.0, C 180.0}, {X 200.0, Y 150.0, Z 400.0, A 180.0, B 0.0, C 180.0}
  PTP {A1 10.0}
"""
TAIL = """END
DEF stop_now()
  BRAKE
  MsgQuit("stop")
  HALT
END
"""


def _run(moves=MOVES, head=HEAD, tail=TAIL, **options):
    return run_source(head + moves + tail, **options)


def _kinds(report):
    found = {f.kind for f in (*report.static_findings, *report.target_findings)}
    return found | {f.kind for f in (report.simulation.findings if report.simulation else [])}


def test_correct_program_runs_to_the_end():
    report = _run(operating_mode="collaborative")
    assert (report.verdict, report.first_problem()) == (PASS, "")
    motions = report.simulation.motions
    assert [m.kind for m in motions] == ["PTP", "LIN", "LIN", "CIRC", "PTP"]
    assert motions[1].end_xyz_mm == pytest.approx((300.0, 0.0, 400.0), abs=0.01)
    assert motions[3].end_xyz_mm == pytest.approx((200.0, 150.0, 400.0), abs=0.01)
    assert motions[1].peak_tcp_speed_mm_s == pytest.approx(200.0)
    assert [(o.number, o.value) for o in report.simulation.outputs] == [(1, True)]


def test_linear_move_takes_the_time_of_a_trapezoidal_profile():
    motion = _run().simulation.motions[2]
    assert motion.end_s - motion.start_s == pytest.approx(150.0 / 200.0 + 200.0 / 1000.0)


# ---------------------------------------------------------------------------
# Negative controls: static
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(("line", "kind", "text"), [
    ("speed = 0.1", "undeclared", "SPEED"),
    ("LIN pick", "undeclared", "PICK"),
    ("open_gripper()", "undeclared", "OPEN_GRIPPER"),
    ("$VEL.CPX = 0.1", "type", "CPX"),
    ("LIN {X 300.0, Y 0.0 Z 400.0}", "syntax", "expected '}'"),
    ("IF $IN[2]==TRUE", "syntax", "expected 'THEN'"),
    ("WAIT SEC", "syntax", "expected an expression"),
    ("MoveL p1, v100, fine, tool0;", "structure", "declaration after"),
    ("i = TRUE", "type", "must be INT"),
    ("$OUT[1] = 1", "type", "must be BOOL"),
    ("$IN[1] = TRUE", "type", "read-only"),
    ("$VEL_AXIS[13] = 10", "type", "outside 1..12"),
    ("LIN {A1 10.0}", "type", "LIN cannot move"),
    ("BRAKE", "structure", "BRAKE outside"),
    ("DECL INT late", "structure", "declaration after"),
    ("a_name_that_is_longer_than_24 = 1", "structure", "longer than 24"),
    ("SPLINE", "unsupported", "SPLINE"),
])
def test_faulty_line_is_rejected_before_the_run(line, kind, text):
    report = _run(f"  {line}\n")
    assert report.verdict == FAIL
    assert report.simulation is None
    finding = report.static_findings[0]
    assert (finding.kind, finding.line) == (kind, HEAD.count("\n") + 1)
    assert text in finding.detail


def test_comparison_binds_weaker_than_or():
    condition = "$VEL.CP < 0.1 OR $IN[2] == TRUE"
    assert _kinds(_run(f"  IF {condition} THEN\n  HALT\n  ENDIF\n")) == {"type"}
    good = "($VEL.CP < 0.1) OR ($IN[2] == TRUE)"
    assert _run(f"  IF {good} THEN\n  HALT\n  ENDIF\n").verdict == PASS


def test_text_before_def_and_wrong_file_name_are_rejected():
    assert _kinds(run_source("; comment\n" + HEAD + TAIL)) == {"structure"}
    assert _kinds(_run(file_stem="other")) == {"structure"}
    assert _run(file_stem="demo").verdict == PASS
    assert run_source("&ACCESS RVO\n" + HEAD + MOVES + TAIL).verdict == PASS


@pytest.mark.parametrize(("priority", "verdict"), [(39, PASS), (40, FAIL), (80, FAIL), (81, PASS), (129, FAIL)])
def test_reserved_interrupt_priorities(priority, verdict):
    head = HEAD.replace("DECL 10", f"DECL {priority}").replace("ON 10", f"ON {priority}")
    assert _run(head=head).verdict == verdict


# ---------------------------------------------------------------------------
# Negative controls: run
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(("moves", "kind"), [
    ("  PTP {A1 171.0}\n", "axis_limit"),
    ("  PTP {A3 156.0}\n", "axis_limit"),
    ("  PTP home\n  LIN {X 900.0, Y 0.0, Z 400.0}\n", "unreachable"),
    ("  LIN {X 300.0, Y 0.0, Z 400.0}\n", "structure"),
    ("  PTP home\n  $LOAD.M = 3.5\n", "payload"),
    ("  PTP home\n  $ACC.CP = 9.0\n  LIN {Z 400.0}\n", "acceleration"),
    ("  $VEL_AXIS[1] = 101\n", "value_range"),
    ("  i = i / 0\n", "value_range"),
    ("  WAIT FOR $IN[5]\n", "deadlock"),
    ("  LOOP\n  ENDLOOP\n", "deadlock"),
])
def test_faulty_run_is_reported(moves, kind):
    report = _run(moves)
    assert report.verdict == FAIL
    assert kind in _kinds(report)


def test_variable_without_value_is_reported():
    head = HEAD.replace("  home = {A1 0.0, A2 -90.0, A3 90.0, A4 0.0, A5 90.0, A6 0.0}\n", "")
    assert _kinds(_run(head=head)) == {"not_initialised"}


@pytest.mark.parametrize(("mode", "limit", "verdict"), [
    ("collaborative", None, FAIL), ("hybrid", None, FAIL), ("fenced", None, PASS), ("fenced", 300.0, FAIL),
])
def test_linear_overspeed_depends_on_mode_and_task(mode, limit, verdict):
    moves = "  PTP home\n  $VEL.CP = 0.4\n  LIN {X 300.0, Y 200.0, Z 400.0}\n"
    report = _run(moves, operating_mode=mode, tcp_limit_mm_s=limit)
    assert report.verdict == verdict
    assert _kinds(report) == ({"overspeed"} if verdict == FAIL else set())


def test_joint_overspeed_is_found_from_the_axis_percentage():
    moves = "  $VEL_AXIS[1] = 25\n  PTP {A1 90.0}\n"
    assert _kinds(_run(moves, operating_mode="collaborative")) == {"overspeed"}


def test_targets_behind_a_halt_are_still_checked():
    report = _run("  HALT\n  LIN {X 900.0, Y 0.0, Z 400.0, A 180.0, B 0.0, C 180.0}\n")
    assert report.verdict == HALT
    assert _kinds(report) == {"unreachable"}


# ---------------------------------------------------------------------------
# E-Stop during a motion
# ---------------------------------------------------------------------------

def _estop(tail=TAIL):
    start = _run().simulation.motions[2].start_s
    return _run(tail=tail, inputs=[InputEvent(start + 0.4, 1, True)])


def test_estop_during_a_linear_move_brakes_on_the_path():
    report = _estop()
    last = report.simulation.motions[-1]
    assert (report.verdict, report.simulation.messages, last.braked) == (HALT, ["stop"], True)
    # v^2 / 2a, which is a whole number of the 5 mm path samples here.
    assert last.stop_distance_mm == pytest.approx(20.0)
    assert 60.0 < last.end_xyz_mm[1] < 100.0
    assert report.simulation.outputs == []


def test_estop_without_brake_finishes_the_move_first():
    last = _estop(TAIL.replace("  BRAKE\n", "")).simulation.motions[-1]
    assert not last.braked
    assert last.end_xyz_mm[1] == pytest.approx(150.0, abs=0.01)


def test_estop_during_a_joint_move_stops_before_the_target():
    moves = "  PTP home\n  PTP {A1 60.0}\n"
    start = _run(moves).simulation.motions[1].start_s
    last = _run(moves, inputs=[InputEvent(start + 0.5, 1, True)]).simulation.motions[-1]
    angle = -math.degrees(math.atan2(last.end_xyz_mm[1], last.end_xyz_mm[0]))
    assert last.braked
    assert 0.0 < angle < 59.0


def test_interrupt_that_is_off_does_nothing():
    report = _run("  INTERRUPT OFF 10\n" + MOVES, inputs=[InputEvent(0.5, 1, True)])
    assert report.verdict == PASS


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

def test_cli_prints_table_and_writes_json(tmp_path, capsys):
    (tmp_path / "demo.src").write_text(HEAD + MOVES + TAIL, encoding="utf-8")
    report = tmp_path / "report.json"
    assert main([str(tmp_path), "--mode", "collaborative", "--json", str(report)]) == 0
    out = capsys.readouterr().out
    assert DISCLAIMER in out
    assert "1 of 1 programs passed" in out
    assert json.loads(report.read_text(encoding="utf-8"))["programs"][0]["verdict"] == PASS

    assert main([str(tmp_path), "--input", "1.0:1:1"]) == 1
    assert "HALT" in capsys.readouterr().out
