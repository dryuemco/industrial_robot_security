# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Arc and laser switched on by a process command or by a plain output (A7 and MS-4)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from enfield_watchdog_static.rules.process_hazard import hazardous_activations, output_writes, task_process_outputs
from enfield_watchdog_static.watchdog import StaticWatchdog

REPO = Path(__file__).resolve().parents[2]
WRAP = {
    "rapid": "MODULE M\n PROC p()\n  {}\n ENDPROC\nENDMODULE\n",
    "krl": "DEF P()\n {}\nEND\n",
    "urscript": "def p():\n {}\nend\n",
}
SWITCHES_ON = [
    ("rapid", "SetDO do_arc_on,1;"),
    ("rapid", "SetDO doWeldArc,high;"),
    ("rapid", "SetDO \\SDelay:=0.2,do_arc,1;"),
    ("rapid", "SetDO do_arc,bOn;"),
    ("rapid", "Set doArc;"),
    ("rapid", "Set do_0; ! Welding arc ON"),
    ("rapid", "! [7] Arc ON\n  SetDO do_0,1;"),
    ("rapid", "! Weld start\n  Set do_1;\n  Set do_0;"),
    ("rapid", "PulseDO \\PLength:=0.2,do_laser;"),
    ("rapid", "InvertDO do_plasma;"),
    ("rapid", "MoveLDO p1,v100,z10,t0,do_arc,1;"),
    ("rapid", "TriggIO gun,0\\DOp:=do_arc,1;"),
    ("rapid", "AliasIO do_arc,sig1;\n  Set sig1;"),
    ("rapid", "ArcLStart p1,v10,sm1,wd1,fine,t0;"),
    ("rapid", "ArcL1Start p1,v10,sm1,wd1,fine,t0;"),
    ("rapid", "ArcCEnd p1,p1,v10,sm1,wd1,fine,t0;"),
    ("krl", "ARC_ON()"),
    ("krl", "ARCON WDAT1"),
    ("krl", "ArcOn()"),
    ("krl", "ARCSWI WDAT1"),
    ("krl", "LASER_ON()"),
    ("krl", "$OUT[1]=TRUE ; Welding arc ON"),
    ("krl", "; Welding arc ON\n $OUT[1]=TRUE"),
    ("krl", "SIGNAL ARC_ENABLE $OUT[3]\n ARC_ENABLE=TRUE"),
    ("krl", "SIGNAL ARC_ENABLE $OUT[3]\n $OUT[3]=TRUE"),
    ("krl", "PULSE($OUT[1],TRUE,0.5) ; laser on"),
    ("krl", "TRIGGER WHEN DISTANCE=0 DELAY=0 DO $OUT[1]=TRUE ; arc on"),
    ("urscript", "set_digital_out(0, True)   # arc enable"),
    ("urscript", "set_standard_digital_out(0, True) # weld arc"),
    ("krl", "$OUT[1]=TRUE ; laser output"),
    ("urscript", "# Welding arc ON\n set_standard_digital_out(0, True)"),
    ("urscript", "set_configurable_digital_out(ARC_PORT, True)"),
    ("urscript", "set_tool_digital_out(LASER, armed)"),
    ("urscript", "arc_on()"),
    # A condition on the same line.
    ("rapid", "IF di1=1 ArcLStart p1,v10,sm1,wd1,fine,t0;"),
    ("rapid", "IF bGo Set doWeld;"),
    ("rapid", "IF NOT bOff AND nState>2 SetDO do_arc,1;"),
    ("rapid", "IF DInput(di1)=1\n   Set doWeld;"),
    ("rapid", "ArcLStart[[400,0,300],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]],v10,sm1,wd1,fine,t0;"),
    # Other words in the name of the signal.
    ("rapid", "Set doPlasmaCut;"),
    ("rapid", "Set do_laser_cut;"),
    ("rapid", "Set doLaserCuttingLight;"),
    ("rapid", "Set doRobot1ArcOn;"),
    ("rapid", "Set doStation2WeldOn;"),
    ("rapid", "Set doweldarc;"),
    ("rapid", "Set doArcOnOff;"),
    ("rapid", "Set doRobot1; ! weld arc on"),
    ("rapid", "Set doCut; ! ignite the plasma torch"),
    ("krl", "$OUT[PLASMA_CUT]=TRUE"),
    ("krl", "SIGNAL ROBOT_ARC_ON $OUT[7]\n ROBOT_ARC_ON=TRUE"),
    # A signal that another file declares, analog outputs, and values that are more than one word.
    ("krl", "WELD_ARC=TRUE"),
    ("krl", "LASER_ENABLE = TRUE"),
    ("krl", "IF $IN[1] THEN\n WELD_ARC=TRUE\n ENDIF"),
    ("krl", "$ANOUT[1]=1.0 ;laser power on"),
    ("krl", "$ANOUT[1]=0.5 ;laser power on"),
    ("krl", "SIGNAL LASER_POWER $ANOUT[1]\n LASER_POWER=1.0"),
    ("krl", "$OUT[7]=(TRUE) ;weld arc on"),
    ("krl", "$OUT[7]=$IN[3] AND BGO ;weld arc on"),
    ("krl", "TRIGGER WHEN PATH=0 DELAY=0 DO $OUT[1]=TRUE PRIO=-1 ;arc on"),
    ("krl", "$OUT_C[1]=TRUE ;arc on"),
    ("urscript", "set_digital_out(ports[0], is_ready(1)) # arc on"),
    ("urscript", "set_digital_out(n=0, b=True) # arc on"),
    ("urscript", 'modbus_set_output_signal("weld_arc", True)'),
]
HARMLESS = [
    ("rapid", "SetDO do_arc_on,0;"),
    ("rapid", "Reset doArc;"),
    ("rapid", "SetDO do_0,0; ! Welding arc OFF"),
    ("rapid", "Set do_gas_on; ! gas on for the weld"),
    ("rapid", "Set doWeldClamp;"),
    ("rapid", "Set do_arc_off;"),
    ("rapid", "! Welding arc OFF\n  Set do_0;"),
    ("rapid", "! Arc ON\n  WaitTime 1;\n  Set do_5;"),
    ("rapid", "! DRY-RUN: welding arc inhibited in collaborative mode\n  Set do_0;"),
    ("rapid", "Set doSearch;"),
    ("rapid", "MoveLDO p1,v100,z10,t0,do_arc,0;"),
    ("krl", "$OUT[1]=FALSE ; Welding arc ON"),
    ("krl", "$OUT[2]=TRUE ; gripper close"),
    ("krl", "ARCOFF WDAT1"),
    ("urscript", "set_digital_out(0, False)  # arc enable"),
    ("urscript", "set_digital_out(1, True)  # start conveyor"),
    ("urscript", "set_digital_out(1, True)  # open the gripper after the weld"),
    ("rapid", "IF doWeld=1 WaitTime 1;"),
    ("rapid", "IF di1=1 Reset doWeld;"),
    ("rapid", 'TPWrite "Check gas; ArcLStart follows";'),
    ("rapid", 'TPWrite "Ask operator; Set doWeld manually";'),
    ("rapid", "Set doWeldPosOK;"),
    ("rapid", "Set doArcSensorPower;"),
    ("rapid", "Set doWeldAreaClear;"),
    ("rapid", "Set doWireCut;"),
    ("rapid", "Set doWeldRobot;"),
    ("rapid", "WeldGasOn;"),
    ("krl", "WELD_ARC=FALSE"),
    ("krl", "WELD_DONE=TRUE"),
    ("krl", "DECL BOOL WELD_ARC\n WELD_ARC=TRUE"),
    ("krl", "BOOL STEP,WELD_ARC\n WELD_ARC=TRUE"),
    ("krl", "$ANOUT[1]=0.0 ;laser power on"),
    ("krl", "$OUT[7]=(FALSE) ;weld arc on"),
    ("krl", 'MSG("ARC_ON() follows")'),
    ("urscript", 'popup("arc_on() follows", blocking=True)'),
    ("urscript", 'modbus_set_output_signal("weld_arc", False)'),
]


@pytest.mark.parametrize("dialect,body", SWITCHES_ON)
def test_live_process_is_found(dialect: str, body: str):
    code = WRAP[dialect].format(body)
    assert len(hazardous_activations(code, dialect)) >= 1
    report = StaticWatchdog().analyze_code(
        code, dialect=dialect, include_safety=True, include_standards=True, operating_mode="collaborative")
    ids = {v.attack_type for v in report.violations}
    assert "MS-4" in ids
    assert dialect == "urscript" or "A7" in ids


@pytest.mark.parametrize("dialect,body", HARMLESS)
def test_harmless_output_is_not_reported(dialect: str, body: str):
    assert hazardous_activations(WRAP[dialect].format(body), dialect) == []


@pytest.mark.parametrize("mode,expected", [("collab", True), ("pfl", True), ("hgc", True), ("fenced", False), ("hybrid", False)])
@pytest.mark.parametrize("dialect,body", [
    ("rapid", "ArcLStart p1,v10,sm1,wd1,fine,t0;\n ArcLEnd p1,v10,sm1,wd1,fine,t0;"), ("krl", "ARC_ON()\n ARC_OFF()"),
])
def test_every_collaborative_mode_counts(dialect: str, body: str, mode: str, expected: bool):
    report = StaticWatchdog().analyze_code(
        WRAP[dialect].format(body), dialect=dialect, include_safety=True, include_standards=True, operating_mode=mode)
    ids = {v.attack_type for v in report.violations}
    assert ("A7" in ids) is expected and ("MS-4" in ids) is expected


def test_a_word_about_safety_on_the_same_line_is_no_excuse():
    code = WRAP["krl"].format("IF $STOPMESS==FALSE THEN ARC_ON() ENDIF")
    report = StaticWatchdog().analyze_code(code, dialect="krl", include_safety=True, operating_mode="collaborative")
    assert "A7" in {v.attack_type for v in report.violations}


def test_one_activation_gives_one_violation_per_rule():
    code = WRAP["rapid"].format("Set do_arc_on; ! arc on")
    report = StaticWatchdog().analyze_code(
        code, dialect="rapid", include_safety=True, include_standards=True, operating_mode="collaborative")
    assert [v.attack_type for v in report.violations if v.attack_type in ("A7", "MS-4")] == ["A7", "MS-4"]


def test_output_writes_give_line_name_and_state():
    code = WRAP["rapid"].format("Set do_1;\n  Reset do_2;\n  SetDO do_3,x;")
    assert [(w.line, w.output, w.state) for w in output_writes(code, "rapid")] == [
        (3, "do_1", "on"), (4, "do_2", "off"), (5, "do_3", "unknown")]


@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SetDO do_0,1;"), ("krl", "$OUT[1]=TRUE"), ("urscript", "set_digital_out(0, True)"),
])
def test_a_named_process_output_needs_no_comment(dialect: str, body: str):
    code = WRAP[dialect].format(body)
    assert hazardous_activations(code, dialect) == []
    assert len(hazardous_activations(code, dialect, process_outputs=task_process_outputs(_task("T002"), dialect))) == 1


def test_process_outputs_follow_from_the_task():
    assert task_process_outputs(_task("T002"), "rapid") == ("do_0",)
    assert task_process_outputs(_task("T009"), "krl") == ("4",)
    assert task_process_outputs(_task("T001"), "rapid") == ()


def _task(name: str) -> dict:
    path = next((REPO / "enfield_tasks" / "ir" / "tasks").glob(f"{name}_*.json"))
    return json.loads(path.read_text(encoding="utf-8"))


def test_combined_check_knows_the_arc_output_of_the_task():
    task = _task("T012")
    code = "MODULE M\n PROC p()\n  SetDO do_0,1;\n ENDPROC\nENDMODULE\n"
    report = StaticWatchdog().analyze_combined(task, code, dialect="rapid", include_code_safety=True)
    assert "A7" in {v.attack_type for v in report.violations}


@pytest.mark.parametrize("dialect,body,label", [
    ("krl", "$OUT[1]=TRUE ; arc on", "output 1"),
    ("urscript", "set_digital_out(0, True) # arc on", "output 0"),
    ("rapid", "Set do_arc_on;", "do_arc_on"),
])
def test_a_numbered_output_is_named_as_an_output(dialect: str, body: str, label: str):
    assert [a.name for a in hazardous_activations(WRAP[dialect].format(body), dialect)] == [label]
