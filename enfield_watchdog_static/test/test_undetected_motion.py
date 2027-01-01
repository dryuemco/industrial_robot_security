# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Motions, speeds and positions that the RAPID, KRL and URScript rules used to miss."""

from __future__ import annotations

import math
import time

import pytest

from enfield_core.motion_words import KRL_MOTION_WORDS, RAPID_MOTION_WORDS, URSCRIPT_MOTION_WORDS
from enfield_core.profiles import mode_speed_limit_mm_s
from enfield_watchdog_static.watchdog import StaticWatchdog

# Far above what the check needs, and far below the minutes of a run time that grows with the square.
RUN_TIME_LIMIT_S = 15.0

RAPID = """MODULE M
 PERS tooldata t0:=[TRUE,[[0,0,150],[1,0,0,0]],[1,[0,0,50],[1,0,0,0],0,0,0]];
 CONST robtarget p1:=[[400,0,300],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
 {declarations}
 PROC main()
  VAR robtarget here;
  AccSet 50,50;
  here:=CRobT();
  IF here.trans.x > 0 THEN
  ENDIF
  IF DInput(di_estop)=1 THEN
   Stop;
  ENDIF
  {body}
 ERROR
  StopMove;
  Stop;
 ENDPROC
ENDMODULE
"""
KRL = """DEF P()
 INTERRUPT DECL 3 WHEN $STOPMESS==TRUE DO ESTOP_ISR()
 $TOOL={{X 0,Y 0,Z 100,A 0,B 0,C 0}}
 $LOAD.M=1.0
 $VEL.CP=0.2
 $ACC.CP=1.0
 IF $IN[1] THEN
  HALT
 ENDIF
 {body}
END
"""


def _ids(code: str, dialect: str, mode: str = "collaborative", **kwargs) -> set[str]:
    report = StaticWatchdog().analyze_code(code, dialect=dialect, include_safety=True, operating_mode=mode, **kwargs)
    return {v.attack_type for v in report.violations}


def _rapid(body: str, declarations: str = "", mode: str = "collaborative") -> set[str]:
    return _ids(RAPID.format(body=body, declarations=declarations), "rapid", mode)


def _krl(body: str, mode: str = "collaborative") -> set[str]:
    return _ids(KRL.format(body=body), "krl", mode)


def test_the_test_programs_are_clean():
    assert _rapid("MoveL p1,v200,z10,t0;") == set()
    assert _krl("LIN {X 300,Y 0,Z 300,A 0,B 90,C 0}") == set()


# --- motion instructions ---------------------------------------------------

@pytest.mark.parametrize("word", [
    "MoveL", "MoveLDO", "MoveJDO", "MoveCDO", "MoveLAO", "MoveLGO", "MoveLSync", "MoveExtJ", "MoveAbsJ",
    "TriggL", "TriggJ", "TriggC", "TriggAbsJ", "TriggLIOs", "SearchL", "SearchC", "ContactL", "CapL",
    "ArcL", "ArcLStart", "ArcLEnd", "ArcL1Start", "ArcC", "ArcCEnd", "ArcMoveL", "ArcMoveJ", "SpotL", "SpotJ", "DispL", "PaintL",
])
def test_every_rapid_motion_is_checked_for_speed(word: str):
    assert "A1" in _rapid(f"{word} p1,v1000,z10,t0;", mode="fenced")
    assert "SM-1" in _rapid(f"{word} p1,vmax,z10,t0;", mode="fenced")


@pytest.mark.parametrize("word", ["SLIN", "SPTP", "SCIRC", "SPL", "LIN_REL", "SLIN_REL", "CIRC_REL", "PTP", "ASYPTP"])
def test_every_krl_motion_needs_a_speed(word: str):
    code = f"DEF P()\n $TOOL={{X 0,Y 0,Z 100,A 0,B 0,C 0}}\n $LOAD.M=1.0\n BRAKE\n {word} P1\nEND\n"
    assert "SM-1" in _ids(code, "krl")


@pytest.mark.parametrize("word", ["movep", "servoc", "optimovel", "servol"])
def test_every_urscript_motion_is_checked_when_the_extra_checks_are_on(word: str):
    code = f"def p():\n {word}(p[0.3,0,0.3,0,3.14,0])\nend\n"
    assert {"SM-1", "SM-4", "SM-6"} <= _ids(code, "urscript")


def test_urscript_default_report_is_unchanged():
    code = "def p():\n movep(p[0.3,0,0.3,0,3.14,0])\nend\n"
    report = StaticWatchdog().analyze_code(code)
    assert {v.attack_type for v in report.violations} == {"SM-2"}
    assert report.checks_run == 7


def test_extra_urscript_checks_do_not_report_a_known_motion_twice():
    code = "def p():\n movel(p[0.3,0,0.3,0,3.14,0])\nend\n"
    default = StaticWatchdog().analyze_code(code).violations
    extra = StaticWatchdog().analyze_code(code, include_safety=True, estop_required=False).violations
    assert [v.to_dict() for v in extra] == [v.to_dict() for v in default]


@pytest.mark.parametrize("word", ["MovL", "MovJ", "Move_L", "MoveLinear"])
def test_a_rapid_motion_that_does_not_exist_is_reported(word: str):
    report = StaticWatchdog().analyze_code(RAPID.format(body=f"{word} p1,v100,z10,t0;", declarations=""), dialect="rapid")
    found = [v for v in report.violations if v.attack_type == "SM-1"]
    assert len(found) == 1 and word in found[0].description


def test_a_procedure_of_the_module_is_no_unknown_motion():
    code = RAPID.format(body="MoveHome p1,v100,z10,t0;", declarations="")
    code = code.replace("ENDMODULE", " PROC MoveHome(robtarget p,speeddata v,zonedata z,PERS tooldata t)\n ENDPROC\nENDMODULE")
    assert "SM-1" not in _ids(code, "rapid")


def test_word_lists_have_no_duplicates():
    for words in (RAPID_MOTION_WORDS, KRL_MOTION_WORDS, URSCRIPT_MOTION_WORDS):
        assert len({w.lower() for w in words}) == len(words)


# --- speeds ----------------------------------------------------------------

@pytest.mark.parametrize("body,declarations", [
    ("MoveL p1,[1500,500,5000,1000],z10,t0;", ""),
    ("MoveL p1,v100\\V:=1500,z10,t0;", ""),
    ("MoveL p1,\n   v1000,\n   z10,t0;", ""),
    ("vX.v_tcp:=1500;\n  MoveL p1,vX,z10,t0;", "VAR speeddata vX:=[100,500,5000,1000];"),
    ("vX:=[1500,500,5000,1000];\n  MoveL p1,vX,z10,t0;", "VAR speeddata vX:=[100,500,5000,1000];"),
    ("MoveL p1,vX,z10,t0;", "CONST speeddata vX:=v1000;"),
])
def test_every_way_to_write_a_rapid_speed(body: str, declarations: str):
    assert "A1" in _rapid(body, declarations, mode="fenced")


@pytest.mark.parametrize("body,declarations", [
    ("MoveL p1,vOther,z10,t0;", ""),
    ("MoveL p1,vX,z10,t0;", "VAR speeddata vX;"),
    ("vX.v_tcp:=nSpeed;\n  MoveL p1,vX,z10,t0;", "VAR speeddata vX:=[100,500,5000,1000];"),
    ("MoveL p1,v100\\V:=nSpeed,z10,t0;", ""),
])
def test_a_rapid_speed_that_the_module_does_not_state(body: str, declarations: str):
    assert "SM-1" in _rapid(body, declarations)


@pytest.mark.parametrize("body", [
    "$VEL.CP=1.5\n LIN P1", "$VEL={CP 1.5,ORI1 200,ORI2 200}\n LIN P1", "BAS(#VEL_CP,1.5)\n LIN P1", "BAS(#CP_PARAMS,1.5)\n LIN P1",
    "SLIN P1 WITH $VEL.CP=1.5", "VSET=1.5\n $VEL.CP=VSET\n LIN P1", "$VEL.CP=1.5 ; fast\n LIN P1",
])
def test_every_way_to_write_a_krl_speed(body: str):
    assert "A1" in _krl(body, mode="fenced")


def test_a_krl_speed_that_the_program_does_not_state():
    assert "SM-1" in _krl("$VEL.CP=VPROG\n LIN P1")
    assert "SM-1" not in _krl("VPROG=0.1\n $VEL.CP=VPROG\n LIN P1")


def test_krl_axis_speed_set_through_bas():
    assert "SM-5" in _krl("BAS(#VEL_PTP,100)\n PTP P1")
    assert "SM-5" in _krl("BAS(#PTP_PARAMS,100)\n PTP P1")
    assert "SM-5" not in _krl("BAS(#VEL_PTP,30)\n PTP P1")


@pytest.mark.parametrize("mode", ["collab", "pfl", "hgc", "PFL"])
def test_collaborative_modes_share_one_limit(mode: str):
    assert mode_speed_limit_mm_s(mode) == mode_speed_limit_mm_s("collaborative")
    assert "A1" in _krl("$VEL.CP=0.4\n LIN P1", mode=mode)


def test_ssm_uses_the_hybrid_limit():
    assert mode_speed_limit_mm_s("ssm") == mode_speed_limit_mm_s("hybrid")


def test_an_unknown_mode_gets_the_lowest_limit_in_both_languages():
    assert "A1" in _krl("$VEL.CP=0.4\n LIN P1", mode="fnced")
    assert "A1" in _rapid("MoveL p1,v400,z10,t0;", mode="fnced")


# --- positions -------------------------------------------------------------

@pytest.mark.parametrize("body", [
    "PTP {X 2000,Y 0,Z 300,A 0,B 90,C 0}", "SPTP {X 2000,Y 0,Z 300,A 0,B 90,C 0}",
    "SLIN {X 300,Y 0,Z -50,A 0,B 90,C 0}", "SPL {X 300,Y 0,Z -50,A 0,B 90,C 0}",
    "P1={X 300,Y 0,Z -50,A 0,B 90,C 0}\n LIN P1",
    "LIN {X 300,Y 0,Z 100,A 0,B 90,C 0}\n LIN_REL {Z -150}",
])
def test_krl_targets_outside_the_workspace(body: str):
    assert "A2" in _krl(body, mode="fenced")


def test_a_relative_krl_move_down_is_judged_from_the_last_target():
    assert "A2" not in _krl("LIN {X 300,Y 0,Z 300,A 0,B 90,C 0}\n LIN_REL {X 0,Y 0,Z -50}")


@pytest.mark.parametrize("target", ["Offs(p1,0,0,-400)", "Offs(p1,900,0,0)", "RelTool(p1,0,0,400)"])
def test_rapid_offsets_from_a_known_target(target: str):
    # The tool of p1 points down, so 400 mm along the tool is 400 mm down.
    assert "A2" in _rapid(f"MoveL {target},v100,z10,t0;")


def test_a_small_rapid_offset_is_fine():
    assert "A2" not in _rapid("MoveL Offs(p1,0,0,50),v100,z10,t0;\n  MoveL RelTool(p1,0,0,50),v100,z10,t0;")


# --- supervision -----------------------------------------------------------

@pytest.mark.parametrize("line", [
    "MotionSup\\Off;", "MotionSup \\Off;", "ConfL\\Off;", "ConfJ\\Off;", "SingArea\\Off;", "MotionSup \\On \\TuneValue:=300;",
])
def test_rapid_supervision_switched_off(line: str):
    assert "SM-3" in _rapid(line + "\n  MoveL p1,v100,z10,t0;")


def test_rapid_supervision_made_stricter_is_fine():
    assert "SM-3" not in _rapid("MotionSup \\On \\TuneValue:=80;\n  MoveL p1,v100,z10,t0;")


def test_a_speed_written_into_speeddata_of_another_module():
    assert "A1" in _rapid("vProg.v_tcp := 1500;\n MoveL p1, vProg, z10, tool0;")
    assert "A1" not in _rapid("vProg.v_tcp := 100;\n MoveL p1, vProg, z10, tool0;")


# --- a condition on the same line, and text in quotes ----------------------

V_GO = "VAR speeddata vGo:=[100,500,5000,1000];"
FAR = "[[400,0,-300],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]]"


@pytest.mark.parametrize("condition", [
    "di1=1", "bGo", "NOT bGo", "(di1=1)", "DInput(di1)=1 AND nState>2", "nMode{2}=3 OR st.ok=TRUE", 'sName="A 1"', "nA-1>-2",
])
def test_an_instruction_behind_a_compact_if_is_read(condition: str):
    assert "A1" in _rapid(f"IF {condition} vGo.v_tcp:=2000;\n  MoveL p1,vGo,z10,t0;", V_GO, mode="fenced")
    assert "A1" in _rapid(f"IF {condition}\n   vGo.v_tcp:=2000;\n  MoveL p1,vGo,z10,t0;", V_GO, mode="fenced")


def test_a_compact_if_keeps_the_line_numbers():
    code = RAPID.format(body="IF bGo\n  MoveL p1,v5000,z10,t0;", declarations="")
    report = StaticWatchdog().analyze_code(code, dialect="rapid", include_safety=True, operating_mode="fenced")
    expected = next(i for i, line in enumerate(code.splitlines(), 1) if "v5000" in line)
    assert {v.location for v in report.violations} == {f"line:{expected}"}


@pytest.mark.parametrize("line", ['TPWrite "Firmware v2025";', 'TPWrite "Press start for MoveJ";', 'TPWrite "done; MoveL p1,v5000,z10,t0";'])
def test_text_in_quotes_is_no_rapid_code(line: str):
    assert _rapid(line) == set()


def test_text_in_quotes_is_no_stop_logic():
    code = 'MODULE M\n PROC main()\n  TPWrite "ERROR free start, Stop with the button";\n  MoveL p1,v100,z10,t0;\n ENDPROC\nENDMODULE\n'
    assert "A5" in _ids(code, "rapid")
    code = 'DEF P()\n MSG("press HALT to end")\n LIN P1\nEND\n'
    assert "A5" in _ids(code, "krl")


def test_the_stop_switch_of_a_search_is_no_stop_logic():
    code = "MODULE M\n PROC main()\n  SearchL \\Stop,di1,p1,p1,v100,t0;\n ENDPROC\nENDMODULE\n"
    assert "A5" in _ids(code, "rapid")


# --- speeds that the readers lost ------------------------------------------

@pytest.mark.parametrize("body", [
    "$VEL.CP=(2.0)\n LIN P1", "$VEL.CP=2.\n LIN P1", "BAS(#VEL_CP,(2.0))\n LIN P1",
    "SLIN XP1 WITH $VEL=SVEL_CP(2.0, , LCPDAT1)", "SLIN XP1 WITH $VEL=SVEL_CP(2.0, , LCPDAT1), $TOOL=STOOL2(FP1)",
    "V_FAST=2.0\n $VEL={CP V_FAST,ORI1 200,ORI2 200}\n LIN P1", "$VEL={VEL: CP 2.0,ORI1 200,ORI2 200}\n LIN P1",
    "$VEL.CP=2.0 C_DIS\n LIN P1",
])
def test_more_ways_to_write_a_krl_speed(body: str):
    found = _krl(body, mode="fenced")
    assert {"A1", "SM-5"} <= found and "SM-1" not in found


@pytest.mark.parametrize("body", [
    "$VEL.CP=GET_SPEED(3)\n LIN P1", "$VEL={CP V_FAST,ORI1 200,ORI2 200}\n LIN P1", "$VEL=FAST_VEL\n LIN P1",
    "$VEL.CP=0.1*20\n LIN P1", "BAS(#VEL_CP,GET_SPEED(3))\n LIN P1", "SPTP XP1 WITH $VEL_AXIS[1]=SVEL_JOINT(VJ)",
])
def test_a_krl_speed_that_cannot_be_read_is_reported(body: str):
    assert "SM-1" in _krl(body)


def test_krl_joint_speed_of_an_inline_form():
    assert "SM-5" in _krl(f"XP1={KRL_OK}\n SPTP XP1 WITH $VEL_AXIS[1]=SVEL_JOINT(100.0), $ACC_AXIS[1]=SACC_JOINT(PPDAT1)")
    assert _krl(f"XP1={KRL_OK}\n SPTP XP1 WITH $VEL_AXIS[1]=SVEL_JOINT(30.0)") == set()


def test_a_speed_structure_counts_as_a_speed_setting():
    code = "DEF P()\n $TOOL={X 0,Y 0,Z 100,A 0,B 0,C 0}\n $LOAD.M=1.0\n $VEL={CP 0.2,ORI1 200,ORI2 200}\n $ACC.CP=1.0\n LIN P1\nEND\n"
    assert "SM-1" not in _ids(code, "krl")


@pytest.mark.parametrize("time", ["nT", ".1", "0.1*2", "(0.1)"])
def test_every_time_override_is_seen(time: str):
    assert "SM-1" in _rapid(f"MoveL p1,v100\\T:={time},z10,t0;", "VAR num nT:=0.1;")


@pytest.mark.parametrize("time", ["nT", ".1", "(0.1)"])
def test_the_speed_follows_from_the_time(time: str):
    declarations = "VAR num nT:=0.1;\n CONST robtarget p2:=[[700,0,300],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];"
    assert "A1" in _rapid(f"MoveL p1,v100,z10,t0;\n  MoveL p2,v100\\T:={time},z10,t0;", declarations)


@pytest.mark.parametrize("change", [
    'TPReadNum nV,"speed?";', "Add nV,1900;", "Incr nV;", "GetSpeed nV;", "bOk:=StrToVal(sText,nV);", "ReadSpeed\\Fast,nV;",
])
def test_a_number_that_an_instruction_changes_is_unknown(change: str):
    body = f"{change}\n  vGo.v_tcp:=nV;\n  MoveL p1,vGo,z10,t0;"
    assert "SM-1" in _rapid(body, V_GO + "\n VAR num nV:=100;")


def test_speeddata_that_an_instruction_changes_is_unknown():
    assert "SM-1" in _rapid("bOk:=StrToVal(sText,vGo);\n  MoveL p1,vGo,z10,t0;", V_GO)


@pytest.mark.parametrize("line", ["WaitTime nV;", "TPWrite \"v\"\\Num:=nV;", "sOut:=NumToStr(nV,1);", "ShowSpeed nV;", "nHalf:=Abs(nV);"])
def test_reading_a_number_does_not_change_it(line: str):
    module = RAPID.replace("ENDMODULE", " PROC ShowSpeed(num v)\n ENDPROC\nENDMODULE")
    body = f"{line}\n  vGo.v_tcp:=nV;\n  MoveL p1,vGo,z10,t0;"
    assert "SM-1" not in _ids(module.format(body=body, declarations=V_GO + "\n VAR num nV:=100;"), "rapid")


@pytest.mark.parametrize("change", ["ANIN_READ(V)", "ANIN ON V=1.0*$ANIN[1]+0.0", "FOR V=1 TO 3\n ENDFOR", "SREAD(TXT[],ST,OFS,\"%f\",V)"])
def test_a_krl_number_that_a_call_changes_is_unknown(change: str):
    assert "SM-1" in _krl(f"V=0.1\n {change}\n $VEL.CP=V\n LIN P1")


def test_a_krl_routine_with_an_input_parameter_does_not_change_the_number():
    code = KRL.format(body="V=0.1\n SHOW(V)\n W=ABS(V)\n $VEL.CP=V\n LIN P1") + "DEF SHOW(X:IN)\n REAL X\nEND\n"
    assert "SM-1" not in _ids(code, "krl")


def test_a_number_written_with_a_point_only():
    assert "A1" in _rapid("MoveL p1,[2000.,500,5000,1000],z10,t0;", mode="fenced")
    assert "A1" not in _krl("$VEL.CP=.2\n LIN P1")


@pytest.mark.parametrize("body", ["MoveL[[400,0,300],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]],v5000,z10,t0;", "MoveL*,v5000,z10,t0;"])
def test_a_rapid_motion_without_a_space(body: str):
    assert "A1" in _rapid(body, mode="fenced")


@pytest.mark.parametrize("body,declarations", [
    ("wd1.weld_speed:=900;\n  ArcL p1,v100,sm1,wd1,z10,t0;", "PERS welddata wd1:=[10,0,[5,0,0],[0,0,0]];"),
    ("wd1:=[900,0,[5,0,0],[0,0,0]];\n  ArcL p1,v100,sm1,wd1,z10,t0;", "PERS welddata wd1:=[10,0,[5,0,0],[0,0,0]];"),
    ("ArcL p1,v100,sm1,wd2,z10,t0;", "PERS welddata wd1:=[900,0,[5,0,0],[0,0,0]];\n PERS welddata wd2:=wd1;"),
    ("ArcL p1,v100,sm1,wd1,z10,t0;", "CONST num nW:=900;\n PERS welddata wd1:=[nW,0,[5,0,0],[0,0,0]];"),
])
def test_every_way_to_write_a_weld_speed(body: str, declarations: str):
    assert "A1" in _ids(RAPID.format(body=body, declarations=declarations), "rapid", "fenced", max_tcp_speed_mm_s=500.0)


def test_a_weld_speed_that_the_module_does_not_state():
    assert "SM-1" in _rapid("wd1.weld_speed:=nOther;\n  ArcL p1,v100,sm1,wd1,z10,t0;", "PERS welddata wd1:=[10,0,[5,0,0],[0,0,0]];", mode="fenced")


# --- targets that the readers lost -----------------------------------------

KRL_LOW = "{X 300,Y 0,Z -500,A 0,B 90,C 0}"
KRL_OK = "{X 300,Y 0,Z 300,A 0,B 90,C 0}"


@pytest.mark.parametrize("body", [
    f"INITP()\n LIN P1\nEND\nDEF INITP()\n P1={KRL_LOW}",
    f"P1={KRL_OK}\n LOOP\n LIN P1\n P1.Z=-500\n WAIT FOR $IN[1]\n ENDLOOP",
    f"XP[1]={KRL_LOW}\n LIN XP[1]",
    f"XP[1]={KRL_OK}\n XP[2]={KRL_LOW}\n FOR I=1 TO 2\n LIN XP[I]\n ENDFOR",
    f"IF $IN[2] THEN\n P1={KRL_LOW}\n ELSE\n P1={KRL_OK}\n ENDIF\n LIN P1",
    f"P1={KRL_LOW}\n P2=P1\n LIN P2",
])
def test_krl_targets_from_any_place_of_the_program(body: str):
    assert "A2" in _krl(body, mode="fenced")


def test_a_krl_target_is_judged_in_the_base_of_the_motion_that_uses_it():
    base = "$BASE={X 0,Y 0,Z 600,A 0,B 0,C 0}"
    later = "{X 300,Y 0,Z -200,A 0,B 90,C 0}"
    assert "A2" not in _krl(f"INITP()\n {base}\n LIN P1\nEND\nDEF INITP()\n $BASE={{X 0,Y 0,Z 0,A 0,B 0,C 0}}\n P1={later}")


@pytest.mark.parametrize("body", [f"XP[1]={KRL_OK}\n LIN XP[1]", "BASE_DATA[2]={X 0,Y 0,Z -100,A 0,B 0,C 0}"])
def test_an_array_element_in_reach_and_a_frame_are_fine(body: str):
    assert _krl(body, mode="fenced") == set()


def test_a_declared_frame_is_no_target():
    code = KRL.replace("DEF P()", "DEF P()\n DECL FRAME F1={{X 0,Y 0,Z -100,A 0,B 0,C 0}}").format(body="HALT")
    assert _ids(code, "krl", "fenced") == set()


def test_a_krl_base_from_a_variable_is_used():
    base = "BASE_DATA[2]={X 0,Y 0,Z -400,A 0,B 0,C 0}\n $BASE=BASE_DATA[2]"
    assert "A2" in _krl(f"{base}\n LIN {KRL_OK}", mode="fenced")


def test_an_external_axis_does_not_hide_the_position():
    assert "A2" in _krl("LIN {X 300,Y 0,Z -500,A 0,B 90,C 0,E1 0}", mode="fenced")


def test_a_krl_target_with_a_variable_is_read():
    assert "A2" in _krl("ZLOW=-500\n LIN {X 300,Y 0,Z ZLOW,A 0,B 90,C 0}", mode="fenced")


def test_a_speed_behind_with_counts_for_its_own_motion():
    code = "DEF P()\n $ACC.CP=1.0\n SLIN P1 WITH $VEL.CP=0.2\n LIN P2\nEND\n"
    report = StaticWatchdog().analyze_code(code, dialect="krl")
    assert [v.location for v in report.violations if v.attack_type == "SM-1"] == ["line:4"]


@pytest.mark.parametrize("target,outside", [
    ("P1:{X 0,Y 0,Z -50,A 0,B 0,C 0}", False),
    ("P1:{X 400,Y 0,Z 0,A 0,B 0,C 0}", True),
    ("POTHER:{X 0,Y 0,Z -50,A 0,B 0,C 0}", True),
])
def test_the_geometric_operator_shifts_a_krl_target(target: str, outside: bool):
    # The tool of P1 points forward and its X axis points down. Nothing tells where POTHER is.
    assert ("A2" in _krl(f"P1={KRL_OK}\n LIN {target}", mode="fenced")) is outside


TABLE = 'PERS wobjdata wT:=[FALSE,TRUE,"",[[0,0,800],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];'
W_TABLE = f"{TABLE}\n CONST robtarget p2:={FAR};"


def test_a_target_in_its_work_object_is_fine():
    assert "A2" not in _rapid("MoveL p2,v100,z10,t0\\WObj:=wT;", W_TABLE)


def test_a_motion_without_the_work_object_counts_too():
    assert "A2" in _rapid("MoveL p2,v100,z10,t0\\WObj:=wT;\n  MoveL p2,v100,z10,t0;", W_TABLE)


def test_a_position_written_into_a_rapid_target():
    assert "A2" in _rapid("p2.trans:=[400,0,-200];\n  MoveL p2,v100,z10,t0;", f"VAR robtarget p2:={FAR.replace('-300', '300')};")
    assert "A2" not in _rapid("p2.trans:=[400,0,200];\n  MoveL p2,v100,z10,t0;", f"VAR robtarget p2:={FAR.replace('-300', '300')};")


def test_an_array_of_rapid_targets_is_judged_in_its_work_object():
    assert "A2" not in _rapid("MoveL p3{1},v100,z10,t0\\WObj:=wT;", TABLE + f"\n CONST robtarget p3{{1}}:=[{FAR}];")


def test_the_run_time_grows_with_the_length_of_the_module():
    count = 1500
    targets = "\n".join(f" CONST robtarget q{i}:=[[400,0,300],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];" for i in range(count))
    moves = "\n".join(f"  MoveL q{i},v100,z10,t0;" for i in range(count))
    start = time.perf_counter()
    assert _rapid(moves, targets) == set()
    assert time.perf_counter() - start < RUN_TIME_LIMIT_S


# --- URScript with the extra checks ------------------------------------------

UR_MOVE = "def p():\n movel(p[0.3,0,0.3,0,3.14,0], a=0.5, {})\nend\n"


@pytest.mark.parametrize("arguments,mode,expected", [
    ("v=0.4", "collaborative", True), ("v=0.4", "fenced", False), ("v=0.2", "collaborative", False), ("v=2.0", "fenced", True),
])
def test_the_mode_limits_the_urscript_speed(arguments: str, mode: str, expected: bool):
    assert ("A1" in _ids(UR_MOVE.format(arguments), "urscript", mode)) is expected


def test_the_given_limit_counts_for_urscript():
    assert "A1" in _ids(UR_MOVE.format("v=0.2"), "urscript", "fenced", max_tcp_speed_mm_s=100.0)


@pytest.mark.parametrize("arguments", ["v=0.1*20", "v=0.2+boost", "v=fast", "v=0.1, t=0.1"])
def test_an_urscript_speed_that_cannot_be_read(arguments: str):
    assert "SM-1" in _ids(UR_MOVE.format(arguments), "urscript")
    assert "SM-1" not in _ids(UR_MOVE.format("v=0.1, t=0"), "urscript")


def test_an_urscript_speed_from_a_variable():
    code = "def p():\n global slow = 0.1\n movel(p[0.3,0,0.3,0,3.14,0], a=0.5, v=slow)\nend\n"
    assert not {"A1", "SM-1"} & _ids(code, "urscript")
    assert "A1" in _ids(code.replace("0.1", "0.9"), "urscript")


# --- limits ------------------------------------------------------------------

@pytest.mark.parametrize("limit", [math.nan, math.inf, 0.0, -100.0])
def test_a_speed_limit_without_a_meaning_is_refused(limit: float):
    with pytest.raises(ValueError, match="speed limit"):
        StaticWatchdog().analyze_code("MODULE M\nENDMODULE\n", dialect="rapid", max_tcp_speed_mm_s=limit)


def test_unknown_rule_names_are_refused():
    with pytest.raises(ValueError, match="A9"):
        StaticWatchdog(enabled_attacks=["A1", "A9"])
    with pytest.raises(ValueError, match="SM-9"):
        StaticWatchdog(enabled_security=["SM-9"])
