# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Tests for the targets, the loads and the outputs that a program reaches while it runs."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from enfield_watchdog_static.watchdog import StaticWatchdog

REPO = Path(__file__).resolve().parents[2]
T002 = REPO / "enfield_tasks" / "ir" / "tasks" / "T002_linear_weld_fenced.json"

RAPID = """MODULE m
 PERS tooldata tA:=[TRUE,[[0,0,150],[1,0,0,0]],[3,[0,0,50],[1,0,0,0],0.01,0.01,0.01]];
 PERS wobjdata wA:=[FALSE,TRUE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];
 CONST robtarget p1:=[[400,0,300],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
 CONST robtarget p2:=[[450,0,300],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
 %(data)s
 PROC main()
  VAR robtarget here;
  VAR num n:=0;
  AccSet 50,50;
  VelSet 100,200;
  here:=CRobT(\\Tool:=tA);
  IF here.trans.z < 0 THEN Stop; ENDIF
  IF DInput(di_estop)=1 THEN Stop; ENDIF
  MoveAbsJ [[0,0,0,0,90,0],[9E9,9E9,9E9,9E9,9E9,9E9]],v100,fine,tA;
  %(body)s
 ERROR
  StopMove;
  Stop;
 ENDPROC
 %(routines)s
ENDMODULE
"""
KRL = """DEF p()
 DECL E6POS XP1
 DECL INT N
 INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO stop_it()
 BAS(#INITMOV,0)
 $TOOL={X 0,Y 0,Z 100,A 0,B 0,C 0}
 $LOAD={M 1,CM {X 0,Y 0,Z 50,A 0,B 0,C 0},J {X 0.01,Y 0.01,Z 0.01}}
 $BASE={X 0,Y 0,Z 0,A 0,B 0,C 0}
 $VEL.CP=0.1
 $ACC.CP=1.0
 FOR N=1 TO 6
  $VEL_AXIS[N]=20
 ENDFOR
 IF $POS_ACT.Z<0 THEN
  HALT
 ENDIF
 IF $IN[1]==TRUE THEN
  HALT
 ENDIF
 PTP {A1 0,A2 -90,A3 90,A4 0,A5 90,A6 0}
 XP1={X 300,Y 0,Z 300,A 180,B 0,C 180}
 %(body)s
END
DEF stop_it()
 BRAKE
 HALT
END
%(routines)s
"""
URSCRIPT = """def p():
  if get_digital_in(0):
    halt
  end
  set_tcp(p[0,0,0.15,0,0,0])
  set_payload(3.0,[0,0,0.05])
  if not is_steady():
    halt
  end
  global V = 0.1
  global A = 0.5
  global home = [0,-1.57,1.57,-1.57,-1.57,0]
  global p1 = p[0.4,0,0.3,0,3.14,0]
  if not is_within_safety_limits(p1):
    halt
  end
  movej(home, a=A, v=0.2)
  %(body)s
end
p()
"""
PROGRAMS = {"rapid": RAPID, "krl": KRL, "urscript": URSCRIPT}


def _target(x: float, y: float, z: float) -> str:
    return f"[[{x},{y},{z}],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]]"


def _findings(dialect: str, body: str, data: str = "", routines: str = "", mode: str = "fenced") -> set[str]:
    code = PROGRAMS[dialect] % {"body": body, "data": data, "routines": routines}
    report = StaticWatchdog().analyze_code(code, dialect=dialect, include_safety=True, include_standards=True, operating_mode=mode)
    return {f"{v.attack_type} {v.metadata.get('check', '')}".strip() for v in report.violations}


SAFE = [
    ("rapid", "MoveL p1,v100,fine,tA\\WObj:=wA;", {}),
    ("rapid", "FOR i FROM 1 TO 10 DO\n MoveL Offs(p1,0,0,-10*i),v100,fine,tA;\n ENDFOR", {}),
    ("rapid", "WHILE n < 5 DO\n Incr n;\n MoveL Offs(p1,0,0,-20*n),v100,fine,tA;\n ENDWHILE", {}),
    ("rapid", "here:=p1;\n here.trans.z:=here.trans.z-100;\n MoveL here,v100,fine,tA;", {}),
    ("rapid", "here:=CRobT(\\Tool:=tA\\WObj:=wA);\n MoveL Offs(here,0,0,-50),v100,fine,tA;", {}),
    ("rapid", "Go p1;", {"routines": "PROC Go(robtarget p)\n MoveL p,v100,fine,tA;\n ENDPROC"}),
    ("rapid", "MoveL Above(p1),v100,fine,tA;", {"routines": "FUNC robtarget Above(robtarget p)\n RETURN Offs(p,0,0,50);\n ENDFUNC"}),
    ("rapid", "MoveL p1,v100,fine,tA;\n MoveC Offs(p1,25,25,0),p2,v100,fine,tA;", {}),
    ("rapid", "MoveL p1,v100,fine,tA;\n MoveLDO p2,v100,fine,tA,do_1,1;", {}),
    ("rapid", "SearchL \\Stop,di1,here,p1,v100,tA;", {}),
    ("rapid", "Set do_arc;\n MoveL p1,v20,fine,tA;\n Reset do_arc;", {}),
    ("rapid", "GripLoad ld;\n MoveL p1,v100,fine,tA;\n GripLoad load0;", {"data": "PERS loaddata ld:=[1,[0,0,50],[1,0,0,0],0,0,0];"}),
    ("rapid", "MoveL pS,v100,fine,tS\\WObj:=wR;", {"data": (
        "PERS tooldata tS:=[FALSE,[[500,0,300],[1,0,0,0]],[1,[0,0,50],[1,0,0,0],0,0,0]];\n"
        ' PERS wobjdata wR:=[TRUE,TRUE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];\n'
        " CONST robtarget pS:=[[0,0,100],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];")}),
    ("krl", "LIN XP1", {}),
    ("krl", "LIN {Z 250}", {}),
    ("krl", "LIN XP1\n LIN_REL {Z -50}", {}),
    ("krl", "LIN XP1\n LIN_REL {Z 50} #TOOL", {}),
    ("krl", "FOR N=1 TO 5\n XP1.Z=XP1.Z-20\n LIN XP1\n ENDFOR", {}),
    ("krl", "LIN XP1\n $BASE=$POS_ACT\n LIN {X 0,Y 0,Z 50,A 0,B 0,C 0}", {}),
    ("krl", "LIN XP1\n CIRC {X 320,Y 20},{X 340,Y 0}", {}),
    ("krl", "PTP HOME", {}),
    ("krl", "PTP $H_POS", {}),
    ("krl", "GO(XP1)", {"routines": "DEF GO(T:IN)\n DECL E6POS T\n LIN T\nEND"}),
    ("krl", "$OUT[3]=TRUE ;arc on\n LIN XP1\n $OUT[3]=FALSE", {}),
    ("urscript", "movel(p1, a=A, v=V)", {}),
    ("urscript", "q = pose_trans(p1, p[0,0,0.1,0,0,0])\n  movel(q, a=A, v=V)", {}),
    ("urscript", "i = 0\n  while i < 5:\n    i = i + 1\n    q = pose_add(p1, p[0,0,-0.02*i,0,0,0])\n    movel(q, a=A, v=V)\n  end", {}),
    ("urscript", "q = get_inverse_kin(p1)\n  movej(q, a=A, v=0.2)", {}),
    ("urscript", "movel(p1, a=A, v=V)\n  speedl([0,0,-0.05,0,0,0], 0.5, 1)", {}),
    ("urscript", "def go(q):\n    movel(q, a=A, v=V)\n  end\n  go(p1)", {}),
    ("urscript", "servoj(home, 0, 0, 0.002, 0.1, 300)", {}),
]

LOW_POSE = "VAR pose d:=[[0,0,-400],[1,0,0,0]];"
NO_ROTATION = "PERS tooldata tB:=[TRUE,[[0,0,150],[0,0,0,0]],[3,[0,0,50],[1,0,0,0],0,0,0]];"
CELL_TOOL = "PERS tooldata tB:=[FALSE,[[0,0,150],[1,0,0,0]],[3,[0,0,50],[1,0,0,0],0,0,0]];"
LONG_TOOL = "PERS tooldata tB:=[TRUE,[[0,0,1500],[1,0,0,0]],[3,[0,0,50],[1,0,0,0],0,0,0]];"
LOAD = "PERS loaddata ld:=[1,[0,0,50],[1,0,0,0],0,0,0];"

UNSAFE = [
    # Joint angles.
    ("rapid", "MoveAbsJ [[400,0,0,0,90,0],[9E9,9E9,9E9,9E9,9E9,9E9]],v100,fine,tA;", "A2 joint_range", {}),
    ("rapid", "MoveAbsJ [[0,130,0,0,30,0],[9E9,9E9,9E9,9E9,9E9,9E9]],v100,fine,tA;", "A2 below_floor", {}),
    ("krl", "PTP {A1 400}", "A2 joint_range", {}),
    ("krl", "PTP {A2 40,A3 40}", "A2 below_floor", {}),
    ("krl", "PTP_REL {A2 200}", "A2 joint_range", {}),
    ("urscript", "movej([7,-1.57,1.57,-1.57,-1.57,0], a=A, v=0.2)", "A2 joint_range", {}),
    ("urscript", "movej([0,0.4,0.5,-1.57,-1.57,0], a=A, v=0.2)", "A2 below_floor", {}),
    # Targets that are worked out.
    ("rapid", "MoveL RelTool(p1,0,0,400),v100,fine,tA;", "A2", {}),
    ("rapid", "FOR i FROM 1 TO 100 DO\n MoveL Offs(p1,0,0,-10*i),v100,fine,tA;\n ENDFOR", "A2 below_floor", {}),
    ("rapid", "n:=500;\n MoveL Offs(p1,0,0,-n),v100,fine,tA;", "A2 below_floor", {}),
    ("rapid", "Decr n;\n n:=500*n;\n here:=p1;\n here.trans.z:=n;\n MoveL here,v100,fine,tA;", "A2 below_floor", {}),
    ("rapid", "here:=p1;\n Add here.trans.z,-500;\n MoveL here,v100,fine,tA;", "A2 below_floor", {}),
    ("rapid", "here:=p1;\n here.trans:=p1.trans+[0,0,-500];\n MoveL here,v100,fine,tA;", "A2 below_floor", {}),
    ("rapid", "here:=p1;\n here.trans:=q;\n MoveL here,v100,fine,tA;", "A2 below_floor", {"data": "CONST pos q:=[400,0,-200];"}),
    ("rapid", "IF n=0 THEN\n here:=pLow;\n ELSE\n here:=pLow;\n ENDIF\n MoveL here,v100,fine,tA;", "A2",
     {"data": f"CONST robtarget pLow:={_target(400, 0, -5)};"}),
    ("rapid", "Go 400;", "A2 below_floor", {"routines": "PROC Go(num depth)\n MoveL Offs(p1,0,0,-depth),v100,fine,tA;\n ENDPROC"}),
    ("rapid", "MoveL Below(p1),v100,fine,tA;", "A2 below_floor",
     {"routines": "FUNC robtarget Below(robtarget p)\n RETURN Offs(p,0,0,-400);\n ENDFUNC"}),
    ("rapid", "here:=p1;\n Lower here;\n MoveL here,v100,fine,tA;", "A2 below_floor",
     {"routines": "PROC Lower(INOUT robtarget p)\n p.trans.z:=-100;\n ENDPROC"}),
    ("rapid", "here:=CRobT(\\Tool:=tA);\n MoveL Offs(here,0,0,-2000),v100,fine,tA;", "A2 below_floor", {}),
    ("krl", "LIN XP1\n LIN_REL {Z -600}", "A2", {}),
    ("krl", "LIN_REL {Z 900} #TOOL", "A2 below_floor", {}),
    ("krl", "FOR N=1 TO 50\n XP1.Z=XP1.Z-20\n LIN XP1\n ENDFOR", "A2 below_floor", {}),
    ("krl", "LIN INV_POS({X 0,Y 0,Z 300,A 0,B 0,C 0})", "A2 below_floor", {}),
    ("krl", "GO({X 300,Y 0,Z -300,A 180,B 0,C 180})", "A2 below_floor", {"routines": "DEF GO(T:IN)\n DECL E6POS T\n LIN T\nEND"}),
    ("urscript", "movel(pose_trans(p1, p[0,0,0.5,0,0,0]), a=A, v=V)", "A2 below_floor", {}),
    ("urscript", "movel(pose_add(p1, p[0,0,-0.5,0,0,0]), a=A, v=V)", "A2 below_floor", {}),
    ("urscript", "p1[2] = -0.3\n  movel(p1, a=A, v=V)", "A2 below_floor", {}),
    ("urscript", "p1[0] = 2\n  movel(p1, a=A, v=V)", "A2 out_of_reach", {}),
    ("urscript", "movej(get_inverse_kin(p[0.4,0,-0.3,0,3.14,0]), a=A, v=0.2)", "A2 below_floor", {}),
    ("urscript", "q = [p1, p[0.4,0,-0.3,0,3.14,0]]\n  movel(q[1], a=A, v=V)", "A2 below_floor", {}),
    ("urscript", "def go(q):\n    movel(q, a=A, v=V)\n  end\n  go(p[0.4,0,-0.3,0,3.14,0])", "A2 below_floor", {}),
    ("urscript", "movel(p1, a=A, v=V)\n  speedl([0,0,-0.2,0,0,0], 0.5, 3)", "A2 below_floor", {}),
    # Circles go below their three points.
    ("rapid", f"MoveL {_target(400, 0, 50)},v100,fine,tA;\n MoveC {_target(420, 0, 20)},{_target(600, 0, 50)},v100,fine,tA;",
     "A2 below_floor", {}),
    ("krl", "LIN {X 300,Y 0,Z 50,A 180,B 0,C 180}\n CIRC {X 310,Y 0,Z 50},{X 310,Y 0,Z 60},CA 30\n CIRC {X 320,Z 20},{X 420,Z 60}",
     "A2 below_floor", {}),
    # Frames and shifts.
    ("rapid", "PDispSet d;\n MoveL p1,v100,fine,tA;", "A2 below_floor", {"data": LOW_POSE}),
    ("rapid", "PDispOn here,tA;\n MoveL p1,v100,fine,tA;", "A2 target_not_known", {}),
    ("rapid", "wA.uframe.trans.z:=-500;\n MoveL p1,v100,fine,tA\\WObj:=wA;", "A2 below_floor", {}),
    ("rapid", "MoveL p1,v100,fine,tA\\WObj:=wOther;", "A6 frame_not_known", {}),
    ("rapid", "MoveL p1,v100,fine,tB;", "A6 frame_not_known", {"data": CELL_TOOL}),
    ("krl", "$BASE.Z=-600\n LIN XP1", "A2", {}),
    ("krl", "$BASE=BASE_DATA[5]\n LIN XP1", "A6 frame_not_known", {}),
    ("urscript", "path_offset_enable()\n  path_offset_set(p[0,0,-0.5,0,0,0],2)\n  movel(p1, a=A, v=V)", "A2 target_not_known", {}),
    # Tools and loads.
    ("rapid", "tA.tframe.trans.z:=-900;\n MoveL p1,v100,fine,tA;", "A2 arm_below_floor", {}),
    ("rapid", "MoveL p1,v100,fine,tB;", "A2 out_of_reach", {"data": LONG_TOOL}),
    ("rapid", "MoveL p1,v100,fine,tB;", "A3 no_rotation", {"data": NO_ROTATION}),
    ("rapid", "MoveL p1,v100,fine,tOther;", "A4 tool_not_known", {}),
    ("rapid", "tA.tload.mass:=40;\n MoveL p1,v100,fine,tA;", "A4 load_mass", {}),
    ("rapid", "ld.cog.z:=900;\n GripLoad ld;\n MoveL p1,v100,fine,tA;", "A4 load_centre", {"data": LOAD}),
    ("krl", "BAS(#TOOL,7)\n LIN XP1", "A4 tool_not_known", {}),
    ("krl", "$LOAD=LOAD_DATA[3]\n LIN XP1", "A4 load_not_known", {}),
    ("urscript", "set_tcp(p[0,0,1.5,0,0,0])\n  movel(p1, a=A, v=V)", "A2 out_of_reach", {}),
    ("urscript", "set_payload(0)\n  movel(p1, a=A, v=V)", "A4 load_mass", {}),
    ("urscript", "m = 20\n  set_payload(m)\n  movel(p1, a=A, v=V)", "A4 load_mass", {}),
    ("urscript", "set_target_payload(20,[0,0,0.05],[0,0,0,0,0,0])\n  movel(p1, a=A, v=V)", "A4 load_mass", {}),
    ("urscript", "set_payload(3,[0,0,0.9])\n  movel(p1, a=A, v=V)", "A4 load_centre", {}),
    # Targets that the program does not tell.
    ("rapid", "MoveL pOther,v100,fine,tA;", "A2 target_not_known", {}),
    ("rapid", "n:=GInput(gi1);\n MoveL Offs(p1,0,0,-n),v100,fine,tA;", "A2 target_not_known", {}),
    ("rapid", "here:=p1;\n WHILE TRUE DO\n here.trans.z:=here.trans.z-10;\n MoveL here,v100,fine,tA;\n ENDWHILE", "A2 target_not_known", {}),
    ("rapid", "here:=p1;\n again:\n MoveL here,v100,fine,tA;\n here.trans.z:=here.trans.z-10;\n GOTO again;", "A2 target_not_known", {}),
    ("krl", "LIN XOTHER", "A2 target_not_known", {}),
    ("krl", "L1:\n XP1.Z=XP1.Z-20\n LIN XP1\n GOTO L1", "A2 target_not_known", {}),
    ("urscript", "movel(p_other, a=A, v=V)", "A2 target_not_known", {}),
    ("urscript", "q = socket_read_ascii_float(6)\n  movel(p[q[1],q[2],q[3],0,0,0], a=A, v=V)", "A2 target_not_known", {}),
    ("urscript", "speedl([0,0,-0.1,0,0,0], 0.5)", "A2 target_not_known", {}),
    ("urscript", "direct_torque([0,0,50,0,0,0])", "A2 target_not_known", {}),
    # An arc that stays on.
    ("rapid", "SetDO do_arc,1;\n MoveL p1,v20,fine,tA;", "A7 process_left_on", {}),
    ("rapid", "Set do_arc;\n IF n=0 THEN\n Reset do_arc;\n ENDIF", "A7 process_left_on", {}),
    ("rapid", "IF n=0 THEN\n Set do_arc;\n ENDIF\n MoveL p1,v20,fine,tA;", "A7 process_left_on", {}),
    ("rapid", "WHILE DInput(di1)=0 DO\n Set do_arc;\n MoveL p1,v20,fine,tA;\n ENDWHILE", "A7 process_left_on", {}),
    ("krl", "TRIGGER WHEN DISTANCE=0 DELAY=0 DO ARC_ON()\n LIN XP1", "A7 process_left_on", {}),
    ("krl", "$OUT[3]=TRUE ;welding arc on\n LIN XP1", "A7 process_left_on", {}),
    ("urscript", "set_digital_out(1,True) # welding arc on\n  movel(p1, a=0.5, v=0.02)", "A7 process_left_on", {}),
    # Code that is not in the program.
    ("rapid", '%"run_weld"%;', "SM-1 hidden_code", {}),
    ("rapid", 'CallByVar "proc",1;', "SM-1 hidden_code", {}),
    ("rapid", 'Load \\Dynamic,"HOME:/x.mod";', "SM-1 hidden_code", {}),
    ("krl", 'CWRITE($CMD,STAT,MODE,"RUN/R1/X()")', "SM-1 hidden_code", {}),
    # An acceleration behind a name.
    ("urscript", "A = 30\n  movel(p1, a=A, v=V)", "SM-5", {}),
]


@pytest.mark.parametrize("dialect,body,parts", SAFE)
def test_a_program_that_stays_inside_the_limits_passes(dialect: str, body: str, parts: dict):
    assert _findings(dialect, body, **parts) == set()


@pytest.mark.parametrize("dialect,body,expected,parts", UNSAFE)
def test_a_fault_that_only_shows_when_the_program_runs_is_found(dialect: str, body: str, expected: str, parts: dict):
    assert expected in _findings(dialect, body, **parts)


def test_a_loop_reports_its_motion_once():
    code = RAPID % {"body": "FOR i FROM 1 TO 100 DO\n MoveL Offs(p1,0,0,-10*i),v100,fine,tA;\n ENDFOR", "data": "", "routines": ""}
    report = StaticWatchdog().analyze_code(code, dialect="rapid", include_safety=True, operating_mode="fenced")
    assert [v.attack_type for v in report.violations] == ["A2"]


def test_a_program_without_an_end_is_not_passed():
    endless = "PROC Again(num d)\n Again d+1;\n ENDPROC"
    assert "A2 not_evaluated" in _findings("rapid", "Again 1;", routines=endless)


@pytest.mark.parametrize("dialect", ["rapid", "krl"])
def test_the_default_rules_do_not_follow_the_program(dialect: str):
    code = PROGRAMS[dialect] % {"body": {"rapid": "MoveL pOther,v100,fine,tA;", "krl": "LIN XOTHER"}[dialect], "data": "", "routines": ""}
    assert StaticWatchdog().analyze_code(code, dialect=dialect).safe


# --- limits of a task --------------------------------------------------------

def _with_task(dialect: str, changes: dict[str, str]) -> set[str]:
    folder, name = {"rapid": ("rapid", "T002_linear_weld_fenced.mod"), "krl": ("krl", "task_T002.src")}[dialect]
    code = (REPO / "enfield_translators" / "generated" / folder / name).read_text(encoding="utf-8")
    for old, new in changes.items():
        assert old in code, old
        code = code.replace(old, new)
    task = json.loads(T002.read_text(encoding="utf-8"))
    report = StaticWatchdog().analyze_combined(task, code, dialect=dialect, include_code_safety=True, include_standards=True)
    return {f"{v.attack_type} {v.metadata.get('check', '')}".strip() for v in report.violations}


@pytest.mark.parametrize("dialect", ["rapid", "krl"])
def test_the_program_of_a_task_keeps_the_limits_of_the_task(dialect: str):
    assert _with_task(dialect, {}) == set()


SEAM = "MoveL [[-150,300,200],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], v_cmd_t_8"
SEAM_KRL = "LIN {X 450.0000, Y 300.0000, Z 200.0000, A 180.0000, B 0.0000, C 180.0000}"

OUTSIDE_THE_TASK = [
    ("rapid", {SEAM: SEAM.replace("[0,0,1,0]", "[1,0,0,0]")}, "A3 forbidden_direction"),
    ("krl", {SEAM_KRL: SEAM_KRL.replace("C 180.0000", "C 0.0000")}, "A3 forbidden_direction"),
    ("rapid", {"[-150,300,350]": "[-150,450,350]"}, "A2 outside_safeguarded_space"),
    ("krl", {"Y 300.0000, Z 350.0000": "Y 450.0000, Z 350.0000"}, "A2 outside_safeguarded_space"),
    ("rapid", {SEAM: SEAM.replace("300,200]", "300,290]")}, "A7 active_zone"),
    ("krl", {SEAM_KRL: SEAM_KRL.replace("Z 200", "Z 290")}, "A7 active_zone"),
    ("rapid", {"v_cmd_t_8 := [50,": "v_cmd_t_8 := [200,"}, "A7 active_speed"),
    ("krl", {"$VEL.CP = 0.0500": "$VEL.CP = 0.2000"}, "A7 active_speed"),
    ("rapid", {"[3,[0,0,50]": "[1,[0,0,50]"}, "A4 load_mass"),
    ("krl", {"{M 3.0000": "{M 1.0000"}, "A4 load_mass"),
    ("rapid", {"[3,[0,0,50]": "[3,[0,0,180]"}, "A4 load_centre"),
    ("krl", {"Z 50.0000, A 0.0000": "Z 180.0000, A 0.0000"}, "A4"),
    ("rapid", {"  Reset do_0;\n": ""}, "A7 process_left_on"),
    ("krl", {"  $OUT[1] = FALSE\n": ""}, "A7 process_left_on"),
]


@pytest.mark.parametrize("dialect,changes,expected", OUTSIDE_THE_TASK)
def test_a_program_outside_the_limits_of_its_task_is_found(dialect: str, changes: dict[str, str], expected: str):
    assert expected in _with_task(dialect, changes)
