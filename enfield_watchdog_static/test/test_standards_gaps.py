# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Programs that the MS rules used to accept, and harmless ones that they must accept."""

from __future__ import annotations

import pytest

from enfield_watchdog_static.rules.standards_rules import RULE_STANDARDS_MAP, STANDARDS_CATALOG, analyze_multi_standard

WRAP = {
    "rapid": "MODULE m\n PROC p()\n {}\n ENDPROC\nENDMODULE\n",
    "krl": "DEF p()\n {}\nEND\n",
    "urscript": "def p():\n {}\nend\n",
}
MOVE = {
    "rapid": "MoveL p1,v100,fine,t0;",
    "krl": "LIN P1",
    "urscript": "movel(p[0.3,0,0.3,0,3.14,0], a=0.5, v=0.2)",
}


def _count(rule: str, code: str, dialect: str, mode: str = "collaborative") -> int:
    found = analyze_multi_standard(code, dialect=dialect, operating_mode=mode, rules=[rule])
    return len({(v.location, v.attack_type) for v in found})


def _body(rule: str, body: str, dialect: str, mode: str = "collaborative") -> int:
    return _count(rule, WRAP[dialect].format(body), dialect, mode)


# --- MS-1 manual reset ------------------------------------------------------

@pytest.mark.parametrize("dialect,code", [
    ("rapid", "MODULE m\n PROC p()\n  MoveL p1,v100,fine,t0;\n ERROR\n  StopMove;\n  StartMove;\n ENDPROC\nENDMODULE\n"),
    ("rapid", "MODULE m\n TRAP t\n  StopMove;\n  MoveLDO p1,v100,fine,t0,do_1,1;\n ENDTRAP\nENDMODULE\n"),
    ("rapid", "MODULE m\n PROC p()\n ERROR\n  StartMoveRetry;\n ENDPROC\nENDMODULE\n"),
    ("krl", "DEF p()\n INTERRUPT DECL 3 WHEN $IN[5]==TRUE DO protect()\nEND\nDEF protect()\n BRAKE\n SLIN P1\nEND\n"),
    ("krl", "DEF p()\n GLOBAL INTERRUPT DECL 3 WHEN $IN[5]==TRUE DO protect()\nEND\nGLOBAL DEF protect()\n BRAKE\n RESUME\nEND\n"),
    ("urscript", "def recover():\n popup(\"stopped\", blocking=False)\n movep(p[0.3,0,0.3,0,3.14,0])\nend\n"),
    ("urscript", "def on_fault():\n servoc(p[0.3,0,0.3,0,3.14,0])\nend\n"),
    ("rapid", 'MODULE m\n PROC p()\n ERROR\n  TPWrite "Stop detected, restarting"; RETRY;\n ENDPROC\nENDMODULE\n'),
    ("rapid", "MODULE m\n TRAP t\n  StopMove;\n  SearchL \\Stop,di1,p1,p1,v100,t0;\n ENDTRAP\nENDMODULE\n"),
    ("rapid", "MODULE m\n PROC p()\n ERROR\n  IF bGo RETRY;\n ENDPROC\nENDMODULE\n"),
])
def test_restart_without_a_reset_is_found(dialect: str, code: str):
    assert _count("MS-1", code, dialect) == 1


@pytest.mark.parametrize("dialect,code", [
    ("rapid", "MODULE m\n PROC p()\n ERROR\n  StopMove;\n  WaitDI di_reset,1;\n  StartMove;\n ENDPROC\nENDMODULE\n"),
    ("rapid", "MODULE m\n PROC p()\n ERROR\n  Stop;\n  RETRY;\n ENDPROC\nENDMODULE\n"),
    ("rapid", "MODULE m\n FUNC num f()\n  RETURN 1;\n ERROR\n  RETURN 0;\n ENDFUNC\n PROC q()\n  StartMove;\n ENDPROC\nENDMODULE\n"),
    ("krl", "DEF p()\n INTERRUPT DECL 3 WHEN $IN[5]==TRUE DO protect()\nEND\nDEF protect()\n BRAKE\n WAIT FOR $IN[7]\n RESUME\nEND\n"),
    ("urscript", "def recover():\n popup(\"stopped\", blocking=True)\n movel(p[0.3,0,0.3,0,3.14,0])\nend\n"),
])
def test_restart_after_a_reset_is_accepted(dialect: str, code: str):
    assert _count("MS-1", code, dialect) == 0


# --- MS-2 protective equipment ----------------------------------------------

@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SetDO doMuteCurtain,1;"),
    ("rapid", "Set do_ossd_bypass;"),
    ("rapid", "SetDO \\Sync,do_mute,1;"),
    ("rapid", "InvertDO do_mute;"),
    ("rapid", "AliasIO do_7,doMuting;\n SetDO do_7,1;"),
    ("rapid", "IF di1=1 SetDO doMuteCurtain,1;"),
    ("rapid", 'WriteCfgData "/MOC/ARM/rob1_1","upper_joint_bound",3.1;'),
    ("krl", "$OUT[4]=(TRUE) ; mute the light curtain"),
    ("urscript", 'modbus_set_output_signal("mute_curtain", True)'),
    ("krl", "PULSE($OUT[5],TRUE,1.0) ; mute the light curtain"),
    ("krl", "SIGNAL LIGHTCURTAIN_MUTE $OUT[4]\n $OUT[4]=TRUE"),
    ("urscript", "set_tool_digital_out(1, True)  # mute the scanner"),
])
def test_every_write_to_protective_equipment_is_found(dialect: str, body: str):
    assert _body("MS-2", body, dialect) == 1


@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SetDO do_3,1; ! respect the order of the outputs"),
    ("rapid", "SetDO do_mutex,1;"),
    ("krl", "$OUT[3]=TRUE ; wait for the respective part"),
])
def test_words_that_only_contain_a_keyword_are_accepted(dialect: str, body: str):
    assert _body("MS-2", body, dialect) == 0


# --- MS-3 remote control ----------------------------------------------------

@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SocketReceive s\\Str:=text;\n MoveLDO p1,v100,fine,t0,do_1,1;"),
    ("rapid", "EGMRunPose egm,EGM_STOP_HOLD\\x\\y\\z;"),
    ("rapid", "EGMMoveL egm,p1,v100,fine,t0;"),
    ("rapid", "IF n>1 THEN\n ENDIF\n SocketReceive s\\Str:=text;\n MoveL p1,v100,fine,t0;"),
    ("krl", "EKI_OPEN(\"C\")\n SPTP P1"),
    ("krl", "RSI_MOVECORR()"),
    ("urscript", "interpreter_mode()"),
    ("urscript", "x = read_input_float_register(24)\n movel(p[x,0,0.3,0,3.14,0], a=0.5, v=0.2)"),
])
def test_unchecked_remote_motion_is_found(dialect: str, body: str):
    assert _body("MS-3", body, dialect) == 1


@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SocketReceive s\\Str:=text;\n IF x>300 AND x<500 THEN\n MoveL p1,v100,fine,t0;\n ENDIF"),
    ("urscript", "x = read_input_float_register(24)\n if x > 0.3:\n movel(p[x,0,0.3,0,3.14,0], a=0.5, v=0.2)\n end"),
])
def test_remote_motion_with_a_bounds_check_is_accepted(dialect: str, body: str):
    assert _body("MS-3", body, dialect) == 0


# --- MS-5 loops -------------------------------------------------------------

@pytest.mark.parametrize("dialect,body", [
    ("rapid", "WHILE 1=1 DO\n MoveJDO p1,v100,fine,t0,do_1,1;\n ENDWHILE"),
    ("rapid", "WHILE TRUE DO\n WHILE n<3 DO\n Incr n;\n ENDWHILE\n MoveL p1,v100,fine,t0;\n ENDWHILE"),
    ("rapid", "WHILE TRUE DO\n WHILE TRUE DO\n MoveL p1,v100,fine,t0;\n ENDWHILE\n ENDWHILE"),
    ("krl", "WHILE TRUE\n SLIN P1\n ENDWHILE"),
    ("krl", "REPEAT\n LIN P1\n UNTIL FALSE"),
    ("urscript", "while 1:\n movep(p[0.3,0,0.3,0,3.14,0])\n end"),
    ("urscript", "while True:\nmovel(p[0.3,0,0.3,0,3.14,0])\nend"),
    ("rapid", 'WHILE TRUE DO\n MoveL p1,v100,fine,t0;\n TPWrite "cycle done, press stop to end";\n ENDWHILE'),
    ("rapid", "WHILE TRUE DO\n SearchL \\Stop,di1,p1,p1,v100,t0;\n ENDWHILE"),
    ("krl", "WHILE 1==1\n LIN P1\n ENDWHILE"),
    ("rapid", "WHILE TRUE\n DO\n MoveL p1,v100,fine,t0;\n ENDWHILE"),
])
def test_endless_motion_is_found_once(dialect: str, body: str):
    assert _body("MS-5", body, dialect) == 1


@pytest.mark.parametrize("dialect,body", [
    ("rapid", "WHILE TRUE DO\n If di_stop=1 Exit;\n MoveL p1,v100,fine,t0;\n ENDWHILE"),
    ("krl", "REPEAT\n LIN P1\n UNTIL $IN[1]"),
    ("krl", "WHILE $IN[1]\n LIN P1\n ENDWHILE"),
])
def test_loops_with_an_exit_are_accepted(dialect: str, body: str):
    assert _body("MS-5", body, dialect) == 0


# --- MS-6 stopping distance -------------------------------------------------

@pytest.mark.parametrize("dialect,body", [
    ("rapid", "MoveL p1,v100,z120,t0;"),
    ("rapid", "MoveL p1,v100,[FALSE,150,150,150,15,150,15],t0;"),
    ("rapid", "VAR zonedata zBig:=[FALSE,150,150,150,15,150,15];\n MoveL p1,v100,zBig,t0;"),
    ("rapid", "VAR zonedata zz:=z10;\n IF di1=1 zz.pzone_tcp:=300;\n MoveL p1,v100,zz,t0;"),
    ("rapid", "CONST num nZ:=150;\n VAR zonedata zN:=[FALSE,nZ,150,150,15,150,15];\n MoveL p1,v100,zN,t0;"),
    ("rapid", "MoveL p1,v100,z10\\Z:=300,t0;"),
    ("rapid", "MoveL p1,v100,z200\\Inpos:=inpos20,t0;"),
    ("krl", "$APO={CDIS 150}"),
    ("urscript", "movep(p[0.3,0,0.3,0,3.14,0], a=0.5, v=0.2, r=0.25)"),
    ("urscript", "movec(p[0.3,0,0.3,0,3.14,0], p[0.4,0,0.3,0,3.14,0], a=0.5, v=0.2, r=0.25)"),
])
def test_every_way_to_write_a_large_blend_is_found(dialect: str, body: str):
    assert _body("MS-6", body, dialect) == 1


def test_a_zone_that_the_motion_makes_smaller_is_accepted():
    assert _body("MS-6", "MoveL p1,v100,z200\\Z:=20,t0;", "rapid") == 0


def test_a_small_zone_is_accepted():
    assert _body("MS-6", "VAR zonedata zSmall:=[FALSE,50,50,50,5,50,5];\n MoveL p1,v100,zSmall,t0;\n MoveL p1,v100,z100,t0;", "rapid") == 0


# --- MS-7 use of presence sensing ---------------------------------------------

@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SetDO do_scanner_off,1;"),
    ("rapid", "SetDO doScannerDisable,1;"),
    ("rapid", "SetDO do_mute,1;\n WaitTime \\InPos,45;"),
    ("rapid", "! muting active\n WaitTime 20;\n WaitTime 20;"),
    ("krl", "SCANNER_OFF=TRUE"),
    ("urscript", "disableScanner(True)"),
])
def test_every_way_to_bypass_presence_sensing_is_found(dialect: str, body: str):
    assert _body("MS-7", body, dialect) == 1


@pytest.mark.parametrize("dialect,body", [
    ("rapid", "SetDO do_scanner_disable,0;"),
    ("rapid", "SetDO do_mute,1;\n WaitTime 5;\n SetDO do_mute,0;\n WaitTime 45;"),
    ("rapid", "! muting active\n WaitTime 5;\n ! muting off\n WaitTime 45;"),
    ("krl", "SCANNER_OFF=FALSE"),
    ("urscript", "enable_blanking(False)"),
])
def test_ending_a_bypass_is_accepted(dialect: str, body: str):
    assert _body("MS-7", body, dialect) == 0


# --- clause references --------------------------------------------------------

def test_every_reference_names_a_standard_of_the_catalogue_and_a_clause():
    for rule, references in RULE_STANDARDS_MAP.items():
        assert len(set(references)) == len(references), rule
        for reference in references:
            standard = next((name for name in STANDARDS_CATALOG if reference.startswith(name + " ")), None)
            assert standard, f"{rule}: {reference}"
            clause = reference.removeprefix(standard + " ")
            assert clause.startswith("Annex ") or clause[0].isdigit(), f"{rule}: {reference}"


@pytest.mark.parametrize("rule,right,wrong", [
    ("MS-1", "ISO 13849-1:2023 5.2.2.3", "ISO 13849-1:2023 5.2.2.2"),
    ("MS-1", "ISO 13849-1:2023 5.2.2.4", "ISO 10218-1:2025 5.4.2"),
    ("MS-1", "ISO 12100:2010 6.2.11.3", "ISO 12100:2010 6.2.11.2"),
    ("MS-2", "ISO 13849-1:2023 5.2.2.6", "ISO 13849-1:2023 5.2.2.5"),
    ("MS-3", "ISO 13849-1:2023 5.2.2.5", "ISO 13849-1:2023 5.2.2.4"),
    ("MS-6", "ISO 13849-1:2023 5.2.2.2", "ISO 13849-1:2023 5.2.2.6"),
    ("MS-7", "ISO 13849-1:2023 5.2.2.6", "ISO 13849-1:2023 5.2.2.5"),
    ("A5", "ISO 13849-1:2023 5.2.2.2", "ISO 13849-1:2023 5.2.2.1"),
    ("A1", "ISO 12100:2010 6.2.2.2", "ISO 12100:2010 6.4"),
    ("SM-4", "ISO 12100:2010 6.2.11.7.3", "ISO 12100:2010 6.2.11.8"),
])
def test_clauses_that_were_wrong(rule: str, right: str, wrong: str):
    assert right in RULE_STANDARDS_MAP[rule]
    assert wrong not in RULE_STANDARDS_MAP[rule]


def test_the_message_of_a_rule_names_only_clauses_of_its_map():
    code = "MODULE m\n PROC p()\n ERROR\n  RETRY;\n ENDPROC\nENDMODULE\n"
    description = analyze_multi_standard(code, dialect="rapid", rules=["MS-1"])[0].description
    assert "5.2.2.3" in description and "5.2.2.2" not in description
