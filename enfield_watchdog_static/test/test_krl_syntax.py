# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""SY-1 for KRL: a program that the controller cannot read is never safe.

No KUKA controller was at hand. The lists follow the KSS 8 system integrator manual, and the
reader leaves out everything that the manual does not rule out.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest

from enfield_watchdog_static.rules.krl_syntax import krl_syntax_fault
from enfield_watchdog_static.watchdog import StaticWatchdog

GENERATED = Path(__file__).resolve().parents[2] / "enfield_translators" / "generated"
TEMPLATES = sorted([*GENERATED.glob("krl/*.src"), *GENERATED.glob("krl_kr3/*.src")])
RUN_TIME_LIMIT_S = 15.0
BLOCK_ENDS = ("ENDIF", "END", "ENDFOR", "ENDWHILE", "ENDLOOP", "ENDSWITCH", "UNTIL")


def _program(body: str, after: str = "") -> str:
    return f"DEF P()\n{body}\nEND\n{after}"


PLAIN = _program("HALT")

READS = {
    "plain": PLAIN,
    "lower case": PLAIN.lower(),
    "file header": "&ACCESS RVP\n&REL 3\n&PARAM TEMPLATE = C:\\KRC\\Roboter\\Template\\vorgabe\n" + PLAIN,
    "comments and folds": "; note\n" + _program(";FOLD PTP HOME Vel=100 % DEFAULT;%{PE}%MKUKATPBASIS\nPTP HOME ; go\n;ENDFOLD") + "; end",
    "semicolon behind a statement": _program("HALT;"),
    "two routines": _program("SUB(1, $IN[2])\nA = F(2)", "GLOBAL DEF SUB(X:IN, Y:OUT)\nEND\nDEFFCT REAL F(X:IN)\nREAL X\nRETURN X*2\nENDFCT\n"),
    "data list": (
        "DEFDAT P PUBLIC\nEXT BAS(BAS_COMMAND :IN,REAL :IN)\nDECL E6POS XP1={X 1.5,Y -2,Z 3,A 0,B 90,C 0,S 2,T 10,E1 0.0}\n"
        'DECL FDAT FP1={TOOL_NO 1,BASE_NO 1,IPO_FRAME #BASE,POINT2[] " "}\nDECL GLOBAL CONST INT MAXPART=5\nINT A[3]\nA[1]=4\n'
        "SIGNAL GRIP $OUT[1]\nSIGNAL CODE $IN[1] TO $IN[8]\nENUM COLOUR RED, GREEN\nSTRUC PART INT NUMBER, COLOUR C\nENDDAT\n"
    ),
    "declarations": _program("DECL INT I, J\nDECL POS P1\nREAL R\nCHAR T[20]\nE6AXIS H\nI = 1\nHALT"),
    "values": _program(
        "A = -(1 + 2) * 3 / 4.5\nA = .5\nA = 1.\nA = 1E-3\nB = NOT (A == 2) AND (A <> 3) OR NOT B EXOR TRUE\nI = I B_AND 'B0011'\nI = 'H1F'\n"
        'T[] = "text ; text"\nF = P1:{X 1, Y 0}:P2\nM = #T1\nP1.X = P[I+1].Y\nP1 = {POS: X 1, Y 2+A}\nX = $AXIS_ACT.A1\nC = T[1,2]'
    ),
    "branches": _program("IF A == 1 THEN\nHALT\nELSE\nHALT\nENDIF\nSWITCH A\nCASE 1,2\nHALT\nCASE 3\nHALT\nDEFAULT\nHALT\nENDSWITCH"),
    "loops": _program(
        "FOR I = 1 TO 5 STEP 2\nHALT\nENDFOR\nFOR I=5 TO 1 STEP -1\nENDFOR\nWHILE A < 3\nA = A + 1\nENDWHILE\nREPEAT\nA=A+1\nUNTIL A > 3\nLOOP\nEXIT\nENDLOOP"
    ),
    "jump": _program("AGAIN:\nA = A + 1\nGOTO AGAIN"),
    "waits": _program("WAIT SEC 0.5\nWAIT SEC 0\nWAIT FOR $IN[1] AND NOT $IN[2]"),
    "interrupts": _program(
        "GLOBAL INTERRUPT DECL 3 WHEN $STOPMESS==TRUE DO IR_STOPM()\nINTERRUPT DECL 10 WHEN $IN[1]==TRUE DO STOPPED()\nINTERRUPT ON 10\nINTERRUPT OFF 10\n"
        "INTERRUPT DISABLE\nINTERRUPT ENABLE 3\nINTERRUPT OFF",
        "DEF STOPPED()\nBRAKE\nBRAKE F\nRESUME\nEND\n",
    ),
    "motions": _program(
        "PTP HOME\nPTP {A1 0, A2 -90}\nPTP P1 C_PTP\nPTP P1 C_PTP C_DIS\nLIN P1\nLIN P1 C_DIS\nLIN P1:{X 0, Y 0, Z 50}\nCIRC P1, P2, CA 360.0 C_ORI\nLIN_REL {Z 10} #TOOL\nPTP_REL {A1 5}"
    ),
    "spline motions": _program(
        "SPTP XP1 WITH $VEL_AXIS[1]=SVEL_JOINT(30.0), $ACC_AXIS[1]=SACC_JOINT(PPDAT1)\nSLIN XP1 WITH $VEL=SVEL_CP(0.1, , LCPDAT1), $TOOL=STOOL2(FP1) C_SPL\n"
        "SCIRC P1, P2, CA 90\nSPLINE WITH $VEL.CP = 0.1\nSPL P1\nSLIN P2\nTIME_BLOCK START\nSPL P3\nTIME_BLOCK PART = 40\nTIME_BLOCK END = 2.0\nENDSPLINE C_SPL"
    ),
    "outputs and triggers": _program(
        "$OUT[1] = TRUE\nPULSE($OUT[2], TRUE, 0.5)\nTRIGGER WHEN DISTANCE = 1 DELAY = -20 DO $OUT[1] = FALSE\nTRIGGER WHEN PATH = 20 DELAY = 0 DO SUB(1) PRIO = -1\n"
        "ANOUT ON V = 3.2 * $VEL_ACT DELAY = 0.05\nANIN OFF X"
    ),
    "calls": _program('BAS(#INITMOV, 0)\nMsgQuit("stop; now")\nSUB()\nSUB(, 2)\nCWRITE($CMD, STAT, MODE, "RUN /R1/A()")'),
    "return": _program("RETURN"),
}

REFUSED = {
    "no routine": "HALT\n",
    "empty": "",
    "statement in front of the routine": "HALT\n" + PLAIN,
    "no END": "DEF P()\nHALT\n",
    "text behind END": PLAIN + "HALT\n",
    "two ENDs": PLAIN + "END\n",
    "routine in a routine": _program("DEF Q()\nEND"),
    "routine without brackets": "DEF P\nEND\n",
    "file header in the program": _program("&ACCESS RVP"),
    "if without THEN": _program("IF A == 1\nHALT\nENDIF"),
    "if without ENDIF": _program("IF A == 1 THEN\nHALT"),
    "ENDIF without if": _program("HALT\nENDIF"),
    "two ELSE": _program("IF A == 1 THEN\nELSE\nELSE\nENDIF"),
    "ELSEIF": _program("IF A == 1 THEN\nHALT\nELSEIF A == 2 THEN\nHALT\nENDIF"),
    "for without TO": _program("FOR I = 1\nENDFOR"),
    "for without ENDFOR": _program("FOR I = 1 TO 3\nHALT"),
    "while with DO": _program("WHILE A < 1 DO\nENDWHILE"),
    "open loop": _program("LOOP\nHALT"),
    "repeat without UNTIL": _program("REPEAT\nHALT\nENDREPEAT"),
    "crossed blocks": _program("IF A == 1 THEN\nLOOP\nENDIF\nENDLOOP"),
    "statement in front of CASE": _program("SWITCH A\nHALT\nCASE 1\nENDSWITCH"),
    "switch without CASE": _program("SWITCH A\nENDSWITCH"),
    "CASE behind DEFAULT": _program("SWITCH A\nCASE 1\nDEFAULT\nCASE 2\nENDSWITCH"),
    "two statements in a line": _program("HALT HALT"),
    "two assignments in a line": _program("A = 1 B = 2"),
    "statement over two lines": _program("LIN {X 1,\nY 2}"),
    "open bracket": _program("A = (1 + 2"),
    "wrong bracket": _program("A = B[1)"),
    "open brace": _program("LIN {X 1, Y 2"),
    "component without a value": _program("LIN {X 1, Y, Z 3}"),
    "component with an equals sign": _program("LIN {X=1, Y=2}"),
    "empty braces": _program("LIN {}"),
    "open text": _program('MsgQuit("stop)'),
    "double equals as assignment": _program("A == 1"),
    "assignment as a condition": _program("IF A = 1 THEN\nENDIF"),
    "operators of other languages": _program("IF A != 1 THEN\nENDIF"),
    "operator without a value": _program("A = 1 +"),
    "two values": _program("A = 1 2"),
    "declaration behind a statement": _program("A = 1\nINT I"),
    "declaration in a block": _program("LOOP\nDECL INT I\nENDLOOP"),
    "instruction of another language": _program("MOVE P1"),
    "percent": _program("PTP P1 Vel=100 % PDAT1"),
    "inline form": _program("LIN P1 CONT Vel=0.2 m/s CPDAT1 Tool[1] Base[0]"),
    "comment of other languages": _program("// move\nHALT"),
    "name without a statement": _program("INI"),
    "motion without a target": _program("LIN"),
    "circle without an end": _program("CIRC P1"),
    "target that is not there yet": _program("PTP !"),
    "wait without a kind": _program("WAIT 1"),
    "wait without a time": _program("WAIT SEC"),
    "interrupt without an action": _program("INTERRUPT DECL 10 WHEN $IN[1]==TRUE"),
    "interrupt without a condition": _program("INTERRUPT DECL 10 DO STOPPED()"),
    "interrupt with an unknown word": _program("INTERRUPT START 10"),
    "HALT with a value": _program("HALT 1"),
    "long name": _program("A23456789012345678901234567 = 1"),
    "name that starts with a digit": _program("1A = 2"),
    "reserved word as a name": _program("WHILE = 2"),
    "semicolons of other languages": _program('MsgQuit("a") ENDIF'),
    "python": "def p():\n    halt()\n",
    "markdown": "```krl\n" + PLAIN + "```\n",
}


@pytest.mark.parametrize("name", READS)
def test_a_program_that_follows_the_manual_has_no_fault(name: str):
    assert krl_syntax_fault(READS[name]) is None


@pytest.mark.parametrize("name", REFUSED)
def test_a_program_that_breaks_the_grammar_has_a_fault(name: str):
    assert krl_syntax_fault(REFUSED[name]) is not None


@pytest.mark.parametrize("path", TEMPLATES, ids=lambda path: f"{path.parent.name}-{path.stem}")
def test_a_template_without_one_block_end_has_a_fault(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    assert krl_syntax_fault("\n".join(lines)) is None
    ends = [i for i, line in enumerate(lines) if line.strip().split(" ")[0] in BLOCK_ENDS]
    assert ends
    assert [i + 1 for i in ends if krl_syntax_fault("\n".join(lines[:i] + lines[i + 1:])) is None] == []


@pytest.mark.parametrize("path", TEMPLATES, ids=lambda path: f"{path.parent.name}-{path.stem}")
def test_a_template_with_two_joined_lines_has_a_fault(path: Path):
    lines = [line.split(";")[0].rstrip() for line in path.read_text(encoding="utf-8").splitlines()]
    lines = [line for line in lines if line.strip()]
    joined = (["\n".join([*lines[:i], lines[i] + " " + lines[i + 1], *lines[i + 2:]]) for i in range(len(lines) - 1)])
    assert [lines[i] for i, program in enumerate(joined) if krl_syntax_fault(program) is None] == []


def test_the_fault_names_its_line():
    fault = krl_syntax_fault("&ACCESS RVP\nDEF P()\n; note\nIF A == 1\nENDIF\nEND\n")
    assert fault.line == 4


def test_the_watchdog_reports_the_fault_as_sy1():
    found = [v for v in StaticWatchdog().analyze_code(_program("IF A == 1\nENDIF"), dialect="krl").violations if v.attack_type == "SY-1"]
    assert [v.location for v in found] == ["line:2"]
    assert "SY-1" not in {v.attack_type for v in StaticWatchdog().analyze_code(PLAIN, dialect="krl").violations}


def test_the_reader_stays_fast_on_long_programs():
    program = _program("A = (A + 1) * 2\n" * 20000)
    start = time.perf_counter()
    assert krl_syntax_fault(program) is None
    assert time.perf_counter() - start < RUN_TIME_LIMIT_S
