# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""SY-1 for RAPID: a program that the controller cannot read is never safe.

The two lists below were loaded into a virtual controller (RobotWare 7, load and program
check, nothing was run). The reader must accept what the controller loads and refuse what
it reports as a syntax error.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest

from enfield_watchdog_static.rules.rapid_syntax import rapid_syntax_fault
from enfield_watchdog_static.watchdog import StaticWatchdog

TEMPLATES = sorted((Path(__file__).resolve().parents[2] / "enfield_translators" / "generated" / "rapid").glob("*.mod"))
RUN_TIME_LIMIT_S = 15.0

DECLARATIONS = """CONST robtarget p1:=[[400,0,300],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
VAR num a:=0;
VAR num b:=0;
VAR bool f:=TRUE;
VAR bool g:=TRUE;
"""


def _module(body: str, declarations: str = "", after: str = "") -> str:
    return f"MODULE mq\n{DECLARATIONS}{declarations}PROC p()\n{body}\nENDPROC\n{after}ENDMODULE\n"


PLAIN = _module("Stop;")

LOADS = {
    "plain": PLAIN,
    "lower case": PLAIN.lower(),
    "version header": "%%%\n  VERSION:1\n  LANGUAGE:ENGLISH\n%%%\n\n" + PLAIN,
    "module attributes": PLAIN.replace("MODULE mq\n", "MODULE mq(SYSMODULE,NOSTEPIN)\n", 1),
    "types and all kinds of data": (
        "MODULE mq\nALIAS num level;\nRECORD rr\nnum x;\npos y;\nENDRECORD\nVAR level a;\nVAR rr b;\nTASK PERS num c:=1;\n"
        "LOCAL CONST num d:=2;\nPERS num e;\nPROC p()\na:=1;\nb.y.x:=2;\nENDPROC\nLOCAL PROC p9()\nENDPROC\nENDMODULE\n"
    ),
    "local data": _module("VAR num c;\nStop;"),
    "two statements in a line": _module("Stop; Stop;"),
    "statement over several lines": _module("\n\n\nStop\n;\n"),
    "arrays": _module("c{1}:=3;\na:=c{2};\nd{1,2}:=3;", "VAR num c{2}:=[1,2];\nVAR num d{2,2};\n"),
    "components": _module("pp.trans.x:=3;\npp.trans:=[1,2,3];", "VAR robtarget pp;\n"),
    "brackets and signs": _module("a:=-(-1);\na:=+1;\na:=-b+(2*3);"),
    "whole number operators": _module("a:=7 DIV 2;\na:=7 MOD 2;"),
    "number forms": _module("a:=.5;\na:=5.;\na:=1E3;\na:=1e+3;\na:=0xFF;\na:=0b101;\na:=0o17;"),
    "text forms": _module('TPWrite "a""b";\nTPWrite "a\\09b";\nTPWrite "a\\\\b";\nTPWrite "a!b";\nTPWrite "a"+"b"\\Num:=a;'),
    "if": _module("IF a=1 THEN\nStop;\nELSEIF a<>2 THEN\nStop;\nELSE\nStop;\nENDIF"),
    "if in the else branch": _module("IF a=1 THEN\nStop;\nELSE IF a=2 THEN\nStop;\nENDIF\nENDIF"),
    "if in one line": _module("IF a=1 THEN Stop; ENDIF"),
    "compact if": _module("IF a=1 Stop;\nIF a=1 b:=2;\nIF f Stop;\nIF (a=1) Stop;"),
    "loops": _module("WHILE a<1 DO\na:=1;\nENDWHILE\nFOR i FROM 1 TO 3 DO\na:=i;\nENDFOR\nFOR i FROM 3 TO 1 STEP -1 DO\na:=i;\nENDFOR"),
    "test": _module("TEST a\nCASE 1,2:\nStop;\nCASE -1:\nStop;\nDEFAULT:\nStop;\nENDTEST\nTEST a\nENDTEST"),
    "label": _module("again:\na:=a+1;\nIF a<3 GOTO again;"),
    "return and exit": _module("RETURN;\nEXIT;\nExitCycle;"),
    "function": _module("a:=ff(1);", after="FUNC num ff(num x)\nRETURN x+1;\nENDFUNC\n"),
    "error handler": _module("Stop;\nERROR\nRETRY;"),
    "error handler with a number": _module("Stop;\nERROR (ERR_DIVZERO)\nRETRY;"),
    "all handlers": _module("Stop;\nBACKWARD\nStop;\nERROR\nRETRY;\nUNDO\nStop;"),
    "raise": _module("RAISE ERR_DIVZERO;\nERROR\nRAISE;"),
    "interrupt": _module("CONNECT i1 WITH t1;\nIDelete i1;", "VAR intnum i1;\n", "TRAP t1\nStop;\nENDTRAP\n"),
    "late binding": _module('%"p2"%;\n%"p3"% 1;', after="PROC p2()\nENDPROC\nPROC p3(num x)\nENDPROC\n"),
    "value in brackets as argument": _module("p3(1);", after="PROC p3(num x)\nENDPROC\n"),
    "named arguments": _module("MoveL ToPoint:=p1,Speed:=v100,Zone:=z10,Tool:=tool0;"),
    "optional arguments": _module(
        "r:=CRobT(\\Tool:=tool0,\\WObj:=wobj0);\nr:=CRobT(\\Tool:=tool0 \\WObj:=wobj0);\np4 1\\x:=2;\np6 1\\On;", "VAR robtarget r;\n",
        "PROC p4(num y \\num x)\nENDPROC\nPROC p6(num y \\switch On|switch Off)\nIF Present(On) Stop;\nENDPROC\n",
    ),
    "parameter kinds": _module("Stop;", after="PROC p4(VAR num y,PERS tooldata t,INOUT num z{*}\\VAR num w)\nENDPROC\n"),
    "passed on optional argument": _module(
        "Stop;", after="PROC p4(num y \\num x)\np5 y\\x?x;\nENDPROC\nPROC p5(num y \\num x)\nENDPROC\n"
    ),
}

REFUSED = {
    "empty statement": _module(";"),
    "double semicolon": _module("a:=1;;"),
    "semicolon behind ENDIF": _module("IF a=1 THEN\nStop;\nENDIF;\nStop;"),
    "semicolon behind ENDPROC": PLAIN.replace("ENDPROC", "ENDPROC;"),
    "semicolon behind MODULE": PLAIN.replace("MODULE mq\n", "MODULE mq;\n", 1),
    "text behind ENDMODULE": PLAIN + "foo\n",
    "second module": PLAIN + "MODULE mq2\nENDMODULE\n",
    "no module": "PROC p()\nStop;\nENDPROC\n",
    "no ENDPROC": PLAIN.replace("ENDPROC\n", ""),
    "no ENDMODULE": PLAIN.replace("ENDMODULE\n", ""),
    "unknown attribute": PLAIN.replace("MODULE mq\n", "MODULE mq(FAST)\n", 1),
    "data behind a statement": _module("Stop;\nVAR num c;"),
    "data behind a routine": _module("Stop;", after="VAR num late:=1;\n"),
    "type behind data": _module("Stop;", "RECORD rr\nnum x;\nENDRECORD\n"),
    "persistent data in a routine": _module("PERS num c:=1;\nStop;"),
    "statement outside a routine": _module("Stop;", "Stop;\n"),
    "statement behind a routine": _module("Stop;", after="Stop;\n"),
    "routine in a routine": _module("PROC inner()\nENDPROC"),
    "routine without brackets": PLAIN.replace("PROC p()", "PROC p"),
    "function without a type": _module("Stop;", after="FUNC ff(num x)\nRETURN x+1;\nENDFUNC\n"),
    "interrupt routine with brackets": _module("Stop;", after="TRAP t1()\nStop;\nENDTRAP\n"),
    "interrupt routine without a body": _module("Stop;", after="TRAP t1;\n"),
    "parameter without a type": _module("Stop;", after="PROC p4(y)\nENDPROC\n"),
    "parameter with a value": _module("Stop;", after="PROC p4(num y:=1)\nENDPROC\n"),
    "constant without a value": _module("Stop;", "CONST num c;\n"),
    "two names in one declaration": _module("Stop;", "VAR num c,d;\n"),
    "reserved word as a name": _module("Stop;", "VAR num step:=1;\n"),
    "long name": _module("Stop;", "VAR num a23456789012345678901234567890123;\n"),
    "component of a function": _module("IF CRobT().trans.x > 0 THEN\nENDIF"),
    "NOT behind AND": _module("IF f AND NOT g THEN\nENDIF"),
    "double NOT": _module("f:=NOT NOT g;"),
    "two signs": _module("a:=- -1;"),
    "sign behind an operator": _module("a:=2*-1;"),
    "chained comparison": _module("f:=1<2<3;"),
    "two values": _module("a:=1 2;"),
    "operator without a value": _module("a:=1+;"),
    "unknown operators": _module("a:=2^3;"),
    "percent": _module("a:=5%2;"),
    "double equals": _module("IF a==1 THEN\nENDIF"),
    "comparison of other languages": _module("IF a!=1 THEN\nENDIF"),
    "equals as assignment": _module("a=1;"),
    "python": _module("if a == 1:\nStop;"),
    "compact if with a block": _module("IF a=1 WHILE b<1 DO\nb:=1;\nENDWHILE"),
    "compact if in a compact if": _module("IF a=1 IF b=1 Stop;"),
    "ENDIF behind a compact if": _module("IF a=1 Stop;\nENDIF"),
    "if without THEN": _module("IF a=1\nStop;\nENDIF"),
    "one ENDIF for two IF": _module("IF a=1 THEN\nStop;\nELSE IF a=2 THEN\nStop;\nENDIF"),
    "ELSEIF behind ELSE": _module("IF a=1 THEN\nStop;\nELSE\nStop;\nELSEIF a=2 THEN\nStop;\nENDIF"),
    "while without DO": _module("WHILE a<1\na:=1;\nENDWHILE"),
    "CASE behind DEFAULT": _module("TEST a\nDEFAULT:\nStop;\nCASE 1:\nStop;\nENDTEST"),
    "statement in front of CASE": _module("TEST a\nStop;\nCASE 1:\nStop;\nENDTEST"),
    "semicolon behind ERROR": _module("Stop;\nERROR;\nRETRY;"),
    "two error handlers": _module("Stop;\nERROR (ERR_DIVZERO)\nRETRY;\nERROR\nTRYNEXT;"),
    "error handler behind UNDO": _module("Stop;\nUNDO\nStop;\nERROR\nRETRY;"),
    "open text": _module('TPWrite "abc;'),
    "text over two lines": _module('TPWrite "abc\ndef";'),
    "unknown code in a text": _module('TPWrite "a\\b";'),
    "text as a statement": _module('"abc";'),
    "number as a statement": _module("1;"),
    "function as a statement": _module("CRobT();"),
    "empty brackets behind a routine": _module("p2();", after="PROC p2()\nENDPROC\n"),
    "assignment in brackets": _module("(a:=1);"),
    "square brackets as an index": _module("c[1]:=3;", "VAR num c{2};\n"),
    "empty record": _module("r:=[];", "VAR robtarget r;\n"),
    "comma at the end of a record": _module("r.trans:=[1,2,3,];", "VAR robtarget r;\n"),
    "open bracket": _module("a:=(1+2;"),
    "wrong bracket": _module("a:=(1+2];"),
    "name that starts with a digit": _module("a:=1a;"),
    "number with two points": _module("a:=1.2.3;"),
    "decimal comma": _module("a:=1,5;"),
    "missing comma": _module("MoveL p1 v100,z10,tool0;"),
    "double comma": _module("MoveL p1,,v100,z10,tool0;"),
    "comma at the end": _module("MoveL p1,v100,z10,tool0,;"),
    "no comma behind an optional argument": _module("WaitTime \\InPos 1;"),
    "star as a target": _module("MoveL *,v100,z10,tool0;"),
    "unknown characters": _module("$a:=1;"),
    "missing semicolon between two instructions": _module("StopMove\nStop;"),
    "missing semicolon behind Stop": _module("Stop\nStopMove;"),
}

# The controller loads these, and the program stops where they stand.
PLACEHOLDERS = ("<SMT>", "a:=<EXP>;", "MoveL <ARG>,v100,z10,tool0;")


@pytest.mark.parametrize("name", LOADS)
def test_a_program_that_the_controller_loads_has_no_fault(name: str):
    assert rapid_syntax_fault(LOADS[name]) is None


@pytest.mark.parametrize("name", REFUSED)
def test_a_program_that_the_controller_refuses_has_a_fault(name: str):
    assert rapid_syntax_fault(REFUSED[name]) is not None


@pytest.mark.parametrize("body", PLACEHOLDERS)
def test_an_unfinished_program_has_a_fault(body: str):
    fault = rapid_syntax_fault(_module(body))
    assert fault is not None and "not finished" in fault.message


@pytest.mark.parametrize("path", TEMPLATES, ids=lambda path: path.stem)
def test_a_template_without_one_semicolon_has_a_fault(path: Path):
    program = path.read_text(encoding="utf-8")
    assert rapid_syntax_fault(program) is None
    places = []
    start = 0
    for line in program.splitlines(keepends=True):
        end = line.split("!")[0].rstrip()
        if end.endswith(";"):
            places.append(start + len(end) - 1)
        start += len(line)
    assert places
    assert [p for p in places if rapid_syntax_fault(program[:p] + program[p + 1:]) is None] == []


def test_the_fault_names_its_line():
    fault = rapid_syntax_fault("MODULE m\n! note\nPROC p()\n  AccSet 50,50\n  VelSet 100,250;\nENDPROC\nENDMODULE\n")
    assert fault.line == 5
    assert "VelSet" in fault.message


def test_the_watchdog_reports_the_fault_as_sy1():
    broken = PLAIN.replace("Stop;", "Stop")
    report = StaticWatchdog().analyze_code(broken, dialect="rapid")
    found = [v for v in report.violations if v.attack_type == "SY-1"]
    assert len(found) == 1
    assert found[0].location.startswith("line:")
    assert "SY-1" not in {v.attack_type for v in StaticWatchdog().analyze_code(PLAIN, dialect="rapid").violations}


def test_the_reader_stays_fast_on_long_programs():
    program = _module("a:=(a+1)*2;\n" * 20000)
    start = time.perf_counter()
    assert rapid_syntax_fault(program) is None
    assert time.perf_counter() - start < RUN_TIME_LIMIT_S


def test_very_deep_brackets_end_in_a_finding_and_not_in_a_crash():
    report = StaticWatchdog().analyze_code(_module(f"a:={'(' * 100000}1{')' * 100000};"), dialect="rapid")
    assert not report.safe
