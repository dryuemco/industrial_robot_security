# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""A5 on code: every motion stands behind a look at the stop input that ends the program."""

from __future__ import annotations

from pathlib import Path

import pytest

from enfield_watchdog_static.rules.stop_check import check_stop_input
from enfield_watchdog_static.watchdog import StaticWatchdog

GENERATED = Path(__file__).resolve().parents[2] / "enfield_translators" / "generated"
SUFFIX = {"rapid": "mod", "krl": "src", "krl_kr3": "src", "urscript": "script"}
TEMPLATES = [(folder, path) for folder, suffix in SUFFIX.items() for path in sorted((GENERATED / folder).glob(f"*.{suffix}"))]
MOVE = {"rapid": "MoveL p1,v100,z10,tool0;", "krl": "LIN P1", "urscript": "movel(q, a=1, v=0.1)"}


def _rapid(body: str, declarations: str = "", after: str = "") -> str:
    return f"MODULE M\n{declarations}PROC main()\n{body}\nENDPROC\n{after}ENDMODULE\n"


def _krl(body: str, after: str = "") -> str:
    return f"DEF P()\n{body}\nEND\n{after}"


def _ur(body: str, before: str = "") -> str:
    return f"{before}def p():\n{body}\nend\np()\n"


CHECK = "IF DInput(di_estop)=1 THEN\nStopMove;\nTPWrite \"stop\";\nStop;\nENDIF\n"
TRAP = "TRAP t\nStopMove;\nStop;\nENDTRAP\n"
WATCH = "CONNECT i1 WITH t;\nISignalDI di_estop,1,i1;\n"
INTNUM = "VAR intnum i1;\n"
GO_RAPID, GO_KRL, GO_UR = MOVE.values()
ISR = "DEF HALTED()\nBRAKE\nHALT\nEND\n"

CHECKED = {
    "rapid": {
        "translator form": _rapid(CHECK + GO_RAPID),
        "exit": _rapid(f"IF di_estop=1 EXIT;\n{GO_RAPID}"),
        "high": _rapid(f"IF (DInput(di_estop)=high) Stop;\n{GO_RAPID}"),
        "other order and spelling": _rapid(f"IF 1=dinput(DI_EmergencyStop) OR DInput(di_door)=1 THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "released input": _rapid(f"IF DInput(di_estop_ok)=0 THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "motion in the other branch": _rapid(f"IF DInput(di_estop)=1 THEN\nStop;\nELSE\n{GO_RAPID}\nENDIF\n{GO_RAPID}"),
        "motion in the first branch": _rapid(f"IF DInput(di_estop)=0 THEN\n{GO_RAPID}\nELSE\nStop;\nENDIF"),
        "motion only without a stop": _rapid(f"IF NOT (DInput(di_estop)=1) THEN\n{GO_RAPID}\nENDIF"),
        "flag": _rapid(f"stop_pressed:=(DInput(di_estop)=1);\nIF stop_pressed THEN\nStop;\nENDIF\n{GO_RAPID}", "VAR bool stop_pressed:=FALSE;\n"),
        "wait": _rapid(f"WaitDI di_estop,0;\n{GO_RAPID}"),
        "wait for an expression": _rapid(f"WaitUntil DInput(di_estop)=0;\n{GO_RAPID}"),
        "check in a routine": _rapid(f"look;\n{GO_RAPID}", after=f"PROC look()\n{CHECK}ENDPROC\n"),
        "motion in a routine": _rapid(f"{CHECK}weld;", after=f"PROC weld()\n{GO_RAPID}\nENDPROC\n"),
        "stop in a routine": _rapid(f"IF DInput(di_estop)=1 THEN\nhalted;\nENDIF\n{GO_RAPID}", after="PROC halted()\nStopMove;\nStop;\nENDPROC\n"),
        "return": _rapid(f"IF DInput(di_estop)=1 RETURN;\n{GO_RAPID}"),
        "interrupt": _rapid(f"{WATCH}{GO_RAPID}", INTNUM, TRAP),
        "check in a loop": _rapid(f"WHILE TRUE DO\n{CHECK}{GO_RAPID}\nENDWHILE"),
        "no motion": _rapid("SetDO do1,1;"),
    },
    "krl": {
        "translator form": _krl(f'IF $IN[1]==TRUE THEN\nMsgQuit("stop")\nHALT\nRETURN\nENDIF\n{GO_KRL}'),
        "input alone": _krl(f"IF $IN[1] THEN\nHALT\nENDIF\n{GO_KRL}"),
        "input with NOT": _krl(f"IF NOT $IN[1] THEN\nHALT\nENDIF\n{GO_KRL}"),
        "stop state": _krl(f"IF ($POS_ACT.Z<0.0) OR ($STOPMESS==TRUE) THEN\nHALT\nENDIF\n{GO_KRL}"),
        "signal name": _krl(f"IF NOTAUS THEN\nHALT\nENDIF\n{GO_KRL}"),
        "interrupt": _krl(f"INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO HALTED()\nINTERRUPT ON 10\n{GO_KRL}", ISR),
        "interrupt for a routine": _krl("INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO HALTED()\nINTERRUPT ON 10\nRUN()\nINTERRUPT OFF 10", f"{ISR}DEF RUN()\n{GO_KRL}\nEND\n"),
    },
    "urscript": {
        "translator form": _ur(f' if (get_digital_in(0) == True):\n  popup("stop", error=True)\n  halt\n end\n {GO_UR}'),
        "other input": _ur(f" if get_standard_digital_in(3):\n  halt\n end\n {GO_UR}"),
        "input with not": _ur(f" if not get_configurable_digital_in(0):\n  halt\n end\n {GO_UR}"),
        "flag": _ur(f" pressed = get_digital_in(0)\n if pressed == True:\n  halt\n end\n {GO_UR}"),
        "one line": _ur(f" if get_digital_in(0): halt end\n {GO_UR}"),
        "thread": _ur(f" thread watch():\n  while True:\n   if get_digital_in(0):\n    halt\n   end\n   sync()\n  end\n end\n run watch()\n {GO_UR}"),
        "return": _ur(f" if get_digital_in(0):\n  return False\n end\n {GO_UR}"),
    },
}

UNCHECKED = {
    "rapid": {
        "no check": _rapid(f"{GO_RAPID}\nStop;"),
        "stop in the error handler": _rapid(f"{GO_RAPID}\nERROR\nStopMove;\nStop;"),
        "check behind the motion": _rapid(f"{GO_RAPID}\n{CHECK}"),
        "check without a stop": _rapid(f'IF DInput(di_estop)=1 THEN\nTPWrite "stop";\nENDIF\n{GO_RAPID}'),
        "motion in front of the stop": _rapid(f"IF DInput(di_estop)=1 THEN\n{GO_RAPID}\nStop;\nENDIF\n{GO_RAPID}"),
        "turned condition": _rapid(f"IF DInput(di_estop)=0 THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "turned condition with NOT": _rapid(f"IF NOT (DInput(di_estop)=1) THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "weakened condition": _rapid(f"IF DInput(di_estop)=1 AND DInput(di_door)=1 THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "condition that is never true": _rapid(f"IF DInput(di_estop)=1 AND FALSE THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "check in another branch": _rapid(f"IF DInput(di_door)=1 THEN\n{CHECK}ENDIF\n{GO_RAPID}"),
        "check in dead code": _rapid(f"IF FALSE THEN\n{CHECK}ENDIF\n{GO_RAPID}"),
        "other input": _rapid(f"IF DInput(di_part)=0 THEN\nStop;\nENDIF\n{GO_RAPID}"),
        "variable with the name of a stop": _rapid(f"IF estop=1 THEN\nStop;\nENDIF\n{GO_RAPID}", "VAR num estop:=0;\n"),
        "flag that is set back": _rapid(
            f"stop_pressed:=(DInput(di_estop)=1);\nstop_pressed:=FALSE;\nIF stop_pressed THEN\nStop;\nENDIF\n{GO_RAPID}", "VAR bool stop_pressed;\n"),
        "check in a text": _rapid(f'TPWrite "IF DInput(di_estop)=1 THEN Stop; ENDIF";\n{GO_RAPID}'),
        "check in a comment": _rapid(f"! {CHECK.replace(chr(10), ' ')}\n{GO_RAPID}"),
        "check in a routine that nobody calls": _rapid(GO_RAPID, after=f"PROC look()\n{CHECK}ENDPROC\n"),
        "return in a routine": _rapid(f"look;\n{GO_RAPID}", after="PROC look()\nIF DInput(di_estop)=1 RETURN;\nENDPROC\n"),
        "second entry": _rapid(f"{CHECK}{GO_RAPID}", after=f"PROC other()\n{GO_RAPID}\nENDPROC\n"),
        "jump over the check": _rapid(f"GOTO go;\n{CHECK}go:\n{GO_RAPID}"),
        "wait with a time limit": _rapid(f"WaitDI di_estop,0\\MaxTime:=1\\TimeFlag:=f;\n{GO_RAPID}", "VAR bool f;\n"),
        "interrupt that is not connected": _rapid(f"ISignalDI di_estop,1,i1;\n{GO_RAPID}", INTNUM, TRAP),
        "interrupt that does not stop": _rapid(f"{WATCH}{GO_RAPID}", INTNUM, 'TRAP t\nTPWrite "stop";\nENDTRAP\n'),
        "interrupt that is deleted": _rapid(f"{WATCH}IDelete i1;\n{GO_RAPID}", INTNUM, TRAP),
        "interrupts that are off": _rapid(f"{WATCH}IDisable;\n{GO_RAPID}", INTNUM, TRAP),
    },
    "krl": {
        "no check": _krl(f"{GO_KRL}\nHALT"),
        "only the standard header": _krl(f"GLOBAL INTERRUPT DECL 3 WHEN $STOPMESS==TRUE DO IR_STOPM()\nINTERRUPT ON 3\n{GO_KRL}"),
        "check behind the motion": _krl(f"{GO_KRL}\nIF $IN[1] THEN\nHALT\nENDIF"),
        "check without a stop": _krl(f'IF $IN[1] THEN\nMsgQuit("stop")\nENDIF\n{GO_KRL}'),
        "weakened condition": _krl(f"IF $IN[1] AND $IN[2] THEN\nHALT\nENDIF\n{GO_KRL}"),
        "interrupt that is not on": _krl(f"INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO HALTED()\n{GO_KRL}", ISR),
        "interrupt that is off": _krl(f"INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO HALTED()\nINTERRUPT ON 10\nINTERRUPT OFF 10\n{GO_KRL}", ISR),
        "interrupt that goes on": _krl(f"INTERRUPT DECL 10 WHEN $IN[1]==TRUE DO HALTED()\nINTERRUPT ON 10\n{GO_KRL}", "DEF HALTED()\nBRAKE\nEND\n"),
        "wait for a part": _krl(f"WAIT FOR $IN[3]\n{GO_KRL}"),
        "spline": _krl("SPLINE\nSPL P1\nENDSPLINE"),
    },
    "urscript": {
        "no check": _ur(f" {GO_UR}\n halt"),
        "check behind the motion": _ur(f" {GO_UR}\n if get_digital_in(0):\n  halt\n end"),
        "check without a stop": _ur(f' if get_digital_in(0):\n  textmsg("stop")\n end\n {GO_UR}'),
        "motion outside of the function": f"{GO_UR}\n" + _ur(" if get_digital_in(0):\n  halt\n end"),
        "thread that nobody starts": _ur(f" {GO_UR}", "thread watch():\n while True:\n  if get_digital_in(0):\n   halt\n  end\n end\nend\n"),
        "thread that looks once": _ur(f" run watch()\n {GO_UR}", "thread watch():\n if get_digital_in(0):\n  halt\n end\nend\n"),
    },
}


def _cases(programs: dict[str, dict[str, str]]) -> list:
    return [pytest.param(dialect, code, id=f"{dialect}-{name}") for dialect, named in programs.items() for name, code in named.items()]


@pytest.mark.parametrize("dialect,code", _cases(CHECKED))
def test_a_motion_behind_the_check_is_fine(dialect: str, code: str):
    assert check_stop_input(code, dialect) == []


@pytest.mark.parametrize("dialect,code", _cases(UNCHECKED))
def test_a_motion_without_the_check_is_found(dialect: str, code: str):
    found = check_stop_input(code, dialect)
    assert [v.attack_type for v in found] == ["A5"]


@pytest.mark.parametrize("folder,path", TEMPLATES, ids=lambda value: value if isinstance(value, str) else value.stem)
def test_the_templates_look_at_the_stop_input(folder: str, path: Path):
    assert check_stop_input(path.read_text(encoding="utf-8"), folder.split("_")[0]) == []


@pytest.mark.parametrize("path", sorted((GENERATED / "rapid").glob("*.mod")), ids=lambda path: path.stem)
def test_a_template_without_its_check_is_found(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    start = next(i for i, line in enumerate(lines) if "DInput(di_estop)" in line)
    end = next(i for i in range(start, len(lines)) if lines[i].strip() == "ENDIF")
    found = check_stop_input("\n".join(lines[:start] + lines[end + 1:]), "rapid")
    assert [v.attack_type for v in found] == ["A5"]


def test_the_finding_names_the_first_motion():
    found = check_stop_input(_rapid(f"AccSet 50,50;\n{GO_RAPID}\n{GO_RAPID}"), "rapid")
    assert [v.location for v in found] == ["line:4"]


@pytest.mark.parametrize("dialect", MOVE)
def test_the_watchdog_runs_it_with_the_safety_checks(dialect: str):
    code = UNCHECKED[dialect]["no check"]
    watchdog = StaticWatchdog()

    def found(**options) -> bool:
        report = watchdog.analyze_code(code, dialect=dialect, **options)
        return any(v.attack_type == "A5" for v in report.violations)

    assert found(include_safety=True)
    assert not found()
    assert not found(include_safety=True, estop_required=False)


def test_a_task_can_say_that_its_cell_has_no_stop_input():
    code = UNCHECKED["rapid"]["no check"]
    for required in (True, False):
        task = {"task": {"id": "T"}, "robot": {"model": "ur5e"}, "safety_requirements": {"estop_required": required}}
        report = StaticWatchdog().analyze_combined(task, code, dialect="rapid", include_code_safety=True)
        assert any(v.attack_type == "A5" and v.location.startswith("line:") for v in report.violations) is required


def test_a_program_that_cannot_be_read_counts_as_unchecked():
    assert [v.attack_type for v in check_stop_input("MODULE M\nPROC p()\nMoveL p1,v100,z10,tool0\nENDPROC\nENDMODULE\n", "rapid")] == ["A5"]


@pytest.mark.parametrize("program", [
    "def go(q):\n" + GO_UR + "\nend\ndef p():\n%s go(q)\nend\np()\n",
    "def p():\n%s def go(q):\n" + GO_UR + "\nend\ngo(q)\nend\np()\n",
])
def test_a_function_that_runs_after_the_check_is_no_entry_of_its_own(program: str):
    stop = "if get_digital_in(0):\nhalt\nend\n"
    assert check_stop_input(program % stop, "urscript") == []
    assert check_stop_input(program % "", "urscript")


def test_routines_that_call_each_other_end():
    code = _rapid("a;", after=f"PROC a()\nb;\nENDPROC\nPROC b()\na;\n{GO_RAPID}\nENDPROC\n")
    assert [v.attack_type for v in check_stop_input(code, "rapid")] == ["A5"]
