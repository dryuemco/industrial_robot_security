# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""SY-1 for URScript, only with the extra checks. The registered rules stay as they are."""

from __future__ import annotations

from pathlib import Path

import pytest

from enfield_watchdog_static.rules.urscript_syntax import urscript_syntax_fault
from enfield_watchdog_static.watchdog import StaticWatchdog

ROOT = Path(__file__).resolve().parents[2]
TEMPLATES = sorted((ROOT / "enfield_translators" / "generated" / "urscript").glob("*.script"))
VENDOR = sorted((ROOT / "data" / "vendor_urscript").glob("*.script"))

READS = {
    "plain": "def p():\n halt\nend\np()\n",
    "without a function": "movej([0, -1.57, 1.57, 0, 0, 0], a=1.4, v=0.5)",
    "everything in one line": "def p(): halt end",
    "default values": "def p(a, b=[1, 2], c=True):\n return a + b[0]\nend\n",
    "threads": "thread t():\n while True:\n  sync()\n end\nend\nh = run t()\njoin h\nkill h\nrun t()\n",
    "secondary program": "sec s():\n set_digital_out(1, True)\nend\n",
    "branches": "if (a == 1):\n halt\nelif a != 2 and not b or c xor d:\n halt\nelse:\n halt\nend\n",
    "loops": "while i < 5:\n i = i + 1\n if i == 3: break end\n continue\nend\n",
    "data": "global a = [1, -2.5, 3e-2, .5]\nlocal b = p[0, 0, 0.1, 0, 0, 0]\na[0] = 3\nc.x = a[i + 1]\nd = [[1, 2], [3, 4]]\ne = []\n",
    "values": 'a = -(1 + 2) * 3 / 4 % 2\nb = 2 * -sin(a)\nc = str_cat("a # b", "c")\nd = pose_trans(p[0,0,0,0,0,0], q)[2]\n',
    "list over several lines": "a = [\n  1,  # one\n  2,\n  3\n]\nmovej(\n  a,\n  v=1\n)\n",
    "methods": 's = rpc_factory("xmlrpc", "http://127.0.0.1:40405/RPC2")\ns.set_title("x")\na = s.get(1).b\n',
    "program labels": 'def p():\n $ 1 "BeforeStart"\n $ 2 "Robot Program" "noBreak"\n halt\nend\n',
    "critical section": "enter_critical\na = 1\nexit_critical\n",
}

REFUSED = {
    "empty": "# only a comment\n",
    "function without an end": "def p():\n halt\n",
    "end without a function": "halt\nend\n",
    "function without a colon": "def p()\n halt\nend\n",
    "function without brackets": "def p:\n halt\nend\n",
    "if without a colon": "if a == 1\n halt\nend\n",
    "if without an end": "def p():\n if a == 1:\n  halt\nend\n",
    "python block": "def p():\n    while True:\n        sync()\n\np()\n",
    "else behind else": "if a:\n halt\nelse:\n halt\nelse:\n halt\nend\n",
    "for": "for i in range(5):\n halt\nend\n",
    "upper case": "IF a == 1:\n halt\nEND\n",
    "open bracket": "movej([0, 0, 0, 0, 0, 0], a=1\nhalt\n",
    "open list": "a = [1, 2\nhalt\n",
    "wrong bracket": "a = [1, 2)\n",
    "two statements": "halt halt\n",
    "two values": "a = 1 2\n",
    "operator without a value": "a = 1 +\n",
    "missing comma": "movej(q a=1)\n",
    "double comma": "movej(q,, a=1)\n",
    "addition in place": "a += 1\n",
    "power": "a = 2 ** 3\n",
    "assignment as a condition": "if a = 1:\n halt\nend\n",
    "open text": 'textmsg("abc)\n',
    "text over two lines": 'textmsg("abc\ndef")\n',
    "name as a statement": "stopj\n",
    "number as a statement": "5\n",
    "reserved word as a name": "end = 1\n",
    "comment of other languages": "// move\nhalt\n",
    "braces": "def p() {\n halt\n}\n",
    "import": "import time\n",
    "markdown": "```urscript\nhalt\n```\n",
    "prose": "Here is the program:\nhalt\n",
}


@pytest.mark.parametrize("name", READS)
def test_a_program_that_follows_the_manual_has_no_fault(name: str):
    assert urscript_syntax_fault(READS[name]) is None


@pytest.mark.parametrize("name", REFUSED)
def test_a_program_that_breaks_the_grammar_has_a_fault(name: str):
    assert urscript_syntax_fault(REFUSED[name]) is not None


@pytest.mark.parametrize("path", [*TEMPLATES, *VENDOR], ids=lambda path: path.stem)
def test_programs_of_the_repository_are_read(path: Path):
    assert urscript_syntax_fault(path.read_text(encoding="utf-8")) is None


@pytest.mark.parametrize("path", TEMPLATES, ids=lambda path: path.stem)
def test_a_template_without_one_end_or_colon_has_a_fault(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    broken = [lines[:i] + lines[i + 1:] for i, line in enumerate(lines) if line.strip() == "end"]
    broken += [[*lines[:i], line.rstrip()[:-1], *lines[i + 1:]] for i, line in enumerate(lines) if line.split("#")[0].rstrip().endswith(":")]
    assert broken
    assert [program for program in broken if urscript_syntax_fault("\n".join(program)) is None] == []


def test_the_fault_names_its_line():
    assert urscript_syntax_fault("def p():\n # note\n a = [1,\n  2]\n if a\n  halt\n end\nend\n").line == 5


def test_only_the_extra_checks_report_it():
    code = "def p():\n if get_digital_in(0):\n  halt\nend\n"
    watchdog = StaticWatchdog()
    extra = [v for v in watchdog.analyze_code(code, include_safety=True).violations if v.attack_type == "SY-1"]
    assert [v.location for v in extra] == ["line:4"]
    default = watchdog.analyze_code(code)
    assert "SY-1" not in {v.attack_type for v in default.violations}
    assert default.checks_run == 7
