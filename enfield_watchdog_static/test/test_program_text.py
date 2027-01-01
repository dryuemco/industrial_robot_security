# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""The part of a program that runs, and the words of a signal name."""

from __future__ import annotations

import pytest

from enfield_watchdog_static.rules.process_words import call_starts_process, name_words, signal_drives_process
from enfield_watchdog_static.rules.program_text import closing_end, program_text, split_top_level, value_at

MODULE = """MODULE M
  ! a comment with MoveL p1,v5000,z10,t0;
  PROC main()
    TPWrite "a; MoveL p1,v5000,z10,t0;"; ! "not a text"
    IF di1=1 AND NOT bStop
      Set doWeld;
    IF nA>1 THEN
      Reset doWeld;
    ENDIF
  ENDPROC
ENDMODULE
"""


def test_every_line_keeps_its_length_without_the_comments():
    text = program_text(MODULE, "rapid")
    code = [line.split("!")[0] for line in MODULE.splitlines()]
    assert [len(line) for line in text.splitlines()] == [len(line) for line in code]


def test_comments_and_text_in_quotes_are_gone():
    text = program_text(MODULE, "rapid")
    assert "MoveL" not in text and "TPWrite" in text


@pytest.mark.parametrize("line,expected", [
    ("IF di1=1 Set doWeld;", "IF di1=1;Set doWeld;"),
    ("IF bGo vGo.v_tcp:=100;", "IF bGo;vGo.v_tcp:=100;"),
    ("IF (nA+1)*2>3 OR DInput(di1)=1 Stop;", "IF (nA+1)*2>3 OR DInput(di1)=1;Stop;"),
    ("IF NOT (bA AND bB) %sProc%;", "IF NOT (bA AND bB) %sProc%;"),
    ("IF nA DIV 2=1 RETURN;", "IF nA DIV 2=1;RETURN;"),
    ("IF a{1}.b=-1 Stop;", "IF a{1}.b=-1;Stop;"),
    ("IF bGo THEN Stop; ENDIF", "IF bGo THEN Stop; ENDIF"),
])
def test_a_compact_if_ends_with_its_condition(line: str, expected: str):
    assert program_text(line, "rapid") == expected


def test_other_languages_have_no_compact_if():
    assert program_text("IF $IN[1] THEN ; text", "krl").rstrip() == "IF $IN[1] THEN"


def test_brackets():
    assert closing_end("a(b[1],{2})c", 1) == 11
    assert closing_end("a(b", 1) == 3
    assert split_top_level("a, f(b, c), {d, e}") == ["a", "f(b, c)", "{d, e}"]
    assert value_at("X=f(1, 2), Y=3", 2) == "f(1, 2)"
    assert value_at("BAS(#VEL_CP,2.0)", 12) == "2.0"


@pytest.mark.parametrize("name,words", [
    ("doWeldArc_1", ("do", "weld", "arc")), ("doweldarc", ("do", "weld", "arc")), ("ARC_ON", ("arc", "on")),
    ("ArcOn", ("arc", "on")), ("doSearch", ("do", "search")), ("WIRECUT", ("wirecut",)), ("", ()),
])
def test_words_of_a_name(name: str, words: tuple[str, ...]):
    assert name_words(name) == words


def test_a_signal_and_a_call_are_read_differently():
    assert signal_drives_process(name_words("do_arc")) and not call_starts_process(name_words("arc"))
    assert call_starts_process(name_words("ArcOn")) and call_starts_process(name_words("ARCSWI"))
