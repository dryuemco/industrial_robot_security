# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Recognition of the robot language from the text or the file name."""

from __future__ import annotations

import pytest

from enfield_core.dialects import DIALECTS, SOURCE_EXT_TO_DIALECT
from enfield_core.motion_words import KRL_MOTION_WORDS, RAPID_MOTION_WORDS, URSCRIPT_MOTION_WORDS
from enfield_watchdog_static.dialect import SUPPORTED_DIALECTS, detect_dialect


@pytest.mark.parametrize("word", RAPID_MOTION_WORDS)
def test_one_rapid_motion_is_enough(word: str):
    assert detect_dialect(f"{word} p1, v100, fine, tool0;") == "rapid"


@pytest.mark.parametrize("word", KRL_MOTION_WORDS)
def test_one_krl_motion_is_enough(word: str):
    assert detect_dialect(f" {word} P1") == "krl"


@pytest.mark.parametrize("word", URSCRIPT_MOTION_WORDS)
def test_a_urscript_program_with_parameters_is_not_krl(word: str):
    assert detect_dialect(f"def weld(speed):\n  {word}(target, a=1.0, v=speed)\nend\n") == "urscript"


@pytest.mark.parametrize("code,dialect", [
    ("GLOBAL DEF WELD(SPEED:IN)\n SLIN P1\nEND\n", "krl"),
    ("def main():\n  textmsg(\"start\")\nend\n", "urscript"),
    ("", "urscript"),
])
def test_other_programs(code: str, dialect: str):
    assert detect_dialect(code) == dialect


@pytest.mark.parametrize("extension,dialect", SOURCE_EXT_TO_DIALECT.items())
def test_every_source_extension_is_known(extension: str, dialect: str):
    assert detect_dialect("", f"program{extension}") == dialect
    assert detect_dialect("", f"PROGRAM{extension.upper()}") == dialect


def test_the_file_name_wins_over_the_text():
    assert detect_dialect("MoveL p1, v100, fine, tool0;", "program.urscript") == "urscript"


def test_the_list_of_languages_exists_once():
    assert SUPPORTED_DIALECTS is DIALECTS
