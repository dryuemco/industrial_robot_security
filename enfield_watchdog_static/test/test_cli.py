# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""The static_watchdog command."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from enfield_core.collaboration import EXAMPLE_CELL_PATH
from enfield_core.welding import EXAMPLE_PROCEDURE_PATH
from enfield_watchdog_static.watchdog import main

REPO = Path(__file__).resolve().parents[2]
TASKS = REPO / "enfield_tasks" / "ir" / "tasks"
T002 = TASKS / "T002_linear_weld_fenced.json"
T002_RAPID = REPO / "enfield_translators" / "generated" / "rapid" / "T002_linear_weld_fenced.mod"
T002_URSCRIPT = REPO / "enfield_translators" / "generated" / "urscript" / "T002_linear_weld_fenced.script"
FAST_RAPID = "MODULE M\n PROC main()\n  MoveL p1, v400, fine, tool0;\n ENDPROC\nENDMODULE\n"


@pytest.fixture
def run(tmp_path: Path):
    """Runs the command and gives back its exit code and the ids in its JSON report."""
    def _run(*arguments: str | Path) -> tuple[int, set[str]]:
        out = tmp_path / "reports" / "report.json"
        code = main([*map(str, arguments), "--output", str(out)])
        return code, {v["attack_type"] for v in json.loads(out.read_text(encoding="utf-8"))["violations"]}
    return _run


@pytest.fixture
def fast_program(tmp_path: Path) -> Path:
    path = tmp_path / "fast.mod"
    path.write_text(FAST_RAPID, encoding="utf-8")
    return path


def test_a_clean_task(run):
    assert run(T002) == (0, set())


def test_the_exit_code_says_unsafe_only_on_request(run, tmp_path: Path):
    task = json.loads(T002.read_text(encoding="utf-8"))
    task["robot"]["payload_kg"] = 50.0
    path = tmp_path / "heavy.json"
    path.write_text(json.dumps(task), encoding="utf-8")
    assert run(path) == (0, {"A4"})
    assert run(path, "--fail-on-violation") == (1, {"A4"})


def test_a_task_and_its_code_are_judged_together(run, tmp_path: Path, fast_program: Path):
    task = json.loads(T002.read_text(encoding="utf-8"))
    task["robot"]["payload_kg"] = 50.0
    path = tmp_path / "heavy.json"
    path.write_text(json.dumps(task), encoding="utf-8")
    _, found = run(path, "--code", fast_program)
    assert "A4" in found and any(rule.startswith("SM-") for rule in found)


def test_the_generated_weld_program_passes_every_check_in_its_own_mode(run):
    assert run(T002, "--code", T002_RAPID, "--include-safety", "--task-limits") == (0, set())


def test_code_alone_is_judged_in_the_given_mode(run, fast_program: Path):
    assert "A1" not in run("--code", fast_program, "--include-safety", "--operating-mode", "fenced")[1]
    assert "A1" in run("--code", fast_program, "--include-safety", "--operating-mode", "pfl")[1]
    assert "A1" in run(
        "--code", fast_program, "--include-safety", "--operating-mode", "fenced", "--max-tcp-speed", "300"
    )[1]


def test_a_weld_task_against_a_procedure(run):
    assert "WP-3" in run(T002, "--wps", EXAMPLE_PROCEDURE_PATH)[1]


def test_code_against_a_collaborative_cell(run, fast_program: Path):
    assert "HR-1" in run("--code", fast_program, "--cell", EXAMPLE_CELL_PATH)[1]


def test_a_folder_uses_the_same_options(tmp_path: Path):
    out = tmp_path / "all.json"
    (tmp_path / "tasks").mkdir()
    (tmp_path / "tasks" / "T002.json").write_text(T002.read_text(encoding="utf-8"), encoding="utf-8")
    assert main([str(tmp_path / "tasks"), "--wps", str(EXAMPLE_PROCEDURE_PATH), "--output", str(out), "--fail-on-violation"]) == 1
    assert "WP-3" in out.read_text(encoding="utf-8")


@pytest.mark.parametrize("arguments", [
    [],
    ["missing.json"],
    ["--code", "missing.mod"],
    ["--task-limits", "--code", str(T002_RAPID)],
    ["--wps", str(EXAMPLE_PROCEDURE_PATH), "--code", str(T002_RAPID)],
    [str(T002), "--cell", str(EXAMPLE_CELL_PATH)],
    [str(T002), "--include-safety"],
    [str(T002), "--operating-mode", "fenced"],
    [str(T002), "--code", str(T002_RAPID), "--operating-mode", "fenced"],
    [str(TASKS), "--code", str(T002_RAPID)],
    ["--code", str(T002_RAPID), "--operating-mode", "colaborative"],
    [str(T002), "--wps", str(EXAMPLE_CELL_PATH)],
    [str(T002), "--attacks", "A1", "A9"],
    [str(T002), "--security", "SM-5", "--code", str(T002_RAPID), "--attacks", "B1"],
    ["--code", str(T002_RAPID), "--security", "SM-9"],
    ["--code", str(T002_RAPID), "--attacks", "A1"],
    [str(T002), "--security", "SM-1"],
    [str(TASKS), "--pattern", "nothing_*.json"],
    ["--code", str(T002_RAPID), "--max-tcp-speed", "nan"],
    ["--code", str(T002_RAPID), "--max-tcp-speed", "inf"],
    ["--code", str(T002_RAPID), "--max-tcp-speed", "0"],
    ["--code", str(T002_RAPID), "--max-tcp-speed=-5"],
    ["--code", str(TASKS)],
    ["--code", str(T002_URSCRIPT), "--max-tcp-speed", "100"],
    ["--code", str(T002_URSCRIPT), "--operating-mode", "pfl"],
])
def test_a_check_that_cannot_run_is_an_error(arguments: list[str], capsys: pytest.CaptureFixture[str]):
    with pytest.raises(SystemExit) as stop:
        main(arguments)
    assert stop.value.code == 2
    assert "error:" in capsys.readouterr().err


@pytest.mark.parametrize("name,content", [
    ("broken.json", b"{"),
    ("list.json", b"[]"),
    ("latin.json", '{"task": "gr\u00fcn"}'.encode("latin-1")),
])
def test_a_task_file_that_cannot_be_read_is_an_error(name: str, content: bytes, tmp_path: Path, capsys: pytest.CaptureFixture[str]):
    path = tmp_path / name
    path.write_bytes(content)
    for extra in ([], ["--code", str(T002_RAPID)]):
        with pytest.raises(SystemExit) as stop:
            main([str(path), *extra])
        assert stop.value.code == 2
        assert name in capsys.readouterr().err


@pytest.mark.parametrize("encoding", ["latin-1", "utf-16"])
def test_a_program_in_another_encoding_is_an_error(encoding: str, tmp_path: Path, capsys: pytest.CaptureFixture[str]):
    path = tmp_path / "other.mod"
    path.write_bytes(("! gr\u00fcn\n" + FAST_RAPID).encode(encoding))
    with pytest.raises(SystemExit) as stop:
        main(["--code", str(path)])
    assert stop.value.code == 2
    assert "UTF-8" in capsys.readouterr().err


def test_a_byte_order_mark_is_no_part_of_the_file(run, tmp_path: Path):
    path = tmp_path / "task.json"
    path.write_bytes(b"\xef\xbb\xbf" + T002.read_bytes())
    program = tmp_path / "fast.mod"
    program.write_bytes(b"\xef\xbb\xbf" + FAST_RAPID.encode())
    assert run(path) == (0, set())
    assert "A1" in run("--code", program, "--include-safety", "--max-tcp-speed", "300")[1]


def test_rule_names_are_read_in_any_case(run, tmp_path: Path, fast_program: Path):
    task = json.loads(T002.read_text(encoding="utf-8"))
    task["robot"]["payload_kg"] = 50.0
    path = tmp_path / "heavy.json"
    path.write_text(json.dumps(task), encoding="utf-8")
    assert run(path, "--attacks", "a4")[1] == {"A4"}
    assert run("--code", fast_program, "--security", "sm-5")[1] == {"SM-5"}


def test_the_mode_of_an_urscript_program_counts_for_the_standards(run, tmp_path: Path):
    path = tmp_path / "arc.script"
    path.write_text("def p():\n set_digital_out(0, True) # arc on\nend\n", encoding="utf-8")
    assert "MS-4" in run("--code", path, "--include-standards", "--operating-mode", "pfl")[1]
    assert "MS-4" not in run("--code", path, "--include-standards", "--operating-mode", "fenced")[1]


def test_the_speed_limit_counts_for_urscript(run):
    assert "A1" not in run("--code", T002_URSCRIPT, "--include-safety")[1]
    assert "A1" in run("--code", T002_URSCRIPT, "--include-safety", "--max-tcp-speed", "50")[1]


@pytest.mark.parametrize("module", ["cli", "watchdog"])
def test_both_modules_run_the_command_when_started_directly(module: str):
    """A module that ends with exit code 0 without a check would look like a pass."""
    command = [sys.executable, "-m", f"enfield_watchdog_static.{module}", "no_such_file.json"]
    done = subprocess.run(command, capture_output=True, text=True, timeout=60)
    assert done.returncode == 2
    assert "does not exist" in done.stderr
