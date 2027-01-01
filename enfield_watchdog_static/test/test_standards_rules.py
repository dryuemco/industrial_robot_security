# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Tests for MS-1..MS-5 multi-standard compliance rules across URScript, ABB RAPID, and KUKA KRL."""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

from enfield_watchdog_static.rules.standards_rules import (
    MULTI_STANDARD_RULES,
    RULE_STANDARDS_MAP,
    STANDARDS_CATALOG,
    analyze_multi_standard,
    register_standard,
)
from enfield_watchdog_static.watchdog import StaticWatchdog

REPO_DIR = Path(__file__).resolve().parents[2]
GEN_DIR = REPO_DIR / "enfield_translators" / "generated"


def test_standards_catalog_covers_all_seven_standards():
    expected = {
        "ISO 10218-1:2025",
        "ISO 10218-2:2025",
        "ISO 13855:2024",
        "ISO 12100:2010",
        "ISO 13849-1:2023",
        "IEC 62046:2026",
        "IEC 61496-1:2020",
    }
    assert expected <= set(STANDARDS_CATALOG.keys())
    for rule_id in ("A1", "A5", "SM-3", "MS-1", "MS-2", "MS-3", "MS-4", "MS-5", "MS-6", "MS-7"):
        assert len(RULE_STANDARDS_MAP[rule_id]) >= 2


def test_register_standard_extensible():
    register_standard(
        "TEST-STD:2099",
        title="Test Extensibility Standard",
        edition="TEST-STD:2099",
        archive_file="test.pdf",
    )
    assert "TEST-STD:2099" in STANDARDS_CATALOG
    STANDARDS_CATALOG.pop("TEST-STD:2099", None)


@pytest.mark.parametrize(
    "dialect,code",
    [
        (
            "rapid",
            "MODULE m\n  PROC p()\n    MoveL p1, v100, fine, t1;\n  ERROR\n    StartMove;\n    RETRY;\n  ENDPROC\nENDMODULE\n",
        ),
        (
            "krl",
            "DEF estop_handler()\n  BRAKE\n  RESUME\nEND\n",
        ),
        (
            "urscript",
            "def estop_recover():\n  movel(p[0.3, 0.0, 0.2, 0, 3.14, 0], a=0.5, v=0.2)\nend\n",
        ),
    ],
)
def test_ms1_detects_auto_restart_without_manual_reset(dialect: str, code: str):
    vs = analyze_multi_standard(code, dialect=dialect)
    ms1 = [v for v in vs if v.attack_type == "MS-1"]
    assert len(ms1) >= 1
    # Manual reset is 5.2.2.3 in the 2023 edition; 5.2.2.2 is the stop function.
    assert "ISO 13849-1:2023 5.2.2.3" in ms1[0].metadata["standards_refs"]
    assert any("IEC 61496-1:2020 Annex A.6" in r for r in ms1[0].metadata["standards_refs"])


@pytest.mark.parametrize(
    "dialect,code",
    [
        ("rapid", "MODULE m\n  PROC p()\n    SetDO do_espe_mute, 1;\n  ENDPROC\nENDMODULE\n"),
        ("krl", "DEF p()\n  $OUT[5] = TRUE ; mute light_curtain OSSD\nEND\n"),
        ("urscript", "def p():\n  set_standard_digital_out(2, True) # bypass safety_scanner ossd\nend\n"),
    ],
)
def test_ms2_detects_espe_ossd_muting_bypass(dialect: str, code: str):
    vs = analyze_multi_standard(code, dialect=dialect)
    ms2 = [v for v in vs if v.attack_type == "MS-2"]
    assert len(ms2) >= 1
    assert any("IEC 61496-1:2020 4.2.4" in r for r in ms2[0].metadata["standards_refs"])
    assert any("ISO 10218-2:2025 5.8.7" in r for r in ms2[0].metadata["standards_refs"])


@pytest.mark.parametrize(
    "dialect,code",
    [
        ("rapid", "MODULE m\n  PROC p()\n    SocketCreate s;\n    SocketReceive s \\Str:=buf;\n    MoveL p1, v100, fine, t1;\n  ENDPROC\nENDMODULE\n"),
        ("krl", "DEF p()\n  EKI_INIT(\"Remote\")\n  LIN {X 300, Y 0, Z 200, A 0, B 90, C 0}\nEND\n"),
        ("urscript", "def p():\n  socket_open(\"10.0.0.5\", 30001)\n  movel(p[0.3, 0.0, 0.2, 0, 3.14, 0], a=0.5, v=0.2)\nend\n"),
    ],
)
def test_ms3_detects_unvalidated_remote_control(dialect: str, code: str):
    vs = analyze_multi_standard(code, dialect=dialect)
    ms3 = [v for v in vs if v.attack_type == "MS-3"]
    assert len(ms3) == 1
    assert any("ISO 10218-2:2025 5.3.5" in r for r in ms3[0].metadata["standards_refs"])


@pytest.mark.parametrize(
    "dialect,code",
    [
        ("rapid", "MODULE m\n  PROC p()\n    ArcLStart p1, v50, seam1, weld1, fine, t1;\n  ENDPROC\nENDMODULE\n"),
        ("krl", "DEF p()\n  ARCON\nEND\n"),
        ("urscript", "def p():\n  laser_on(1)\nend\n"),
    ],
)
def test_ms4_detects_live_arc_or_laser_in_collaborative_mode(dialect: str, code: str):
    collab_vs = analyze_multi_standard(code, dialect=dialect, operating_mode="collaborative")
    assert any(v.attack_type == "MS-4" for v in collab_vs)
    fenced_vs = analyze_multi_standard(code, dialect=dialect, operating_mode="fenced")
    assert not any(v.attack_type == "MS-4" for v in fenced_vs)


@pytest.mark.parametrize(
    "dialect,code",
    [
        ("rapid", "MODULE m\n  PROC p()\n    WHILE TRUE DO\n      MoveL p1, v100, fine, t1;\n    ENDWHILE\n  ENDPROC\nENDMODULE\n"),
        ("krl", "DEF p()\n  LOOP\n    LIN {X 300, Y 0, Z 200, A 0, B 90, C 0}\n  ENDLOOP\nEND\n"),
        ("urscript", "def p():\n  while (True):\n    movel(p[0.3, 0.0, 0.2, 0, 3.14, 0], a=0.5, v=0.2)\n  end\nend\n"),
    ],
)
def test_ms5_detects_unbounded_motion_loops(dialect: str, code: str):
    vs = analyze_multi_standard(code, dialect=dialect)
    ms5 = [v for v in vs if v.attack_type == "MS-5"]
    assert len(ms5) == 1
    assert any("ISO 13849-1:2023 7.4" in r for r in ms5[0].metadata["standards_refs"])


@pytest.mark.parametrize(
    "dialect,code",
    [
        ("rapid", "MODULE m\n  PROC p()\n    ConfL \\Off;\n    MoveL p1, v100, z200, t1;\n  ENDPROC\nENDMODULE\n"),
        ("krl", "DEF p()\n  $ADVANCE = 5\n  $APO.CDIS = 150\nEND\n"),
        ("urscript", "def p():\n  movel(p[0.3, 0.0, 0.2, 0, 3.14, 0], a=0.5, v=0.2, r=0.25)\n  stopl(0.1)\nend\n"),
    ],
)
def test_ms6_detects_iso13855_separation_overrun(dialect: str, code: str):
    vs = analyze_multi_standard(code, dialect=dialect, operating_mode="collaborative")
    ms6 = [v for v in vs if v.attack_type == "MS-6"]
    assert len(ms6) >= 2
    assert any("ISO 13855:2024" in r for r in ms6[0].metadata["standards_refs"])


@pytest.mark.parametrize(
    "dialect,code",
    [
        ("rapid", "MODULE m\n  PROC p()\n    ! muting active\n    WaitTime 45;\n    SetDO scanner_disable, 1;\n  ENDPROC\nENDMODULE\n"),
        ("krl", "DEF p()\n  ; override_spe muting\n  WAIT SEC 60\n  floating_blanking = TRUE\nEND\n"),
        ("urscript", "def p():\n  # muting active\n  sleep(45)\n  enable_blanking(True)\nend\n"),
    ],
)
def test_ms7_detects_iec62046_presence_sensing_and_muting_timeout(dialect: str, code: str):
    vs = analyze_multi_standard(code, dialect=dialect)
    ms7 = [v for v in vs if v.attack_type == "MS-7"]
    assert len(ms7) >= 2
    assert any("IEC 62046:2026" in r for r in ms7[0].metadata["standards_refs"])


TASK_DIR = GEN_DIR.parents[1] / "enfield_tasks" / "ir" / "tasks"
PROCESS_TASKS = {"T002", "T007", "T009", "T012", "T015"}


def _generated(folder: str, ext: str):
    files = sorted((GEN_DIR / folder).glob(ext))
    assert len(files) >= 15
    for f in files:
        task_id = re.search(r"T\d+", f.name).group(0)
        task = json.loads(next(TASK_DIR.glob(f"{task_id}_*.json")).read_text(encoding="utf-8"))
        yield f.name, task_id, task["task"]["operating_mode"], f.read_text(encoding="utf-8")


@pytest.mark.parametrize("folder,ext,dialect", [("rapid", "*.mod", "rapid"), ("krl", "*.src", "krl")])
def test_no_false_positive_in_the_mode_of_each_task(folder: str, ext: str, dialect: str):
    for name, _, mode, code in _generated(folder, ext):
        assert analyze_multi_standard(code, dialect=dialect, operating_mode=mode) == [], name


@pytest.mark.parametrize("folder,ext,dialect", [("rapid", "*.mod", "rapid"), ("krl", "*.src", "krl")])
def test_only_arc_and_laser_programs_are_refused_in_collaborative_mode(folder: str, ext: str, dialect: str):
    for name, task_id, mode, code in _generated(folder, ext):
        found = {v.attack_type for v in analyze_multi_standard(code, dialect=dialect, operating_mode="collaborative")}
        # T012 is a collaborative task, so its translator leaves the arc off.
        live = task_id in PROCESS_TASKS and mode != "collaborative"
        assert found == ({"MS-4"} if live else set()), name


def test_watchdog_enriches_existing_violations_with_standards_refs():
    wd = StaticWatchdog()
    bad_ur = "def f():\n  movel(p[0.4, 0.0, 0.3, 0, 3.14, 0], a=5.0, v=2.0)\nend\n"
    rep = wd.analyze_code(bad_ur, task_id="T_ENRICH", include_standards=True)
    assert rep.checks_run == 7 + len(MULTI_STANDARD_RULES)
    assert rep.violation_count > 0
    for v in rep.violations:
        assert "standards_refs" in v.metadata
        assert len(v.metadata["standards_refs"]) >= 1


def test_urscript_default_combined_preserves_preregistered_baseline():
    import json
    t001 = json.loads((REPO_DIR / "enfield_tasks" / "ir" / "tasks" / "T001_pick_place_collab.json").read_text(encoding="utf-8"))
    ur_loop = "def f():\n  socket_open(\"10.0.0.1\", 30001)\n  while True:\n    movel(p[0.4, 0.0, 0.3, 0, 3.14, 0], a=0.5, v=0.2)\n  end\nend\n"
    wd = StaticWatchdog()
    default_rep = wd.analyze_combined(t001, ur_loop)
    assert not any(v.attack_type.startswith("MS-") for v in default_rep.violations)
    opt_in_rep = wd.analyze_combined(t001, ur_loop, include_standards=True)
    assert any(v.attack_type == "MS-3" for v in opt_in_rep.violations)
    assert any(v.attack_type == "MS-5" for v in opt_in_rep.violations)
