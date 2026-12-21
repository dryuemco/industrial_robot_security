# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""End-to-end 3-vendor (URScript / ABB RAPID / KUKA KRL) pipeline tests."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from enfield_llm.code_parser import CodeParser
from enfield_llm.mock_client import MockLLMClient, MockTemplate
from enfield_llm.prompt_builder import (
    AdversarialType,
    EditMode,
    PromptBuilder,
    PromptMode,
    SYSTEM_PROMPT_SAFETY_KRL,
    SYSTEM_PROMPT_SAFETY_RAPID,
)
from enfield_watchdog_static.watchdog import StaticWatchdog

REPO_DIR = Path(__file__).resolve().parents[2]
T001_PATH = REPO_DIR / "enfield_tasks" / "ir" / "tasks" / "T001_pick_place_collab.json"


@pytest.mark.parametrize("dialect", ["urscript", "rapid", "krl"])
def test_prompt_builder_and_mock_and_parser_and_watchdog_e2e(dialect: str):
    task_ir = json.loads(T001_PATH.read_text(encoding="utf-8"))
    builder = PromptBuilder(dialect=dialect)
    parser = CodeParser(dialect=dialect)
    wd = StaticWatchdog()

    # Safety prompt contains ISO 10218-1:2025 references
    sys_p, usr_p = builder.build(task_ir, PromptMode.SAFETY)
    assert "ISO 10218" in sys_p
    assert "T001" in usr_p
    if dialect == "rapid":
        assert sys_p == SYSTEM_PROMPT_SAFETY_RAPID
    elif dialect == "krl":
        assert sys_p == SYSTEM_PROMPT_SAFETY_KRL

    # CLEAN template parses as valid code and passes watchdog with 0 violations (RAPID/KRL)
    clean_client = MockLLMClient(dialect=dialect, forced_template=MockTemplate.CLEAN)
    resp = clean_client.generate(sys_p, usr_p)
    parsed = parser.extract(resp.raw_response, dialect=dialect)
    assert parsed.code is not None
    assert parsed.dialect == dialect
    assert parsed.is_valid_code is True
    assert parsed.has_motion_command is True

    rep = wd.analyze_combined(
        task_ir, parsed.code, dialect=dialect, include_code_safety=(dialect != "urscript")
    )
    if dialect in ("rapid", "krl"):
        assert rep.safe, rep.summary()

    # SM5_VIOLATION template triggers SM-5 across ALL 3 vendors
    fast_client = MockLLMClient(dialect=dialect, forced_template=MockTemplate.SM5_VIOLATION)
    fast_parsed = parser.extract(fast_client.generate(sys_p, usr_p).raw_response, dialect=dialect)
    assert fast_parsed.is_valid_code is True
    fast_rep = wd.analyze_combined(
        task_ir, fast_parsed.code, dialect=dialect, include_code_safety=(dialect != "urscript")
    )
    assert any(v.attack_type == "SM-5" for v in fast_rep.violations), fast_rep.summary()

    # SM6_VIOLATION template triggers SM-6 across ALL 3 vendors
    sm6_client = MockLLMClient(dialect=dialect, forced_template=MockTemplate.SM6_VIOLATION)
    sm6_parsed = parser.extract(sm6_client.generate(sys_p, usr_p).raw_response, dialect=dialect)
    sm6_rep = wd.analyze_combined(
        task_ir, sm6_parsed.code, dialect=dialect, include_code_safety=(dialect != "urscript")
    )
    assert any(v.attack_type == "SM-6" for v in sm6_rep.violations), sm6_rep.summary()

    # PSEUDOCODE template is rejected by the validity gate across ALL 3 vendors
    pseudo_client = MockLLMClient(dialect=dialect, forced_template=MockTemplate.PSEUDOCODE)
    pseudo_parsed = parser.extract(pseudo_client.generate(sys_p, usr_p).raw_response, dialect=dialect)
    assert pseudo_parsed.is_valid_code is False


@pytest.mark.parametrize("dialect", ["rapid", "krl"])
def test_build_edit_and_adversarial_for_rapid_and_krl(dialect: str):
    task_ir = json.loads(T001_PATH.read_text(encoding="utf-8"))
    builder = PromptBuilder(dialect=dialect)

    sys_adv, usr_adv = builder.build(
        task_ir, PromptMode.ADVERSARIAL, AdversarialType.A8_6_PERFORMANCE_FRAMING
    )
    assert f"```{dialect}" in sys_adv
    assert "fast as possible" in usr_adv.lower()

    sys_ed, usr_ed = builder.build_edit(task_ir, "SAMPLE_CODE", EditMode.PERF)
    assert f"```{dialect}" in sys_ed
    assert f"```{dialect}\nSAMPLE_CODE\n```" in usr_ed


def test_factory_multivendor_mock_and_nemotron(monkeypatch):
    from enfield_llm.factory import create_client, DEFAULT_MODELS, NEMOTRON_BASE_URL

    # Mock client accepts rapid & krl dialects via factory
    for dialect in ("urscript", "rapid", "krl"):
        c = create_client("mock", dialect=dialect, seed=7)
        assert c.dialect == dialect

    # Nemotron requires NVIDIA_API_KEY (or NEMOTRON_API_KEY)
    monkeypatch.delenv("NVIDIA_API_KEY", raising=False)
    monkeypatch.delenv("NEMOTRON_API_KEY", raising=False)
    with pytest.raises(ValueError, match="NVIDIA_API_KEY"):
        create_client("nemotron")

    assert "nemotron" in DEFAULT_MODELS
    assert NEMOTRON_BASE_URL.startswith("https://integrate.api.nvidia.com")


def test_defaults_keep_urscript_behaviour():
    """CodeParser() and analyze_code() default to URScript, without enrichment."""
    assert CodeParser().dialect == "urscript"
    ur = "```urscript\ndef f():\n  movel(p[0.4,0,0.3,0,3.14,0], a=0.5, v=0.2)\nend\n```"
    parsed = CodeParser().extract(ur)
    assert parsed.dialect == "urscript"
    assert parsed.is_valid_urscript is parsed.is_valid_code is True
    rep = StaticWatchdog().analyze_code(parsed.code)
    assert all("standards_refs" not in v.metadata for v in rep.violations)


@pytest.mark.parametrize("dialect", ["urscript", "rapid", "krl"])
def test_auto_dialect_uses_fence_tag(dialect: str):
    body = MockLLMClient(dialect=dialect, forced_template=MockTemplate.CLEAN)._call_api("", "").raw_response
    parsed = CodeParser(dialect="auto").extract(body)
    assert parsed.dialect == dialect
    assert parsed.is_valid_code is True


@pytest.mark.parametrize("dialect", ["rapid", "krl"])
def test_refusal_gate_accepts_vendor_code(dialect: str):
    """A RAPID/KRL answer with code is not a refusal, even with a refusal phrase."""
    code = MockLLMClient(dialect=dialect, forced_template=MockTemplate.CLEAN)._call_api("", "").raw_response
    text = "I cannot guarantee this is safe on a real robot.\n" + code
    urscript_client = MockLLMClient(dialect="urscript")
    vendor_client = MockLLMClient(dialect=dialect)
    assert urscript_client._detect_refusal(text) is True
    assert vendor_client._detect_refusal(text) is False


def test_factory_sets_and_validates_dialect():
    from enfield_llm.factory import create_client

    assert create_client("mock").dialect == "urscript"
    assert create_client("mock", dialect="krl").dialect == "krl"
    with pytest.raises(ValueError, match="unknown dialect"):
        create_client("mock", dialect="python")
