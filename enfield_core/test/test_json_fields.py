# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""JsonFields reads an object of a configuration file and names the field in every error."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import pytest

from enfield_core.json_fields import JsonFields, read_json_object


@dataclass(frozen=True)
class _Record:
    name: str
    flag: bool
    size: float
    span: tuple[float, float]
    note: float | None


GOOD = {"name": "a", "flag": True, "size": 2, "span": [1, 3.5], "note": None}


def _fields(**changes: object) -> JsonFields:
    return JsonFields({**GOOD, **changes}, _Record, "cell.")


def test_good_values_are_returned_with_their_type():
    fields = _fields()
    assert fields.text("name") == "a"
    assert fields.flag("flag") is True
    assert fields.number("size") == 2.0 and isinstance(fields.number("size"), float)
    assert fields.pair("span") == (1.0, 3.5)
    assert fields.optional_number("note") is None
    assert _fields(note=4).optional_number("note") == 4.0


@pytest.mark.parametrize("data", [None, [], "x", 3])
def test_only_an_object_is_accepted(data: object):
    with pytest.raises(ValueError, match="cell must be an object"):
        JsonFields(data, _Record, "cell.")


def test_a_missing_and_an_unknown_field_are_refused():
    with pytest.raises(ValueError, match="missing field: cell.size"):
        JsonFields({k: v for k, v in GOOD.items() if k != "size"}, _Record, "cell.")
    with pytest.raises(ValueError, match="unknown field: cell.sise"):
        _fields(sise=1)
    fields = JsonFields({**GOOD, "schema_version": 1}, _Record, optional=("schema_version",))
    assert fields.text("name") == "a"


@pytest.mark.parametrize("value", [True, "3", None, [1], float("nan"), float("inf"), 10**400])
def test_a_value_that_is_no_usable_number_is_refused(value: object):
    with pytest.raises(ValueError, match=r"cell\.size must be a finite number"):
        _fields(size=value).number("size")
    with pytest.raises(ValueError, match=r"cell\.span\[1\] must be a finite number"):
        _fields(span=[0, value]).pair("span")


def test_limits_of_a_number():
    assert _fields(size=0).number("size", minimum=0.0) == 0.0
    with pytest.raises(ValueError, match=r"cell\.size must be at least 0"):
        _fields(size=-1).number("size", minimum=0.0)
    with pytest.raises(ValueError, match=r"cell\.size must be above 0"):
        _fields(size=0).number("size", above=0.0)
    with pytest.raises(ValueError, match=r"cell\.span\[0\] must be at least 0"):
        _fields(span=[-1, 1]).pair("span", minimum=0.0)
    with pytest.raises(ValueError, match=r"cell\.span\[0\] must be above 0"):
        _fields(span=[0, 1]).pair("span", above=0.0)


@pytest.mark.parametrize("value", [[1], [1, 2, 3], "12", {"low": 1}, None])
def test_a_pair_needs_two_numbers(value: object):
    with pytest.raises(ValueError, match=r"cell\.span must be a list of two numbers"):
        _fields(span=value).pair("span")


def test_a_pair_must_be_in_order():
    with pytest.raises(ValueError, match=r"cell\.span: the first number must not be above"):
        _fields(span=[4, 3]).pair("span")


@pytest.mark.parametrize("value", ["", 3, None, ["a"]])
def test_text_must_not_be_empty(value: object):
    with pytest.raises(ValueError, match=r"cell\.name must be a non-empty string"):
        _fields(name=value).text("name")


@pytest.mark.parametrize("value", [1, "true", None])
def test_a_flag_must_be_true_or_false(value: object):
    with pytest.raises(ValueError, match=r"cell\.flag must be true or false"):
        _fields(flag=value).flag("flag")


def test_a_file_and_a_dict_give_the_same_object(tmp_path: Path):
    path = tmp_path / "record.json"
    path.write_text(json.dumps(GOOD), encoding="utf-8")
    assert read_json_object(path) == read_json_object(str(path)) == read_json_object(GOOD) == GOOD
    with pytest.raises(ValueError, match="path or an object"):
        read_json_object(3)
