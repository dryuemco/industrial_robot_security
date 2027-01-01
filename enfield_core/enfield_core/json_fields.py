# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Reading and checking the fields of JSON configuration files, shared by all file formats."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable
from dataclasses import fields
from pathlib import Path
from typing import Any


def read_json_object(source: Path | str | dict[str, Any]) -> Any:
    """Return the content of a JSON file, or ``source`` itself when it is a dict already."""
    if isinstance(source, dict):
        return source
    if isinstance(source, (str, Path)):
        return json.loads(Path(source).read_text(encoding="utf-8-sig"))
    raise ValueError("source must be a path or an object")


class JsonFields:
    """
    One JSON object whose keys are the fields of a dataclass.

    A missing or unknown key and a value of the wrong kind raise ValueError with the name of
    the field.
    ``path`` is the place of the object in the file, for example ``"pfl.regions[0]."``.
    """

    def __init__(
        self, data: Any, record: type, path: str = "", optional: Iterable[str] = ()
    ) -> None:
        if not isinstance(data, dict):
            raise ValueError(f"{path.rstrip('.') or 'the file'} must be an object")
        self._data, self.path = data, path
        required = [field.name for field in fields(record)]
        for key in required:
            if key not in data:
                raise ValueError(f"missing field: {path}{key}")
        for key in data:
            if key not in required and key not in optional:
                raise ValueError(f"unknown field: {path}{key}")

    def __getitem__(self, key: str) -> Any:
        return self._data[key]

    def text(self, key: str) -> str:
        value = self._data[key]
        if not isinstance(value, str) or not value:
            raise ValueError(f"{self.path}{key} must be a non-empty string")
        return value

    def flag(self, key: str) -> bool:
        value = self._data[key]
        if not isinstance(value, bool):
            raise ValueError(f"{self.path}{key} must be true or false")
        return value

    def number(
        self, key: str, *, minimum: float | None = None, above: float | None = None
    ) -> float:
        return _finite(self._data[key], self.path + key, minimum, above)

    def optional_number(
        self, key: str, *, minimum: float | None = None, above: float | None = None
    ) -> float | None:
        return None if self._data[key] is None else self.number(key, minimum=minimum, above=above)

    def pair(
        self, key: str, *, minimum: float | None = None, above: float | None = None
    ) -> tuple[float, float]:
        value, name = self._data[key], self.path + key
        if not isinstance(value, list) or len(value) != 2:
            raise ValueError(f"{name} must be a list of two numbers")
        low, high = (
            _finite(item, f"{name}[{index}]", minimum, above) for index, item in enumerate(value)
        )
        if low > high:
            raise ValueError(f"{name}: the first number must not be above the second")
        return low, high


def _finite(value: Any, name: str, minimum: float | None, above: float | None) -> float:
    try:
        is_number = isinstance(value, (int, float)) and not isinstance(value, bool)
        number = float(value) if is_number else math.nan
    except OverflowError:  # an integer beyond the float range
        number = math.nan
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    if minimum is not None and number < minimum:
        raise ValueError(f"{name} must be at least {minimum:g}")
    if above is not None and number <= above:
        raise ValueError(f"{name} must be above {above:g}")
    return number
