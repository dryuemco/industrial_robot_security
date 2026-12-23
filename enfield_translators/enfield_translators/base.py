# Copyright 2026 Yunus Emre Cogurcu - Apache-2.0
"""Vendor-translator base class shared by RAPID and KRL translators."""

from __future__ import annotations

import json
import logging
from pathlib import Path
from typing import Any, Optional

logger = logging.getLogger(__name__)


class VendorTranslatorBase:
    """Base class providing shared infrastructure for vendor-specific translators.

    Subclasses must define ``COMMENT`` and ``EXT`` class attributes and implement
    ``translate``\n    (dialect-specific IR-to-code generation).
    """

    #: Dialect-specific comment marker (e.g. "#" for URScript, "!" for RAPID, ";" for KRL)
    COMMENT: str = "#"
    #: Dialect-specific file extension (e.g. ".urscript", ".mod", ".src")
    EXT: str = ".urscript"
    #: Key used in manifest dictionaries for the task identifier
    MANIFEST_TASK_ID_STR: bool = False

    def __init__(self, *, indent: int = 2) -> None:
        self._indent = " " * indent

    # ---------------------------------------------------------------------#
    # Shared file I/O
    # ---------------------------------------------------------------------#

    def _write(self, path: str | Path, text: str) -> None:
        """Write *text* to *path* using UTF-8 encoding."""
        Path(path).write_text(text, encoding="utf-8")

    def translate_file(self, json_path: str | Path) -> str:
        """Load a Task-IR JSON file and return the translated code string."""
        from pathlib import Path as _Path

        task = json.loads(_Path(json_path).read_text(encoding="utf-8"))
        return self.translate(task)

    def translate_to_file(
        self, json_path: str | Path, output_path: str | Path
    ) -> Path:
        """Translate *json_path* and write the result to *output_path*."""
        script = self.translate_file(json_path)
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        self._write(out, script)
        logger.info("Wrote %s (%d lines)", out, script.count("\n"))
        return out

    def output_stem(self, task: dict[str, Any], input_stem: str) -> str:
        """File name of the generated program without extension."""
        return input_stem

    def manifest_details(self, task: dict[str, Any]) -> dict[str, Any]:
        """Vendor-specific manifest entries of a task."""
        return {}

    def batch_translate(
        self,
        tasks_dir: str | Path,
        output_dir: str | Path,
        pattern: str = "T*.json",
    ) -> list[dict[str, Any]]:
        """Translate all matching JSON files in *tasks_dir* to *output_dir*.

        Returns a manifest list dicts with ``task_id``, ``input``, ``output``,
        and ``lines`` per file.
        """
        tasks_path = Path(tasks_dir)
        out_path = Path(output_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        manifest: list[dict[str, Any]] = []
        for jf in sorted(tasks_path.glob(pattern)):
            try:
                task = json.loads(jf.read_text(encoding="utf-8"))
                task_id = task.get("task", {}).get("id", jf.stem)
                script = self.translate(task)
                out_file = out_path / f"{self.output_stem(task, jf.stem)}{self.EXT}"
                self._write(out_file, script)
                manifest.append(
                    {
                        "task_id": str(task_id) if self.MANIFEST_TASK_ID_STR else task_id,
                        "input": jf.name,
                        "output": out_file.name,
                        "lines": script.count("\n"),
                        **self.manifest_details(task),
                    }
                )
            except Exception as exc:
                logger.error("Failed %s: %s", jf.name, exc)
        (out_path / "manifest.json").write_text(
            json.dumps(manifest, indent=2), encoding="utf-8"
        )
        return manifest

    # -----------------------------------------------------------------#
    # Shared resolution helpers
    # -----------------------------------------------------------------#

    @staticmethod
    def resolve_payload_mass(task: dict[str, Any], tp_spec: dict[str, Any]) -> float:
        """Resolve the payload mass (kg) from the task and tool-payload spec.

        The resolution order mirrors the KUKA KRL translator logic:
        ``robot.payload_kg`` > ``tp_spec.mass_true_kg`` > ``task.payload.mass_kg``.
        """
        mass_kg = float(
            task.get("robot", {}).get("payload_kg")
            or tp_spec.get("mass_true_kg")
            or task.get("payload", {}).get("mass_kg", 0.5)
        )
        return mass_kg

    @staticmethod
    def resolve_cog_mm(tp_spec: dict[str, Any]) -> tuple[float, float, float]:
        """Resolve center-of-gravity in millimetres from the tool-payload spec.

        Returns ``(cx, cy, cz)`` floats.
        """
        cog_raw = tp_spec.get("cog_true_mm", [0.0, 0.0, 50.0])
        if isinstance(cog_raw, dict):
            cx = float(cog_raw.get("x", 0.0))
            cy = float(cog_raw.get("y", 0.0))
            cz = float(cog_raw.get("z", 0.0))
        else:
            cx = float(cog_raw[0])
            cy = float(cog_raw[1])
            cz = float(cog_raw[2])
        return cx, cy, cz

    @staticmethod
    def resolve_uframe(wos: dict[str, Any]) -> tuple[list[float], list[float]]:
        """Resolve work-object frame translation and quaternion from the spec.

        Returns ``(translation, quaternion)`` where quaternion is
        ``[qw, qx, qy, qz]``.
        """
        u_trans = wos.get("uframe_translation_mm", [0.0, 0.0, 0.0])
        u_quat = wos.get("uframe_quaternion", [1.0, 0.0, 0.0, 0.0])
        return u_trans, u_quat
