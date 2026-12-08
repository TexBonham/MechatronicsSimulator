"""FEA result import (INT-034, INT-035, DES-035): a result file (`FeaResult`, schema `schemas/fea_result.json`, L4)
gives per flexible member the load, the deflection at the load point (the tip of a free end, else midspan, as the
calibration of DES-034), the first natural frequency and optionally the stiffness, for one design version. The import
writes each member's `calibration` block into the design file with `source: fea` and that version, through the
round-trip YAML writer (L6), so the builder calibrates the lumped chain to it (BLD-019). Regenerate the schema with
`uv run python -m mechsim.integrity.fea_import --write-schema`."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import BeforeValidator, Field, ValidationError, WithJsonSchema, model_validator
from ruamel.yaml import YAML
from ruamel.yaml.comments import CommentedMap

from mechsim.design.schema import QUANTITY_PATTERN, Design, DesignError, OpenValue, load_design, yaml_loader
from mechsim.schema_base import StrictModel, format_errors
from mechsim.units import parse_quantity

SCHEMA_PATH = Path(__file__).resolve().parents[2] / "schemas" / "fea_result.json"
STIFFNESS_TOLERANCE = 1e-6
# The round-trip writer folds plain scalars longer than its width; a design file's long lines must stay as written.
UNWRAPPED = 1 << 20
_QUANTITY = WithJsonSchema({"type": "string", "pattern": QUANTITY_PATTERN})


def _force(value: Any) -> float:
    return parse_quantity(value, "[mass] * [length] / [time] ** 2")


def _length(value: Any) -> float:
    return parse_quantity(value, "[length]")


def _frequency(value: Any) -> float:
    return parse_quantity(value, "1 / [time]")


def _stiffness(value: Any) -> float:
    return parse_quantity(value, "[mass] / [time] ** 2")


Force = Annotated[float, BeforeValidator(_force), _QUANTITY]
Length = Annotated[float, BeforeValidator(_length), _QUANTITY]
Frequency = Annotated[float, BeforeValidator(_frequency), _QUANTITY]
Stiffness = Annotated[float, BeforeValidator(_stiffness), _QUANTITY]


class FeaImportError(ValueError):
    """A result file that cannot be imported into the design; nothing is written."""


class FeaMemberResult(StrictModel):
    """One flexible member's FEA result: `load` at the load point and the `deflection` there, the
    `first_natural_frequency`, and optionally `stiffness` = load / deflection (checked within 1e-6 relative)."""

    member: Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$", description="the flexible body's name")]
    load: Annotated[Force, Field(description="point load at the free tip, else at midspan (DES-034)")]
    deflection: Annotated[Length, Field(description="deflection at the load point under `load`")]
    first_natural_frequency: Frequency
    stiffness: Annotated[Stiffness | None, Field(description="load / deflection, optional cross-check")] = None

    @model_validator(mode="after")
    def _consistent(self) -> FeaMemberResult:
        for name, value in (
            ("load", self.load),
            ("deflection", self.deflection),
            ("first_natural_frequency", self.first_natural_frequency),
        ):
            if not value > 0.0:
                raise ValueError(f"member {self.member!r}: {name} must be positive, got {value!r}")
        if self.stiffness is not None:
            expected = self.load / self.deflection
            if abs(self.stiffness - expected) > STIFFNESS_TOLERANCE * expected:
                raise ValueError(
                    f"member {self.member!r}: stiffness {self.stiffness!r} N/m differs from load / deflection "
                    f"{expected!r} N/m by more than {STIFFNESS_TOLERANCE} relative"
                )
        return self


class FeaResult(StrictModel):
    """An FEA result file: the design version it belongs to (INT-035) and one entry per member."""

    schema_version: Literal[1]
    design_version: Annotated[str, Field(pattern=r"^\d+\.\d+\.\d+$")]
    members: Annotated[list[FeaMemberResult], Field(min_length=1)]

    @model_validator(mode="after")
    def _unique(self) -> FeaResult:
        names = [entry.member for entry in self.members]
        for name in names:
            if names.count(name) > 1:
                raise ValueError(f"member {name!r} is listed more than once")
        return self


def load_result(path: Path) -> FeaResult:
    try:
        data = YAML(typ="safe", pure=True).load(path.read_text(encoding="utf-8"))
    except Exception as error:
        raise FeaImportError(f"{path}: YAML parse error: {error}") from error
    try:
        return FeaResult.model_validate(data)
    except ValidationError as error:
        raise FeaImportError("\n".join(f"{path}: {message}" for message in format_errors(error))) from error


def _check(result: FeaResult, design: Design, result_path: Path, design_path: Path) -> None:
    if result.design_version != design.version:
        raise FeaImportError(
            f"{result_path}: FEA results for design version {result.design_version}, but {design_path} is version "
            f"{design.version} (INT-035); nothing written"
        )
    bodies = {body.name: body for body in design.bodies}
    for entry in result.members:
        body = bodies.get(entry.member)
        if body is None:
            raise FeaImportError(f"{result_path}: member {entry.member!r} is not a body of {design_path}")
        if body.flexible is None:
            raise FeaImportError(f"{result_path}: member {entry.member!r} is not flexible in {design_path}")
        if isinstance(body.flexible.calibration, OpenValue):
            raise FeaImportError(
                f"{result_path}: member {entry.member!r} has an open calibration "
                f"${{{body.flexible.calibration.name}}} in {design_path}; the design decides, not the import"
            )


def _block(entry: FeaMemberResult, version: str) -> CommentedMap:
    block = CommentedMap()
    block["source"] = "fea"
    block["load"] = f"{entry.load!r} N"
    block["deflection"] = f"{entry.deflection!r} m"
    block["first_natural_frequency"] = f"{entry.first_natural_frequency!r} Hz"
    block["design_version"] = version
    return block


def import_results(result_path: Path, design_path: Path) -> tuple[str, ...]:
    """Write each result member's calibration into the design file (INT-034); returns the members written. A
    version mismatch, a member the design lacks or holds rigid, or an open calibration is a `FeaImportError` and
    the file is left as it was. Importing the same file twice gives the same bytes."""
    result = load_result(result_path)
    try:
        design = load_design(design_path)
    except DesignError as error:
        raise FeaImportError(str(error)) from error
    _check(result, design, result_path, design_path)
    original = design_path.read_text(encoding="utf-8")
    loader = yaml_loader()
    loader.width = UNWRAPPED
    data = loader.load(original)
    bodies = {str(body["name"]): body for body in data["bodies"]}
    for entry in result.members:
        flexible = bodies[entry.member]["flexible"]
        block = _block(entry, result.design_version)
        existing = flexible.get("calibration")
        if isinstance(existing, CommentedMap):
            for key in list(existing):
                del existing[key]
            for key, value in block.items():
                existing[key] = value
        else:
            flexible["calibration"] = block
    buffer = _Text()
    loader.dump(data, buffer)
    design_path.write_text(buffer.text, encoding="utf-8")
    try:
        load_design(design_path)
    except DesignError as error:
        design_path.write_text(original, encoding="utf-8")
        raise FeaImportError(f"{design_path}: the calibrated design does not validate: {error}") from error
    return tuple(entry.member for entry in result.members)


class _Text:
    def __init__(self) -> None:
        self.text = ""

    def write(self, chunk: str | bytes) -> None:
        if isinstance(chunk, bytes):
            self.text += chunk.decode("utf-8")
            return
        self.text += chunk


def fea_json_schema() -> dict[str, Any]:
    schema = FeaResult.model_json_schema()
    schema["$schema"] = "https://json-schema.org/draft/2020-12/schema"
    schema["$id"] = SCHEMA_PATH.name
    schema["title"] = "FeaResultFile"
    return schema


def schema_text() -> str:
    return json.dumps(fea_json_schema(), indent=2, sort_keys=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="FEA result file schema")
    parser.add_argument("--write-schema", action="store_true", help=f"write {SCHEMA_PATH}")
    arguments = parser.parse_args(argv)
    if arguments.write_schema:
        SCHEMA_PATH.write_text(schema_text(), encoding="utf-8")
        return 0
    sys.stdout.write(schema_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
