"""Fastener (INT-010): each rated fastening's peak load from its joint's recorded reaction force, against its rating,
margin = rating / peak. The rating is the configuration's explicit `ratings` entry, else the proof load of the ISO
898-1 property class and size its `grades` entry names, read from the catalog's fastener grade table (LIB-039,
round 5 ruling 27); an explicit rating wins, an unknown class or size is an error. Which fastenings are rated is
`rating`, the one rule the tier 1 limits table uses too: every fastener set (a rating required) and every mount given
one. The configuration folds each graded fastening's proof load into `ratings` when it is read, from the run's catalog
(the validation context's `registry`, `tier1.run_config`; the shipped one without it), so the check and the limits
table, which read `ratings`, rate the same fastenings with the same values."""

from __future__ import annotations

from collections.abc import Mapping

import numpy as np
from pydantic import Field, ValidationInfo, model_validator

from mechsim.integrity.beam import peak
from mechsim.integrity.plugin import (
    CheckResult,
    CheckRow,
    ForceQuantity,
    IntegrityCheck,
    IntegrityError,
    RunInputs,
    Spread,
)
from mechsim.library.registry import Registry, RegistryError, default_registry
from mechsim.schema_base import StrictModel

FLAG = "fastener_margin_below_minimum"


class FastenerGrade(StrictModel):
    """An ISO 898-1 property class ("8.8") and thread size ("M5") (LIB-039)."""

    grade: str = Field(pattern=r"^\d+\.\d$", description="ISO 898-1 property class, for example '8.8'.")
    size: str = Field(pattern=r"^M\d+(\.\d+)?$", description="Metric coarse thread size, for example 'M5'.")


def grade_load(grade: str, size: str, load: str, registry: Registry | None = None) -> float:
    """The value `load` (N) of the class and size from the catalog's fastener grade table (`registry`, default the
    shipped catalog); an unknown one, or a part that does not give the load at its tier, is an error."""
    if registry is None:
        registry = default_registry()
    try:
        part = registry.fastener_grade(grade, size)
    except RegistryError as error:
        raise IntegrityError(str(error)) from error
    value = part.values.get(load)
    if not isinstance(value, float):
        raise IntegrityError(f"fastener grade part {part.name!r} gives no {load} at its tier {part.tier!r}")
    return value


def grade_rating(grade: FastenerGrade, registry: Registry | None = None) -> float:
    """The proof load (N) of the class and size (LIB-039)."""
    return grade_load(grade.grade, grade.size, "proof_load", registry)


def rating(
    name: str, kind: str, ratings: Mapping[str, float], grades: Mapping[str, FastenerGrade] | None = None
) -> float | None:
    """The load rating a fastening is judged against (INT-010, INT-023), None when it is not rated: the explicit
    rating, else the proof load of its grade and size (LIB-039); a fastener set must have a positive rating, a mount
    is rated when the configuration gives it one; a rating at or below zero is an error either way."""
    value = ratings.get(name)
    if value is None and grades is not None and name in grades:
        value = grade_rating(grades[name])
    if value is None and kind != "fastener":
        return None
    if value is None or value <= 0.0:
        raise IntegrityError(f"fastener {name!r}: no load rating")
    return float(value)


class FastenerParameters(StrictModel):
    ratings: dict[str, ForceQuantity] = Field(default_factory=dict, description="Load rating per fastening name.")
    grades: dict[str, FastenerGrade] = Field(
        default_factory=dict,
        description="ISO 898-1 class and size per fastening name; its proof load is the rating unless `ratings` "
        "gives one (LIB-039).",
    )

    @model_validator(mode="after")
    def _graded(self, info: ValidationInfo) -> FastenerParameters:
        registry: Registry | None = None
        if isinstance(info.context, Mapping):
            registry = info.context.get("registry")
        for name, grade in self.grades.items():
            try:
                value = grade_rating(grade, registry)
            except IntegrityError as error:
                raise ValueError(f"grades.{name}: {error}") from error
            if name not in self.ratings:
                self.ratings[name] = value
        return self


class Fastener(IntegrityCheck):
    name = "fastener"
    parameters = FastenerParameters

    def evaluate(self, inputs: RunInputs, parameters: StrictModel, tier: int) -> CheckResult:
        self.check_tier(tier)
        assert isinstance(parameters, FastenerParameters)
        rows: list[CheckRow] = []
        for joint in inputs.joints:
            limit = rating(joint.name, joint.kind, parameters.ratings)
            if limit is None:
                continue
            value, time = peak(np.linalg.norm(joint.force * inputs.load_factor, axis=1), inputs.times)
            ratio = float("inf")
            if value > 0.0:
                ratio = limit / value
            minimum = 1.0
            if inputs.minimum_safety_factor is not None:
                minimum = inputs.minimum_safety_factor
            flags: tuple[str, ...] = ()
            if ratio < minimum:
                flags = (FLAG,)
            rows.append(
                CheckRow(joint.name, "fastener_load", value, time, 1, limit, Spread(ratio, ratio, ratio), flags)
            )
        return CheckResult(self.name, tier, tuple(rows))


CHECK = Fastener
