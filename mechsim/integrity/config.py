"""Integrity configuration (INT-002, INT-003, INT-036): which checks apply to a design, each one's fidelity tier and
parameters, from `integrity.yaml` beside the design file. Generates `schemas/integrity.json`; each registered
check's entry is generated from its parameters model, so a new check adds its own schema entry (INT-001).

`rope_snap` is a tier 2 entry with no post-run check: listed, the engine snaps a rope in the step that pulls it with
more than its breaking tension; absent, no rope snaps (INT-031, round 5 ruling 53). `buckling_collapse` (INT-029) and
`fastener_break` (INT-030) are tier 2 entries of the same kind: listed, the tier 1 party requests the change during the
run; absent, nothing changes. Halting on a tier 1 crossing is the test case's field, not
this file's (round 5 rulings 4, 50). `thermal` is the thermal check slot v1 accepts and does not evaluate (INT-036)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Annotated, Any, Literal, Union, cast

from pydantic import Field, JsonValue, ValidationError, create_model, model_validator

from mechsim.integrity.plugin import ForceQuantity, IntegrityCheck, IntegrityError, Severity
from mechsim.integrity.registry import discover
from mechsim.integrity.rules.plugin import DesignRule
from mechsim.integrity.rules.registry import discover as discover_rules
from mechsim.library.registry import Registry
from mechsim.materials.schema import yaml_loader
from mechsim.schema_base import StrictModel, format_errors, one_line
from mechsim.textfiles import write_fresh

SCHEMA_PATH = Path(__file__).resolve().parents[2] / "schemas" / "integrity.json"
FILE_NAME = "integrity.yaml"
TABLE_CHECKS = ("strength", "deflection")
ROPE_SNAP = "rope_snap"
BUCKLING_COLLAPSE = "buckling_collapse"
FASTENER_BREAK = "fastener_break"
TIER2_ENTRIES = (ROPE_SNAP, BUCKLING_COLLAPSE, FASTENER_BREAK)
REGISTRY = discover()
RULES = discover_rules()
for _name in TIER2_ENTRIES:
    if _name in REGISTRY:
        raise IntegrityError(f"check name {_name!r} is a tier 2 entry of integrity.yaml")


def _entry_model(check: IntegrityCheck) -> type[StrictModel]:
    literal = cast(Any, Literal)
    tier_type: Any = literal[check.tiers]
    parameters: Any
    try:
        check.parameters()
        parameters = (check.parameters, Field(default_factory=check.parameters))
    except ValidationError:
        parameters = (check.parameters, ...)
    severity: dict[str, Any] = {}
    if check.takes_severity:
        severity["severity"] = (
            Severity,
            Field(
                default="fail",
                description="fail: a flagged row counts as any other check's flagged row does; warn: it is a "
                "warning. Either way a line in the run's report (INT-039).",
            ),
        )
    title = "".join(part.capitalize() for part in check.name.split("_"))
    model: type[StrictModel] = create_model(
        f"{title}CheckEntry",
        __base__=StrictModel,
        check=(literal[check.name], ...),
        tier=(tier_type, Field(default=check.tiers[0], description="Fidelity tier (INT-003).")),
        parameters=parameters,
        **severity,
    )
    return model


class RopeSnapEntry(StrictModel):
    """Tier 2 rope snap (INT-031, round 5 ruling 53): a rope that a step pulls with more than its breaking tension snaps
    and drops its load. The rope table's `snap` flag reads the recorded tension instead (INT-022). Absent: no rope
    snaps, whatever breaking tension the design states."""

    check: Literal["rope_snap"]
    tier: Literal[2] = Field(default=2, description="Fidelity tier (INT-003); rope snap is tier 2 only.")


class BucklingCollapseEntry(StrictModel):
    """Tier 2 buckling collapse (INT-029): at the first tick, from the evaluation start, at which a member's axial
    compression exceeds its critical load pi^2 E I / (K L)^2, every node spring of the member goes from k to r k for
    the rest of the run. r is a modelling choice the design states (no default): the elastic post-buckling picture,
    a buckled column carrying little more than its critical load, stands behind a residual fraction of the stiffness."""

    check: Literal["buckling_collapse"]
    tier: Literal[2] = Field(default=2, description="Fidelity tier (INT-003); buckling collapse is tier 2 only.")
    residual_stiffness_fraction: float = Field(
        gt=0.0, lt=1.0, description="r: each node spring's stiffness after the collapse over its stiffness before."
    )


class BreakingRating(StrictModel):
    """A fastening's breaking load: given (`breaking_load`), or the catalog ultimate load of its ISO 898-1 class
    and size times the fastener count (LIB-039)."""

    breaking_load: ForceQuantity | None = Field(default=None, description="Breaking load of the fastening.")
    grade: str | None = Field(default=None, pattern=r"^\d+\.\d$", description="ISO 898-1 property class.")
    size: str | None = Field(default=None, pattern=r"^M\d+(\.\d+)?$", description="Metric coarse thread size.")
    count: int | None = Field(default=None, ge=1, description="Fasteners sharing the load.")

    @model_validator(mode="after")
    def _one_form(self) -> BreakingRating:
        graded = (self.grade, self.size, self.count)
        if self.breaking_load is not None:
            if any(value is not None for value in graded):
                raise ValueError("give either breaking_load or grade, size and count, not both")
            if not self.breaking_load > 0.0:
                raise ValueError("breaking_load must be positive")
            return self
        if any(value is None for value in graded):
            raise ValueError("give breaking_load, or grade, size and count")
        return self


class FastenerBreakEntry(StrictModel):
    """Tier 2 fastener break (INT-030): each listed fastening is built breakable (its held body welded to its
    carrier) and its weld is released at the first tick, from the evaluation start, at which its load exceeds the
    breaking load. Fastenings not listed are built as before."""

    check: Literal["fastener_break"]
    tier: Literal[2] = Field(default=2, description="Fidelity tier (INT-003); fastener break is tier 2 only.")
    fastenings: dict[str, BreakingRating] = Field(min_length=1, description="Breaking load per fastening name.")


ENTRY_MODELS = (
    *(_entry_model(check) for check in REGISTRY.values()),
    RopeSnapEntry,
    BucklingCollapseEntry,
    FastenerBreakEntry,
)
CheckEntry: Any = Annotated[Union[ENTRY_MODELS], Field(discriminator="check")]  # noqa: UP007


def _rule_entry_model(rule: DesignRule) -> type[StrictModel]:
    literal = cast(Any, Literal)
    parameters: Any
    try:
        rule.parameters()
        parameters = (rule.parameters, Field(default_factory=rule.parameters))
    except ValidationError:
        parameters = (rule.parameters, ...)
    severity_type: Any = Literal["fail", "warn"]
    title = "".join(part.capitalize() for part in rule.name.split("_"))
    model: type[StrictModel] = create_model(
        f"{title}RuleEntry",
        __base__=StrictModel,
        rule=(literal[rule.name], ...),
        severity=(
            severity_type,
            Field(
                default="fail",
                description="fail: a flagged row ends the command before any simulation; warn: a "
                "report line (INT-038).",
            ),
        ),
        parameters=parameters,
    )
    return model


RULE_ENTRY_MODELS = tuple(_rule_entry_model(rule) for rule in RULES.values())
RuleEntry: Any = Annotated[Union[RULE_ENTRY_MODELS], Field(discriminator="rule")]  # noqa: UP007


class ThermalSlot(StrictModel):
    """Thermal check slot (INT-036): accepted and recorded, not evaluated in v1."""

    parameters: dict[str, JsonValue] = Field(default_factory=dict)


class IntegrityConfig(StrictModel):
    """Root of `designs/<name>/integrity.yaml`."""

    schema_version: Literal[1]
    checks: list[CheckEntry] = Field(default_factory=list)
    thermal: ThermalSlot | None = None
    rules: list[RuleEntry] = Field(
        default_factory=list,
        description="Build-time design rules (INT-038), evaluated after the build and before the first step; absent: "
        "none.",
    )

    @model_validator(mode="after")
    def _unique(self) -> IntegrityConfig:
        names = [str(entry.check) for entry in self.checks]
        repeated = sorted({name for name in names if names.count(name) > 1})
        if repeated:
            raise ValueError(f"check listed more than once: {', '.join(repeated)}")
        rule_names = [str(entry.rule) for entry in self.rules]
        repeated = sorted({name for name in rule_names if rule_names.count(name) > 1})
        if repeated:
            raise ValueError(f"design rule listed more than once: {', '.join(repeated)}")
        return self

    def rule_entries(self) -> list[tuple[DesignRule, str, StrictModel]]:
        """(rule, severity, parameters) of each listed design rule, in file order (INT-038)."""
        return [(RULES[str(entry.rule)], str(entry.severity), entry.parameters) for entry in self.rules]

    def entries(self) -> list[tuple[IntegrityCheck, int, StrictModel]]:
        """(check, tier, parameters) to evaluate: the listed checks, and the table checks (strength, deflection) at
        their first tier with default parameters when not listed (INT-022 needs them). A check that takes a severity
        comes at its entry's."""
        listed: dict[str, Any] = {
            str(entry.check): entry for entry in self.checks if str(entry.check) not in TIER2_ENTRIES
        }
        out: list[tuple[IntegrityCheck, int, StrictModel]] = []
        for name in TABLE_CHECKS:
            if name not in listed:
                check = REGISTRY[name]
                out.append((check, check.tiers[0], check.parameters()))
        for name, entry in listed.items():
            check = REGISTRY[name]
            if check.takes_severity:
                check = check.at(entry.severity)
            out.append((check, int(entry.tier), entry.parameters))
        return out

    def rope_snap(self) -> bool:
        return any(str(entry.check) == ROPE_SNAP for entry in self.checks)

    def buckling_collapse(self) -> float | None:
        """The residual stiffness fraction r of the `buckling_collapse` entry, None when it is not listed."""
        for entry in self.checks:
            if isinstance(entry, BucklingCollapseEntry):
                return float(entry.residual_stiffness_fraction)
        return None

    def fastener_break(self) -> dict[str, BreakingRating]:
        """The breakable fastenings of the `fastener_break` entry by name, empty when it is not listed."""
        for entry in self.checks:
            if isinstance(entry, FastenerBreakEntry):
                return dict(entry.fastenings)
        return {}


def default_config() -> IntegrityConfig:
    return IntegrityConfig(schema_version=1)


def parse_config(data: Any, origin: str, registry: Registry | None = None) -> IntegrityConfig:
    """`registry` is the run's catalog, where the check finds the class and size of `grades` (default the shipped
    one)."""
    try:
        return IntegrityConfig.model_validate(data, context={"registry": registry})
    except ValidationError as error:
        raise IntegrityError("\n".join(f"{origin}: {line}" for line in format_errors(error))) from error


def load_config(path: Path, registry: Registry | None = None) -> IntegrityConfig:
    try:
        data = yaml_loader().load(path.read_text(encoding="utf-8"))
    except Exception as error:
        raise IntegrityError(f"{path}: cannot read integrity configuration: {one_line(error)}") from error
    return parse_config(data, str(path), registry)


def config_for(design_dir: Path) -> IntegrityConfig:
    """The design's `integrity.yaml`, or the default (table checks only) when it has none."""
    path = design_dir / FILE_NAME
    if not path.exists():
        return default_config()
    return load_config(path)


def integrity_json_schema() -> dict[str, Any]:
    schema = IntegrityConfig.model_json_schema()
    schema["$schema"] = "https://json-schema.org/draft/2020-12/schema"
    schema["$id"] = SCHEMA_PATH.name
    schema["title"] = "IntegrityFile"
    return schema


def schema_text() -> str:
    return json.dumps(integrity_json_schema(), indent=2, sort_keys=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Integrity configuration schema")
    parser.add_argument("--write-schema", action="store_true", help=f"write {SCHEMA_PATH}")
    arguments = parser.parse_args(argv)
    if arguments.write_schema:
        write_fresh(SCHEMA_PATH, schema_text())
        return 0
    sys.stdout.write(schema_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
