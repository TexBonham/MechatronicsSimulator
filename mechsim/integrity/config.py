"""Integrity configuration (INT-002, INT-003, INT-036): which checks apply to a design, each one's fidelity tier and
parameters, from `integrity.yaml` beside the design file. Generates `schemas/integrity.json`; each registered
check's entry is generated from its parameters model, so a new check adds its own schema entry (INT-001).

`rope_snap` is a tier 2 entry with no post-run check: listed, the engine snaps a rope over its breaking tension during
the run; absent, no rope snaps (INT-031, round 5 ruling 53). Halting on a tier 1 crossing is the test case's field, not
this file's (round 5 rulings 4, 50). `thermal` is the thermal check slot v1 accepts and does not evaluate (INT-036)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Annotated, Any, Literal, Union, cast

from pydantic import Field, JsonValue, ValidationError, create_model, model_validator

from mechsim.integrity.plugin import IntegrityCheck, IntegrityError
from mechsim.integrity.registry import discover
from mechsim.integrity.rules.plugin import DesignRule
from mechsim.integrity.rules.registry import discover as discover_rules
from mechsim.materials.schema import yaml_loader
from mechsim.schema_base import StrictModel, format_errors

SCHEMA_PATH = Path(__file__).resolve().parents[2] / "schemas" / "integrity.json"
FILE_NAME = "integrity.yaml"
TABLE_CHECKS = ("strength", "deflection")
ROPE_SNAP = "rope_snap"
REGISTRY = discover()
RULES = discover_rules()
if ROPE_SNAP in REGISTRY:
    raise IntegrityError(f"check name {ROPE_SNAP!r} is the tier 2 rope snap entry of integrity.yaml")


def _entry_model(check: IntegrityCheck) -> type[StrictModel]:
    literal = cast(Any, Literal)
    tier_type: Any = literal[check.tiers]
    parameters: Any
    try:
        check.parameters()
        parameters = (check.parameters, Field(default_factory=check.parameters))
    except ValidationError:
        parameters = (check.parameters, ...)
    title = "".join(part.capitalize() for part in check.name.split("_"))
    model: type[StrictModel] = create_model(
        f"{title}CheckEntry",
        __base__=StrictModel,
        check=(literal[check.name], ...),
        tier=(tier_type, Field(default=check.tiers[0], description="Fidelity tier (INT-003).")),
        parameters=parameters,
    )
    return model


class RopeSnapEntry(StrictModel):
    """Tier 2 rope snap (INT-031, round 5 ruling 53): a rope whose tension passes its breaking tension snaps and drops
    its load. Absent: no rope snaps, whatever breaking tension the design states."""

    check: Literal["rope_snap"]
    tier: Literal[2] = Field(default=2, description="Fidelity tier (INT-003); rope snap is tier 2 only.")


ENTRY_MODELS = (*(_entry_model(check) for check in REGISTRY.values()), RopeSnapEntry)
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
        their first tier with default parameters when not listed (INT-022 needs them)."""
        listed: dict[str, Any] = {str(entry.check): entry for entry in self.checks if str(entry.check) != ROPE_SNAP}
        out: list[tuple[IntegrityCheck, int, StrictModel]] = []
        for name in TABLE_CHECKS:
            if name not in listed:
                check = REGISTRY[name]
                out.append((check, check.tiers[0], check.parameters()))
        for name, entry in listed.items():
            out.append((REGISTRY[name], int(entry.tier), entry.parameters))
        return out

    def rope_snap(self) -> bool:
        return any(str(entry.check) == ROPE_SNAP for entry in self.checks)


def default_config() -> IntegrityConfig:
    return IntegrityConfig(schema_version=1)


def parse_config(data: Any, origin: str) -> IntegrityConfig:
    try:
        return IntegrityConfig.model_validate(data)
    except ValidationError as error:
        raise IntegrityError("\n".join(f"{origin}: {line}" for line in format_errors(error))) from error


def load_config(path: Path) -> IntegrityConfig:
    try:
        data = yaml_loader().load(path.read_text(encoding="utf-8"))
    except Exception as error:
        raise IntegrityError(f"{path}: cannot read integrity configuration: {error}") from error
    return parse_config(data, str(path))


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
        SCHEMA_PATH.write_text(schema_text(), encoding="utf-8")
        return 0
    sys.stdout.write(schema_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
