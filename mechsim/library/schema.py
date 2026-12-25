"""Component type definitions and catalog files (LIB). Generates `schemas/component.json`.

A catalog file holds one or more component types and the catalog parts that instantiate them. Type-level facets name
the parameters that carry their values; parts supply those values as unit strings.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import re
import sys
from collections.abc import Callable, Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Annotated, Any, Literal, get_args

from pydantic import (
    BeforeValidator,
    ConfigDict,
    Discriminator,
    Field,
    PrivateAttr,
    Tag,
    ValidationError,
    ValidationInfo,
    ValidatorFunctionWrapHandler,
    WithJsonSchema,
    field_validator,
    model_validator,
)
from ruamel.yaml import YAML

from mechsim.schema_base import StrictModel, format_errors, one_line
from mechsim.textfiles import write_fresh
from mechsim.units import ANGULAR_SPEED, FREQUENCY, UnitError, dimensionality, dimensions_equal, parse_quantity

SCHEMA_PATH = Path(__file__).resolve().parents[2] / "schemas" / "component.json"
CATALOG_DIR = Path(__file__).resolve().parent / "catalog"

QUANTITY_PATTERN = r"^\s*[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?(\s+\S.*)?$"
_QUANTITY_SCHEMA = {"type": "string", "pattern": QUANTITY_PATTERN}

Name = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$")]
SemVer = Annotated[str, Field(pattern=r"^\d+\.\d+\.\d+$")]


def _parser(dimension: str) -> Callable[[Any], float]:
    def _parse(value: Any) -> float:
        return parse_quantity(value, dimension)

    return _parse


SIText = Annotated[float, WithJsonSchema(_QUANTITY_SCHEMA)]
LengthText = Annotated[float, BeforeValidator(_parser("[length]")), WithJsonSchema(_QUANTITY_SCHEMA)]
TorqueText = Annotated[
    float, BeforeValidator(_parser("[mass] * [length] ** 2 / [time] ** 2")), WithJsonSchema(_QUANTITY_SCHEMA)
]
SpeedText = Annotated[float, BeforeValidator(_parser(ANGULAR_SPEED)), WithJsonSchema(_QUANTITY_SCHEMA)]
FrequencyText = Annotated[float, BeforeValidator(_parser(FREQUENCY)), WithJsonSchema(_QUANTITY_SCHEMA)]
TemperatureText = Annotated[float, BeforeValidator(_parser("[temperature]")), WithJsonSchema(_QUANTITY_SCHEMA)]
TimeText = Annotated[float, BeforeValidator(_parser("[time]")), WithJsonSchema(_QUANTITY_SCHEMA)]

Category = Literal[
    "actuator",
    "driver",
    "sensor",
    "front_end",
    "transmission",
    "power",
    "safety",
    "body",
    "joint",
    "payload",
    "end_effector",
    "rope",
    "bearing",
    "fastener",
]
EndEffectorEvent = Literal["attach", "release"]
FailureMode = Literal["stuck", "noisy", "dropped", "forced_level"]
PinDirection = Literal["input", "output", "bidirectional", "power_in", "power_out", "ground"]
# What a sensor type's instances may name as the thing they read, and the fields that say how (DES-043).
SenseTarget = Literal["joint", "payload", "joint_reaction", "body"]
SenseField = Literal["position", "actuate_above", "reversed"]
# The neutral model's transmission forms (`mechsim/physics/neutral.py`): a form, not a component type.
TransmissionForm = Literal["belt_pulley", "lead_screw", "gear_pair"]
SignalKind = Literal["digital", "analog", "pwm", "step", "direction", "enable", "quadrature", "power", "ground", "coil"]

REQUIRED_BY_CATEGORY: dict[str, tuple[str, ...]] = {
    "transmission": ("ratio", "efficiency", "stiffness", "backlash", "self_locking", "slip"),
    "sensor": ("resolution", "noise", "delay", "sample_rate"),
    "payload": ("mass",),
    "end_effector": ("capacity",),
    "rope": ("axial_stiffness", "damping", "mass_per_length", "rest_length"),
    "bearing": (
        "dynamic_load_rating",
        "static_load_rating",
        "axial_factor",
        "static_factor",
        "static_radial_factor",
        "static_axial_factor",
        "roller",
        "rating_distance",
    ),
    "fastener": ("proof_load", "ultimate_load", "stress_area"),
}
# A catalog part carrying all of these is a member section a flexible body may take (LIB-030).
SECTION_PARAMETERS: tuple[str, ...] = ("area", "second_moment", "length", "elastic_modulus", "density")
ROPE_PARAMETERS: tuple[str, ...] = REQUIRED_BY_CATEGORY["rope"]
# A bearing part's ratings (LIB-038, INT-013); `rolling_diameter` is optional (tier `rolling`).
BEARING_PARAMETERS: tuple[str, ...] = REQUIRED_BY_CATEGORY["bearing"]
# A fastener grade part's loads (LIB-039, INT-010).
FASTENER_GRADE_PARAMETERS: tuple[str, ...] = REQUIRED_BY_CATEGORY["fastener"]
# The one category whose types may make each declaration (LIB-008).
DECLARING_CATEGORY: dict[str, str] = {"senses": "sensor", "acts_on": "safety", "transmission": "transmission"}
ATTACH_MOUNT = "attach"
ATTACH_CATEGORIES: tuple[str, ...] = ("payload", "end_effector")
END_EFFECTOR_EVENTS: tuple[str, ...] = ("attach", "release")


class CatalogError(ValueError):
    """A catalog file failed to load; the message names the file."""


# ===== Parameters ======================================================


class QuantityParameter(StrictModel):
    kind: Literal["quantity"] = "quantity"
    name: Name
    dimension: str = Field(min_length=1)
    default: SIText | None = None
    minimum: SIText | None = None
    minimum_exclusive: bool = Field(default=False, description="True: a value must lie strictly above the minimum")
    maximum: SIText | None = None
    nonzero: bool = Field(default=False, description="True: a value of exactly zero is out of bounds (LIB-040)")
    sweepable: bool = True
    description: str | None = None

    @model_validator(mode="before")
    @classmethod
    def _known_dimension(cls, data: Any) -> Any:
        if not isinstance(data, dict):
            return data
        dimension = data.get("dimension")
        if not isinstance(dimension, str):
            raise ValueError(f"parameter {data.get('name')!r} needs a dimension string, got {dimension!r}")
        try:
            dimensionality(dimension)
        except Exception as error:
            raise ValueError(f"parameter {data.get('name')!r}: unknown dimension {dimension!r}") from error
        return data

    @field_validator("default", "minimum", "maximum", mode="before")
    @classmethod
    def _parse(cls, value: Any, info: ValidationInfo) -> Any:
        if value is None:
            return None
        try:
            return parse_quantity(value, info.data["dimension"])
        except UnitError as error:
            raise ValueError(f"parameter {info.data.get('name')!r} {info.field_name}: {error}") from error

    @model_validator(mode="after")
    def _ordered(self) -> QuantityParameter:
        if self.minimum is not None and self.maximum is not None and self.minimum > self.maximum:
            raise ValueError(f"parameter {self.name!r}: minimum {self.minimum} above maximum {self.maximum}")
        if self.minimum_exclusive:
            if self.minimum is None:
                raise ValueError(f"parameter {self.name!r}: minimum_exclusive needs a minimum")
            if self.maximum is not None and self.minimum >= self.maximum:
                raise ValueError(
                    f"parameter {self.name!r}: exclusive minimum {self.minimum} leaves no value up to maximum "
                    f"{self.maximum}"
                )
        if self.default is not None:
            check_bounds(self, self.default)
        return self


class FlagParameter(StrictModel):
    kind: Literal["flag"]
    name: Name
    default: bool | None = None
    sweepable: bool = True
    description: str | None = None


def _parameter_kind(value: Any) -> str:
    if isinstance(value, dict):
        return str(value.get("kind", "quantity"))
    return str(getattr(value, "kind", "quantity"))


Parameter = Annotated[
    Annotated[QuantityParameter, Tag("quantity")] | Annotated[FlagParameter, Tag("flag")],
    Discriminator(_parameter_kind),
]


def check_bounds(parameter: QuantityParameter, value: float) -> None:
    if parameter.minimum is not None and value < parameter.minimum:
        raise ValueError(f"parameter {parameter.name!r} value {value} below minimum {parameter.minimum}")
    if parameter.minimum_exclusive and parameter.minimum is not None and value == parameter.minimum:
        raise ValueError(
            f"parameter {parameter.name!r} value {value} must lie above exclusive minimum {parameter.minimum}"
        )
    if parameter.maximum is not None and value > parameter.maximum:
        raise ValueError(f"parameter {parameter.name!r} value {value} above maximum {parameter.maximum}")
    if parameter.nonzero and value == 0.0:
        raise ValueError(f"parameter {parameter.name!r} value {value} must be nonzero")


class Tier(StrictModel):
    name: Name
    parameters: list[Name]


# ===== Facets ==========================================================


class MassFromParameter(StrictModel):
    source: Literal["parameter"]
    parameter: Name


class MassFromGeometry(StrictModel):
    source: Literal["geometry"]


class Mount(StrictModel):
    name: Name
    kind: Literal["face", "bolt_pattern", "shaft", "pad", "clamp"]
    offset: list[LengthText] = Field(min_length=3, max_length=3)


class MechanicalFacet(StrictModel):
    mass: MassFromParameter | MassFromGeometry = Field(discriminator="source")
    mounts: list[Mount]
    shaft_axis: list[float] | None = Field(default=None, min_length=3, max_length=3)

    @field_validator("shaft_axis")
    @classmethod
    def _unit_axis(cls, value: list[float] | None) -> list[float] | None:
        if value is None:
            return None
        norm = math.sqrt(sum(component * component for component in value))
        if abs(norm - 1.0) > 1e-6:
            raise ValueError(f"shaft_axis must be a unit vector, norm is {norm}")
        return value


class Pin(StrictModel):
    name: Name
    direction: PinDirection
    signal_kind: SignalKind
    voltage_rating: Name | None = None
    current_rating: Name | None = None


class ElectricalFacet(StrictModel):
    pins: list[Pin]


class AbsoluteMaximum(StrictModel):
    name: Name
    parameter: Name


class RatingsFacet(StrictModel):
    absolute_maximums: list[AbsoluteMaximum]
    holding_torque: Name | None = None
    torque_speed_curve: Literal["required", "none"] = "none"


class ThermalFacet(StrictModel):
    held_constant: Literal[True]
    temperature: TemperatureText


class PluginReference(StrictModel):
    python: Annotated[str, Field(pattern=r"^[A-Za-z_][A-Za-z0-9_.]*:[A-Za-z_][A-Za-z0-9_]*$")] | None = None
    cpp: Name | None = None

    @model_validator(mode="after")
    def _one_path(self) -> PluginReference:
        if self.python is None and self.cpp is None:
            raise ValueError("plugin needs a python import path, a cpp built-in name, or both")
        return self


class SerialOutput(StrictModel):
    """A quantity a serial device's data registers publish, by name and pint dimension (LIB-036)."""

    name: Name
    dimension: str = Field(min_length=1)

    @field_validator("dimension")
    @classmethod
    def _known_dimension(cls, value: str) -> str:
        try:
            dimensionality(value)
        except Exception as error:
            raise ValueError(f"dimension {value!r} is not a pint dimension: {error}") from error
        return value


class SerialFacet(StrictModel):
    """A type read over I2C or SPI (ADR 0018 "Serial device interface"): the outputs its parts' data registers
    publish; every part of the type carries a `serial_device` register map."""

    outputs: list[SerialOutput] = Field(min_length=1)

    @model_validator(mode="after")
    def _unique_outputs(self) -> SerialFacet:
        _unique([output.name for output in self.outputs], "serial output")
        return self


class SensesFacet(StrictModel):
    """What an instance of a sensor type says under `senses` (LIB-008, DES-043): which targets it may name, of which it
    names one, and the fields it takes, those it must give and those it may."""

    targets: list[SenseTarget] = Field(min_length=1, description="What an instance may name, exactly one of them")
    required: list[SenseField] = Field(default_factory=list, description="Fields every instance gives")
    optional: list[SenseField] = Field(default_factory=list, description="Fields an instance may give")

    def fields(self) -> tuple[SenseField, ...]:
        return (*self.required, *self.optional)

    @model_validator(mode="after")
    def _consistent(self) -> SensesFacet:
        _unique(list(self.targets), "target")
        _unique(list(self.fields()), "field")
        if "position" in self.fields() and "joint" not in self.targets:
            raise ValueError("field 'position' is a place along a joint, and 'joint' is not among the targets")
        return self


# ===== ComponentType ===================================================


class TypeForm(StrictModel):
    """A component type as its fields read one by one; `ComponentType` holds them to each other."""

    name: Name
    version: SemVer
    category: Category
    description: str | None = None
    parameters: list[Parameter] = Field(min_length=1)
    tiers: list[Tier] = Field(min_length=1)
    mechanical: MechanicalFacet
    electrical: ElectricalFacet
    ratings: RatingsFacet
    thermal: ThermalFacet
    failure_modes: list[FailureMode] = Field(default_factory=list)
    events: list[EndEffectorEvent] = Field(default_factory=list)
    serial: SerialFacet | None = None
    senses: SensesFacet | None = Field(
        default=None, description="Sensor types: what an instance senses. Absent: a joint, and no field"
    )
    acts_on: Literal["joint"] | None = Field(
        default=None, description="Safety types: 'joint' when an instance names the joint it holds. Absent: none"
    )
    transmission: TransmissionForm | None = Field(
        default=None, description="Transmission types: the neutral model's form a run builds. Absent: no run builds it"
    )
    plugin: PluginReference

    @field_validator("senses", "acts_on", "transmission", mode="wrap")
    @classmethod
    def _declared(cls, value: Any, handler: ValidatorFunctionWrapHandler, info: ValidationInfo) -> Any:
        """A declaration's error names its type: the field's place in the file alone does not."""
        try:
            return handler(value)
        except ValidationError as error:
            problems = "; ".join(format_errors(error))
            raise ValueError(f"type {info.data.get('name')!r} {info.field_name}: {problems}") from error

    def sensing(self) -> SensesFacet:
        """What an instance of this sensor type may say under `senses`; without a declaration a joint, and no field."""
        if self.senses is None:
            return SensesFacet(targets=["joint"])
        return self.senses

    def parameter(self, name: str) -> QuantityParameter | FlagParameter:
        for candidate in self.parameters:
            if candidate.name == name:
                return candidate
        raise KeyError(f"type {self.name!r} has no parameter {name!r}")

    def tier_parameters(self, tier: str) -> list[str]:
        """Parameter names active at `tier`: its own plus every lower tier's (tiers are additive, invariant 6)."""
        names: list[str] = []
        for candidate in self.tiers:
            names.extend(candidate.parameters)
            if candidate.name == tier:
                return names
        raise KeyError(f"type {self.name!r} has no tier {tier!r}")

    def tier_values(self, tier: str, values: Mapping[str, float | bool]) -> dict[str, float | bool]:
        """What a part at `tier` is read as: the values of its tier's parameters and every lower tier's. A value above
        the tier is not one of them, so listing it leaves the part's results as they are (invariant 6, LIB-006)."""
        active = set(self.tier_parameters(tier))
        return {name: value for name, value in values.items() if name in active}

    def parameter_tier(self, name: str) -> str:
        for candidate in self.tiers:
            if name in candidate.parameters:
                return candidate.name
        raise KeyError(f"type {self.name!r} has no parameter {name!r}")


class ComponentType(TypeForm):
    @model_validator(mode="after")
    def _consistent(self) -> ComponentType:
        problems = type_problems(self)
        if len(problems) > 0:
            raise ValueError("\n".join(problems))
        return self


def type_problems(kind: TypeForm, unread: Collection[str] = ()) -> list[str]:
    """What a type states that does not fit together, a line each (LIB-007). `unread` is what of its entry has a form
    that could not be read (`ReadType`): nothing is said to be missing that may be there."""
    where = f"type {kind.name!r}"
    known: str | None = kind.category
    if "category" in unread:
        known = None
    names = [parameter.name for parameter in kind.parameters]
    mounts = [mount.name for mount in kind.mechanical.mounts]
    problems: list[str] = []
    for values, what in (
        (names, "parameter"),
        ([tier.name for tier in kind.tiers], "tier"),
        ([pin.name for pin in kind.electrical.pins], "pin"),
        (mounts, "mount"),
        ([item.name for item in kind.ratings.absolute_maximums], "absolute maximum"),
        (list(kind.failure_modes), "failure mode"),
        (list(kind.events), "event"),
    ):
        problems.extend(f"duplicate {where} {what} {value!r}" for value in _twice(values))
    placed: list[str] = []
    for tier in kind.tiers:
        for name in tier.parameters:
            if name not in names and not may_hold(unread, "parameters", name):
                problems.append(f"{where} tier {tier.name!r} references unknown parameter {name!r}")
            placed.append(name)
    problems.extend(f"{where} parameter {name!r} is placed in more than one tier" for name in _twice(placed))
    if "tiers" not in unread:
        problems.extend(f"{where} parameter {name!r} belongs to no tier" for name in names if name not in placed)
    problems.extend(_reference_problems(kind, known, unread))
    for required in REQUIRED_BY_CATEGORY.get(known or "", ()):
        if required not in names and not may_hold(unread, "parameters", required):
            problems.append(f"{known} {where} must carry parameter {required!r}")
    for field, category in DECLARING_CATEGORY.items():
        if getattr(kind, field) is not None and known not in (None, category):
            problems.append(
                f"{where} declares {field!r}, which only a type of category {category!r} does; its category is "
                f"{known!r} (LIB-008)"
            )
    if known in ATTACH_CATEGORIES and ATTACH_MOUNT not in mounts and not may_hold(unread, "mounts", ATTACH_MOUNT):
        problems.append(f"{known} {where} must carry an {ATTACH_MOUNT!r} mount (LIB-031)")
    missing = [event for event in END_EFFECTOR_EVENTS if event not in kind.events]
    if known == "end_effector" and len(missing) > 0 and "events" not in unread:
        problems.append(f"end_effector {where} must list the events {missing} (LIB-031)")
    if known not in (None, "end_effector") and len(kind.events) > 0:
        problems.append(f"{where}: only an end_effector lists attach and release events (LIB-031)")
    if known == "sensor" and len(kind.failure_modes) == 0 and "failure_modes" not in unread:
        problems.append(
            f"sensor {where} must list the failure modes it supports under 'failure_modes', of "
            f"{', '.join(get_args(FailureMode))}"
        )
    if known == "transmission" and "slip" in names and not may_hold(unread, "parameters", "slip"):
        slip = kind.parameter("slip")
        if not isinstance(slip, QuantityParameter) or slip.default != 0.0:
            problems.append(f"transmission {where} parameter 'slip' must default to zero")
    return problems


def may_hold(unread: Collection[str], section: str, name: str) -> bool:
    """Whether what could not be read of a type may be the item `name` of `section`."""
    return section in unread or f"{section}.{name}" in unread


def _reference_problems(kind: TypeForm, category: str | None, unread: Collection[str]) -> list[str]:
    """A field that names a parameter names one of the type's, a quantity of the dimension the field has."""
    named: list[tuple[str, str | None, str]] = []
    if isinstance(kind.mechanical.mass, MassFromParameter):
        named.append((kind.mechanical.mass.parameter, "[mass]", "mechanical.mass"))
    for pin in kind.electrical.pins:
        if pin.voltage_rating is not None:
            named.append((pin.voltage_rating, "[mass] * [length] ** 2 / [time] ** 3 / [current]", "pin voltage"))
        if pin.current_rating is not None:
            named.append((pin.current_rating, "[current]", "pin current"))
    named.extend((item.parameter, None, f"absolute maximum {item.name!r}") for item in kind.ratings.absolute_maximums)
    if kind.ratings.holding_torque is not None:
        named.append((kind.ratings.holding_torque, "[mass] * [length] ** 2 / [time] ** 2", "holding_torque"))
    declared = {parameter.name: parameter for parameter in kind.parameters}
    # Of a parameter the category requires, its absence is told by that rule.
    if category == "end_effector" and "capacity" in declared:
        named.append(("capacity", "[mass]", "capacity"))
    if category == "payload" and "mass" in declared:
        named.append(("mass", "[mass]", "payload mass"))
    problems: list[str] = []
    for name, dimension, where in named:
        head = f"type {kind.name!r} {where}"
        parameter = declared.get(name)
        if parameter is None:
            if not may_hold(unread, "parameters", name):
                problems.append(f"{head} references unknown parameter {name!r}")
        elif not isinstance(parameter, QuantityParameter):
            problems.append(f"{head} references flag parameter {name!r}")
        elif dimension is not None and not dimensions_equal(parameter.dimension, dimension):
            problems.append(f"{head} parameter {name!r} must have dimension {dimension}")
    return list(dict.fromkeys(problems))


def _twice(values: Sequence[str]) -> list[str]:
    return [value for value in dict.fromkeys(values) if values.count(value) > 1]


def _unique(values: list[str], what: str) -> None:
    seen: set[str] = set()
    for value in values:
        if value in seen:
            raise ValueError(f"duplicate {what} {value!r}")
        seen.add(value)


# ===== CatalogPart =====================================================


class TorqueSpeedPoint(StrictModel):
    speed: SpeedText = Field(description="Shaft speed, for example '300 rpm'")
    torque: TorqueText

    @field_validator("speed", "torque")
    @classmethod
    def _non_negative(cls, value: float) -> float:
        if value < 0.0:
            raise ValueError("torque-speed values must be non-negative")
        return value


class LoadFactorPoint(StrictModel):
    """One row of a radial ball bearing's factor table (LIB-038, INT-013): at `ratio` = f0 Fa / C0r the limit e of
    Fa / Fr, and the factors X, Y of P = X Fr + Y Fa used above it (dimensionless)."""

    ratio: float = Field(ge=0.0, description="f0 Fa / C0r of this row")
    e: float = Field(gt=0.0, description="Limit of Fa / Fr at or below which P = Fr")
    x: float = Field(ge=0.0, description="Radial factor X above e")
    y: float = Field(ge=0.0, description="Axial factor Y above e")


FieldReference = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*\.[a-z][a-z0-9_]*$")]
_NUMBER_ONLY = r"^\s*[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?\s*$"


class _Register(StrictModel):
    """One register of a serial device's map (ADR 0018): its address, width in bytes, byte order and signedness."""

    name: Name
    address: int = Field(ge=0, le=255)
    width: int = Field(default=1, ge=1, le=4)
    byte_order: Literal["little", "big"] = "little"
    signed: bool = False

    def last_address(self) -> int:
        return self.address + self.width - 1


class ConstantRegister(_Register):
    """A read-only register holding a fixed value (WHO_AM_I)."""

    kind: Literal["constant"]
    value: int = Field(ge=0)


class RegisterField(StrictModel):
    """A writable bit field of a control register: its lowest bit and its width in bits."""

    name: Name
    low_bit: int = Field(ge=0, le=31)
    bits: int = Field(ge=1, le=32)


class ControlRegister(_Register):
    """A register firmware writes and reads back: its reset value and writable fields."""

    kind: Literal["control"]
    reset: int = Field(ge=0)
    fields: list[RegisterField] = Field(min_length=1)


class ReadyBit(StrictModel):
    """A data-ready bit, set by each new sample at the named rate table's rate and 0 while it is powered down."""

    bit: int = Field(ge=0, le=31)
    rate: Name


class StatusRegister(_Register):
    """A read-only register of data-ready bits."""

    kind: Literal["status"]
    reset: int = Field(ge=0)
    ready_bits: list[ReadyBit] = Field(min_length=1)


class DataRegister(_Register):
    """A read-only register holding one output's latest sample, in LSB of the named scale table's selected entry,
    sampled at the named rate table's selected rate; it holds `reset` while that rate is powered down."""

    kind: Literal["data"]
    reset: int = Field(ge=0)
    output: Name
    rate: Name
    scale: Name


Register = Annotated[ConstantRegister | ControlRegister | StatusRegister | DataRegister, Discriminator("kind")]


class RateCode(StrictModel):
    code: int = Field(ge=0)
    rate: FrequencyText = Field(gt=0.0)


class RateTable(StrictModel):
    """An output-data-rate field (`register.field`) mapped code to rate; `power_down` is the code that stops it."""

    name: Name
    field: FieldReference
    power_down: int = Field(ge=0)
    codes: list[RateCode] = Field(min_length=1)


class ScaleCode(StrictModel):
    """The value of one LSB at this code, a quantity of its outputs' dimension (for example '0.061e-3
    standard_gravity')."""

    code: int = Field(ge=0)
    lsb: Annotated[str, Field(pattern=QUANTITY_PATTERN)]


class ScaleTable(StrictModel):
    """A full-scale field (`register.field`) mapped code to the LSB of the data registers that name the table."""

    name: Name
    field: FieldReference
    codes: list[ScaleCode] = Field(min_length=1)


class SpiAccess(StrictModel):
    """How an SPI transaction's first byte reads or writes (round 7 ruling 8): the bit that marks a read and its level
    for a read; the register address is the byte with that bit cleared (the LSM6DSO: bit 7 set reads)."""

    read_bit: int = Field(ge=0, le=7)
    read_level: Literal[0, 1] = 1


class SerialDevice(StrictModel):
    """A part's register map (LIB-036, ADR 0018 "Serial device interface"): the interfaces it speaks, what it does
    with a write to a read-only or unmapped register (`acknowledge` and ignore, or `nack`), its SPI access convention
    (`spi`, required with the `spi` interface and refused without it, ruling 8), its registers, and its rate and
    full-scale tables. `placeholders` maps a register to why its values are not from the datasheet."""

    interfaces: list[Literal["i2c", "spi"]] = Field(min_length=1)
    write_policy: Literal["acknowledge", "nack"] = "acknowledge"
    spi: SpiAccess | None = None
    registers: list[Register] = Field(min_length=1)
    rates: list[RateTable] = Field(default_factory=list)
    scales: list[ScaleTable] = Field(default_factory=list)
    placeholders: dict[Name, Annotated[str, Field(min_length=1)]] = Field(default_factory=dict)

    def register(self, name: str) -> ConstantRegister | ControlRegister | StatusRegister | DataRegister:
        for register in self.registers:
            if register.name == name:
                return register
        raise KeyError(f"serial device has no register {name!r}")

    @model_validator(mode="after")
    def _consistent(self) -> SerialDevice:
        errors: list[str] = []
        _unique(list(self.interfaces), "serial interface")
        if "spi" in self.interfaces and self.spi is None:
            errors.append("interface spi needs `spi` (the read bit and its level, ruling 8)")
        if "spi" not in self.interfaces and self.spi is not None:
            errors.append("`spi` is given but the part does not speak spi")
        _unique([register.name for register in self.registers], "register")
        _unique([table.name for table in self.rates] + [table.name for table in self.scales], "rate or scale table")
        ordered = sorted(self.registers, key=lambda register: register.address)
        for earlier, later in itertools.pairwise(ordered):
            if later.address <= earlier.last_address():
                errors.append(
                    f"registers {earlier.name!r} ({earlier.address:#04x} to {earlier.last_address():#04x}) and "
                    f"{later.name!r} ({later.address:#04x}) overlap"
                )
        fields: dict[str, int] = {}
        for register in self.registers:
            width_bits = 8 * register.width
            if register.last_address() > 255:
                errors.append(f"register {register.name!r} runs past address 0xff")
            if isinstance(register, ConstantRegister):
                stored = ("value", register.value)
            else:
                stored = ("reset", register.reset)
            if stored[1] >= 1 << width_bits:
                errors.append(
                    f"register {register.name!r} {stored[0]} {stored[1]:#x} is wider than its {register.width} byte(s)"
                )
            if isinstance(register, ControlRegister):
                _unique([item.name for item in register.fields], f"register {register.name!r} field")
                taken = 0
                for item in register.fields:
                    mask = ((1 << item.bits) - 1) << item.low_bit
                    if item.low_bit + item.bits > width_bits:
                        errors.append(
                            f"register {register.name!r} field {item.name!r} (bits {item.low_bit} to "
                            f"{item.low_bit + item.bits - 1}) is wider than its {register.width} byte(s)"
                        )
                    if mask & taken != 0:
                        errors.append(f"register {register.name!r} field {item.name!r} overlaps another field")
                    taken |= mask
                    fields[f"{register.name}.{item.name}"] = item.bits
            if isinstance(register, StatusRegister):
                for ready in register.ready_bits:
                    if ready.bit >= width_bits:
                        errors.append(
                            f"register {register.name!r} ready bit {ready.bit} is outside its {width_bits} bits"
                        )
        rates = {table.name for table in self.rates}
        scales = {table.name for table in self.scales}
        tables: list[RateTable | ScaleTable] = [*self.rates, *self.scales]
        for table in tables:
            if table.field not in fields:
                errors.append(f"table {table.name!r} field {table.field!r} is no control register's field")
                continue
            codes = [item.code for item in table.codes]
            if isinstance(table, RateTable):
                codes.append(table.power_down)
            if len(set(codes)) != len(codes):
                errors.append(f"table {table.name!r} lists a code more than once (power-down included)")
            for code in codes:
                if code >= 1 << fields[table.field]:
                    errors.append(f"table {table.name!r} code {code} is wider than field {table.field!r}")
        used: set[str] = set()
        for register in self.registers:
            if isinstance(register, DataRegister):
                used.add(register.scale)
                if register.rate not in rates:
                    errors.append(f"register {register.name!r} names unknown rate table {register.rate!r}")
                if register.scale not in scales:
                    errors.append(f"register {register.name!r} names unknown scale table {register.scale!r}")
            if isinstance(register, StatusRegister):
                for ready in register.ready_bits:
                    if ready.rate not in rates:
                        errors.append(
                            f"register {register.name!r} ready bit {ready.bit} names unknown rate {ready.rate!r}"
                        )
        for table in self.scales:
            if table.name not in used:
                errors.append(f"scale table {table.name!r} is named by no data register")
        names = {register.name for register in self.registers}
        for key in self.placeholders:
            if key not in names:
                errors.append(f"placeholders: {key!r} is not a register")
        if len(errors) > 0:
            raise ValueError("; ".join(errors))
        return self


class FrameSelection(StrictModel):
    """The PD_SCK pulse count of a read and the channel and gain it selects for the next conversion."""

    pulses: int = Field(ge=1, le=255)
    channel: Annotated[str, Field(pattern=r"^[A-Z]$")]
    gain: float = Field(gt=0.0)


FRAME_FIELDS: tuple[str, ...] = (
    "word_bits",
    "signed",
    "data_rates",
    "selections",
    "power_up_selection",
    "settling_conversions",
    "power_down_time",
)


class FrameDevice(StrictModel):
    """A clocked serial converter's digital output (LIB-037, ADR 0018 "HX711 representation"): the conversion word,
    the data rates the part offers, the selections a read's pulse count makes, the selection at power-up, the
    conversions to settle after a channel or gain change, and how long the clock held high powers the part down.
    `placeholders` maps a field to why its value is not from the datasheet."""

    word_bits: int = Field(ge=1, le=32)
    signed: bool
    data_rates: list[Annotated[FrequencyText, Field(gt=0.0)]] = Field(min_length=1)
    selections: list[FrameSelection] = Field(min_length=1)
    power_up_selection: int
    settling_conversions: int = Field(ge=0)
    power_down_time: Annotated[TimeText, Field(gt=0.0)]
    placeholders: dict[Name, Annotated[str, Field(min_length=1)]] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _consistent(self) -> FrameDevice:
        errors: list[str] = []
        if len(set(self.data_rates)) != len(self.data_rates):
            errors.append("data_rates lists a rate more than once")
        pulses = [item.pulses for item in self.selections]
        if len(set(pulses)) != len(pulses):
            errors.append("selections list a pulse count more than once")
        for item in self.selections:
            if item.pulses <= self.word_bits:
                errors.append(f"selection of {item.pulses} pulses does not clock out the {self.word_bits}-bit word")
        if self.power_up_selection not in pulses:
            errors.append(f"power_up_selection {self.power_up_selection} is not a selection's pulse count")
        for key in self.placeholders:
            if key not in FRAME_FIELDS:
                errors.append(f"placeholders: {key!r} is not a frame field")
        if len(errors) > 0:
            raise ValueError("; ".join(errors))
        return self


class PartEntry(StrictModel):
    """A catalog part as written in the file: values are unit strings or flags, resolved by `CatalogPart.resolve`."""

    name: Name
    type: Name
    tier: Name
    description: str | None = None
    source: str | None = None
    values: dict[str, Annotated[str, WithJsonSchema(_QUANTITY_SCHEMA)] | bool]
    placeholders: list[Name] = Field(default_factory=list)
    torque_speed_curve: list[TorqueSpeedPoint] | None = Field(default=None, min_length=2)
    load_factor_table: list[LoadFactorPoint] | None = Field(
        default=None,
        min_length=2,
        description="A bearing part's e, X, Y by f0 Fa / C0r, ratios strictly increasing (LIB-038, INT-013)",
    )
    serial_device: SerialDevice | None = None
    frame_device: FrameDevice | None = None

    @field_validator("load_factor_table")
    @classmethod
    def _increasing_ratio(cls, value: list[LoadFactorPoint] | None) -> list[LoadFactorPoint] | None:
        if value is None:
            return None
        for earlier, later in itertools.pairwise(value):
            if later.ratio <= earlier.ratio:
                raise ValueError("load_factor_table ratios must be strictly increasing")
        return value

    @field_validator("torque_speed_curve")
    @classmethod
    def _increasing_speed(cls, value: list[TorqueSpeedPoint] | None) -> list[TorqueSpeedPoint] | None:
        if value is None:
            return None
        for earlier, later in itertools.pairwise(value):
            if later.speed <= earlier.speed:
                raise ValueError("torque_speed_curve speeds must be strictly increasing")
        return value


class CatalogPart(StrictModel):
    """A part resolved against its component type: every active parameter as an SI float or flag (LIB-033), those of its
    tier and the tiers below it; `unused` names the given values above its tier, checked and left out (LIB-006).

    Validation needs the type in context; build one with `CatalogPart.resolve(entry, component_type)`.
    """

    name: Name
    type: Name
    tier: Name
    description: str | None
    source: str | None
    values: dict[str, float | bool]
    unused: list[Name] = Field(default_factory=list)
    placeholders: list[Name]
    torque_speed_curve: list[TorqueSpeedPoint] | None
    load_factor_table: list[LoadFactorPoint] | None = None
    serial_device: SerialDevice | None = None
    serial_scales: dict[str, dict[int, float]] = Field(default_factory=dict)
    frame_device: FrameDevice | None = None

    @classmethod
    def resolve(
        cls,
        entry: PartEntry | dict[str, Any],
        component: ComponentType,
        overrides: dict[str, str | bool] | None = None,
    ) -> CatalogPart:
        """Resolve `entry` against `component`; `overrides` replace entry values for one run, then re-resolve."""
        return cls.model_validate(entry, context={"component_type": component, "overrides": overrides})

    @model_validator(mode="before")
    @classmethod
    def _resolve(cls, data: Any, info: ValidationInfo) -> Any:
        context = info.context
        if not isinstance(context, dict) or not isinstance(context.get("component_type"), ComponentType):
            raise ValueError("a catalog part resolves only against its component type: use CatalogPart.resolve")
        component: ComponentType = context["component_type"]
        entry = data
        if not isinstance(entry, PartEntry):
            entry = PartEntry.model_validate(data)
        overrides = context.get("overrides")
        raw_values = dict(entry.values)
        if overrides is not None:
            raw_values.update(overrides)
        if entry.type != component.name:
            raise ValueError(f"part {entry.name!r} is of type {entry.type!r}, resolved against {component.name!r}")
        given, scales, problems = _resolve_part(entry, component, raw_values)
        if len(problems) > 0:
            raise ValueError("\n".join(problems))
        values = component.tier_values(entry.tier, given)
        return {
            "name": entry.name,
            "type": entry.type,
            "tier": entry.tier,
            "description": entry.description,
            "source": entry.source,
            "values": values,
            "unused": [name for name in given if name not in values],
            "placeholders": list(entry.placeholders),
            "torque_speed_curve": entry.torque_speed_curve,
            "load_factor_table": entry.load_factor_table,
            "serial_device": entry.serial_device,
            "serial_scales": scales,
            "frame_device": entry.frame_device,
        }

    def parameter_values(self) -> dict[str, float | bool]:
        """Every active parameter of this part in SI floats (or flags), defaults filled in."""
        return dict(self.values)


def _resolve_part(
    entry: PartEntry, component: ComponentType, raw_values: dict[str, str | bool], unread: frozenset[str] = frozenset()
) -> tuple[dict[str, float | bool], dict[str, dict[int, float]], list[str]]:
    """The values and serial scales of a part of type `component`, and everything that is wrong with them, a line each
    (FAC-010). `unread` names the fields and values the file writes in a form that cannot be read: told elsewhere, not
    missing here."""
    resolved, problems = _resolve_values(entry, component, raw_values, unread)
    if "torque_speed_curve" not in unread:
        problems.extend(_curve_problems(entry, component, resolved))
    if entry.load_factor_table is not None:
        factor = resolved.get("static_factor")
        if component.category != "bearing":
            problems.append(f"part {entry.name!r}: type {component.name!r} takes no load_factor_table (LIB-038)")
        elif factor is None and ("static_factor" in raw_values or "static_factor" in unread):
            pass  # it is there and could not be read, which is told
        elif not isinstance(factor, float) or factor <= 0.0:
            problems.append(f"part {entry.name!r}: a load_factor_table needs a positive static_factor f0 (LIB-038)")
    scales: dict[str, dict[int, float]] = {}
    if "serial_device" not in unread:
        scales, wrong = _serial_scales(entry, component)
        problems.extend(wrong)
    return resolved, scales, problems


def _resolve_values(
    entry: PartEntry, component: ComponentType, raw_values: dict[str, str | bool], unread: frozenset[str]
) -> tuple[dict[str, float | bool], list[str]]:
    problems: list[str] = []
    try:
        _unique(list(entry.placeholders), f"part {entry.name!r} placeholder")
    except ValueError as error:
        problems.append(str(error))
    for placeholder in dict.fromkeys(entry.placeholders):
        if placeholder not in entry.values and placeholder not in unread:
            problems.append(f"part {entry.name!r} marks {placeholder!r} as placeholder but sets no value for it")
    resolved: dict[str, float | bool] = {}
    for key, raw in raw_values.items():
        try:
            parameter = component.parameter(key)
        except KeyError:
            problems.append(f"part {entry.name!r} sets unknown parameter {key!r} of type {component.name!r}")
            continue
        try:
            resolved[key] = _resolve_value(entry.name, parameter, raw)
        except ValueError as error:
            problems.append(str(error))
    if entry.tier not in [tier.name for tier in component.tiers]:
        problems.append(f"part {entry.name!r} selects tier {entry.tier!r} that type {component.name!r} does not name")
        return resolved, problems
    for name in component.tier_parameters(entry.tier):
        if name in raw_values or name in unread:
            continue
        parameter = component.parameter(name)
        if parameter.default is None:
            problems.append(f"part {entry.name!r} of type {component.name!r} is missing required parameter {name!r}")
            continue
        resolved[name] = parameter.default
    return resolved, problems


def _serial_scales(entry: PartEntry, component: ComponentType) -> tuple[dict[str, dict[int, float]], list[str]]:
    """LIB-036, LIB-037: the facets suit the type; every scale entry is a quantity of its outputs' dimension, in SI."""
    problems: list[str] = []
    if entry.frame_device is not None and component.category != "front_end":
        problems.append(
            f"part {entry.name!r}: a frame_device belongs to a front_end part, type {component.name!r} is "
            f"{component.category} (LIB-037)"
        )
    device = entry.serial_device
    if component.serial is None:
        if device is not None:
            problems.append(f"part {entry.name!r}: type {component.name!r} has no serial facet, so no serial_device")
        return {}, problems
    if device is None:
        problems.append(f"part {entry.name!r} of serial type {component.name!r} needs a serial_device (LIB-036)")
        return {}, problems
    dimensions = {output.name: output.dimension for output in component.serial.outputs}
    by_scale: dict[str, set[str]] = {}
    for register in device.registers:
        if isinstance(register, DataRegister):
            if register.output not in dimensions:
                problems.append(
                    f"part {entry.name!r} register {register.name!r} names output {register.output!r}, which type "
                    f"{component.name!r} does not have"
                )
                continue
            by_scale.setdefault(register.scale, set()).add(dimensions[register.output])
    resolved: dict[str, dict[int, float]] = {}
    for table in device.scales:
        values: dict[int, float] = {}
        for item in table.codes:
            try:
                values.update(_scale_value(entry, table.name, item, sorted(by_scale.get(table.name, set()))))
            except ValueError as error:
                problems.append(str(error))
        resolved[table.name] = values
    return resolved, problems


def _scale_value(entry: PartEntry, table: str, item: ScaleCode, dimensions: list[str]) -> dict[int, float]:
    where = f"part {entry.name!r} scale table {table!r} code {item.code}"
    if re.match(_NUMBER_ONLY, item.lsb) is not None:
        raise ValueError(f"{where}: lsb {item.lsb!r} has no unit")
    values: dict[int, float] = {}
    for dimension in dimensions:
        try:
            value = parse_quantity(item.lsb, dimension)
        except UnitError as error:
            raise ValueError(f"{where}: lsb {item.lsb!r} is not of dimension {dimension}: {error}") from error
        if value <= 0.0:
            raise ValueError(f"{where}: lsb {item.lsb!r} must be positive")
        values[item.code] = value
    return values


HOLDING_TORQUE_TOLERANCE = 1e-9


def _curve_problems(entry: PartEntry, component: ComponentType, resolved: dict[str, float | bool]) -> list[str]:
    """LIB-034: a torque-speed table where the type wants one, which starts at speed 0 with the holding torque."""
    curve = entry.torque_speed_curve
    if component.ratings.torque_speed_curve == "required" and curve is None:
        return [f"part {entry.name!r} of type {component.name!r} needs a torque_speed_curve"]
    if component.ratings.torque_speed_curve == "none" and curve is not None:
        return [f"part {entry.name!r}: type {component.name!r} takes no torque_speed_curve"]
    holding_name = component.ratings.holding_torque
    if curve is None or holding_name is None:
        return []
    first = curve[0]
    holding = resolved.get(holding_name)
    if first.speed != 0.0:
        torque = f"<{holding_name}>"
        if holding_name in resolved:
            torque = str(entry.values.get(holding_name, f"{holding:.12g} N*m"))
        return [
            f"part {entry.name!r}: torque_speed_curve must start at speed 0: add {{speed: 0 rpm, torque: {torque}}} "
            f"before its first point, the torque there being the part's {holding_name}"
        ]
    if isinstance(holding, bool) or holding is None:
        return []
    if abs(first.torque - holding) > HOLDING_TORQUE_TOLERANCE * max(abs(holding), 1.0):
        return [
            f"part {entry.name!r}: torque_speed_curve starts at {first.torque} N*m, "
            f"not the holding torque {holding} N*m"
        ]
    return []


def _resolve_value(part: str, parameter: QuantityParameter | FlagParameter, raw: str | bool) -> float | bool:
    if isinstance(parameter, FlagParameter):
        if not isinstance(raw, bool):
            raise ValueError(f"part {part!r} flag parameter {parameter.name!r} needs true or false, got {raw!r}")
        return raw
    if isinstance(raw, bool):
        raise ValueError(f"part {part!r} parameter {parameter.name!r} needs a quantity string, got {raw!r}")
    try:
        value = parse_quantity(raw, parameter.dimension)
    except UnitError as error:
        raise ValueError(
            f"part {part!r} parameter {parameter.name!r} expects dimension {parameter.dimension}: {error}"
        ) from error
    try:
        check_bounds(parameter, value)
    except ValueError as error:
        raise ValueError(f"part {part!r} {error} (given {raw!r})") from error
    return value


# ===== CatalogFile =====================================================


class CatalogFile(StrictModel):
    """Root of a file under `mechsim/library/catalog/` or in a user's catalog folder: component types and the parts that
    instantiate them. A part may be of a type another file of the catalog states."""

    model_config = ConfigDict(
        extra="forbid",
        strict=True,
        title="ComponentCatalogFile",
        json_schema_extra={
            "anyOf": [{"properties": {"types": {"minItems": 1}}}, {"properties": {"parts": {"minItems": 1}}}]
        },
    )

    types: list[ComponentType] = Field(
        description="The component types this file states; empty when all its parts are of types other files state."
    )
    parts: list[PartEntry] = Field(
        description="Catalog parts, each of a type stated in this file or in another file of the catalog."
    )

    _resolved: list[CatalogPart] = PrivateAttr(default_factory=list)

    def resolved_parts(self) -> list[CatalogPart]:
        """The file's parts resolved against their types; filled whenever the file validates."""
        return list(self._resolved)

    def component_type(self, name: str) -> ComponentType:
        for component in self.types:
            if component.name == name:
                return component
        raise KeyError(f"catalog file has no component type {name!r}")

    @model_validator(mode="after")
    def _resolve_parts(self, info: ValidationInfo) -> CatalogFile:
        """The validation context's `types` (type name to `ComponentType`) holds the types other files state, as
        `load_registry` gives them; without it only the file's own are known."""
        if len(self.types) + len(self.parts) == 0:
            raise ValueError("a catalog file states at least one type or part")
        problems: list[str] = []
        for names, what in (
            ([component.name for component in self.types], "component type"),
            ([part.name for part in self.parts], "catalog part"),
        ):
            twice = dict.fromkeys(name for name in names if names.count(name) > 1)
            problems.extend(f"duplicate {what} {name!r}" for name in twice)
        by_name: dict[str, ComponentType] = {}
        if isinstance(info.context, Mapping):
            by_name.update(info.context.get("types", {}))
        by_name.update({component.name: component for component in self.types})
        resolved: list[CatalogPart] = []
        for part in self.parts:
            if part.type not in by_name:
                problems.append(_unknown_type(part))
                continue
            try:
                resolved.append(CatalogPart.resolve(part, by_name[part.type]))
            except ValidationError as error:
                problems.extend(format_errors(error))
        if len(problems) > 0:
            raise ValueError("\n".join(problems))
        self._resolved = resolved
        return self


def _unknown_type(part: PartEntry) -> str:
    return (
        f"part {part.name!r} references unknown component type {part.type!r}, which neither this file nor another of "
        "the catalog states"
    )


def _parts_beside(data: Any, error: ValidationError, types: Mapping[str, ComponentType], all_types: bool) -> list[str]:
    """What is wrong with the parts of a catalog file whose form is refused by `error`, a line each: pydantic reads no
    part against its type then. A field or value it refused is left out, and a part without a name, type, tier or
    values that can be read. `types` are those other files state; a type that is not among them and not the file's is
    told only when they are `all_types`."""
    if not isinstance(data, Mapping) or not isinstance(data.get("parts"), list):
        return []
    known = dict(types)
    stated: set[str] = set()
    kinds = data.get("types")
    if isinstance(kinds, list):
        for raw in kinds:
            if isinstance(raw, Mapping):
                stated.add(str(raw.get("name")))
            try:
                kind = ComponentType.model_validate(raw)
            except ValidationError:
                continue
            known[kind.name] = kind
    places = [item["loc"] for item in error.errors(include_url=False) if item["loc"][:1] == ("parts",)]
    lines: list[str] = []
    for index, raw in enumerate(data["parts"]):
        if not isinstance(raw, Mapping):
            continue
        refused = [place[2:] for place in places if place[1:2] == (index,)]
        fields = {str(place[0]) for place in refused if len(place) == 1 or place[0] != "values"}
        values = {str(place[1]) for place in refused if len(place) > 1 and place[0] == "values"}
        read = {key: value for key, value in raw.items() if str(key) not in fields}
        if isinstance(read.get("values"), Mapping):
            read["values"] = {key: value for key, value in read["values"].items() if str(key) not in values}
        try:
            part = PartEntry.model_validate(read)
        except ValidationError:
            continue
        if part.type in known:
            lines.extend(_resolve_part(part, known[part.type], dict(part.values), frozenset(fields | values))[2])
        elif all_types and part.type not in stated:
            lines.append(_unknown_type(part))
    return lines


def yaml_loader() -> YAML:
    """Round-trip YAML (L6) with the indentation the shipped files use, so a rewrite keeps them byte-identical."""
    yaml = YAML(typ="rt")
    yaml.indent(mapping=2, sequence=4, offset=2)
    yaml.width = 120
    yaml.preserve_quotes = True
    return yaml


# ===== What can be read of a refused type ===============================


@dataclass(frozen=True)
class ReadType:
    """A type of a catalog file whose entry pydantic refuses, as far as it can be read: `kind` without the fields and
    items of a wrong form, a stand-in where one is required, and `unread` naming them (`parameters.<name>`,
    `pins.<name>`, `mounts.<name>`, else the top field or the whole list). `refused` is false when its form is right
    and only its parts do not fit together."""

    index: int
    kind: TypeForm
    unread: frozenset[str]
    refused: bool


# What stands in for a required field that is missing or of a wrong form, by its place.
_STAND_INS: dict[tuple[str, ...], Any] = {
    ("name",): "unread",
    ("version",): "0.0.0",
    ("category",): "body",
    ("parameters",): [{"name": "unread", "dimension": "dimensionless"}],
    ("tiers",): [{"name": "unread", "parameters": []}],
    ("mechanical",): {"mass": {"source": "geometry"}, "mounts": []},
    ("mechanical", "mass"): {"source": "geometry"},
    ("mechanical", "mounts"): [],
    ("electrical",): {"pins": []},
    ("electrical", "pins"): [],
    ("ratings",): {"absolute_maximums": []},
    ("ratings", "absolute_maximums"): [],
    ("thermal",): {"held_constant": True, "temperature": "298.15 K"},
    ("plugin",): {"python": "unread:unread"},
}
_NAMED_LISTS: dict[tuple[str, ...], str] = {
    ("parameters",): "parameters",
    ("electrical", "pins"): "pins",
    ("mechanical", "mounts"): "mounts",
}


def _plain(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_plain(item) for item in value]
    return value


def _leave_out(entry: dict[str, Any], place: tuple[str | int, ...], absent: bool, unread: set[str]) -> bool:
    """Take out of `entry` what the error at `place` is about, or what lacks the field it is about when that is
    `absent`; False when there is nothing to take. An error's place also holds the names of union branches, which are
    no keys."""
    keys: list[str | int] = []
    held: Any = entry
    holders: list[Any] = []
    for key in place:
        there = isinstance(held, dict) and key in held
        if there or (isinstance(held, list) and isinstance(key, int) and key < len(held)):
            keys.append(key)
            holders.append(held)
            held = held[key]
    if absent and (*keys, place[-1]) in _STAND_INS:
        keys.append(place[-1])
        holders.append(held)
    while len(keys) > 0:
        where = tuple(keys)
        for section, name in _NAMED_LISTS.items():
            if where == section[: len(where)]:
                unread.add(name)
            elif where[: len(section)] == section:
                item = holders[len(section)][where[len(section)]]
                label = name
                if isinstance(item, dict) and isinstance(item.get("name"), str):
                    label = f"{name}.{item['name']}"
                unread.add(label)
        if where[0] not in ("parameters", "electrical", "mechanical"):
            unread.add(str(where[0]))
        if where == ("parameters",):
            unread.add("tiers")
        stand_in = _STAND_INS.get(where)  # type: ignore[arg-type]
        if stand_in is None:
            del holders[-1][keys[-1]]
            return True
        if holders[-1].get(keys[-1]) != stand_in:
            holders[-1][keys[-1]] = _plain(stand_in)
            return True
        keys.pop()
        holders.pop()
    return False


def _read_type(index: int, entry: dict[str, Any]) -> ReadType | None:
    unread: set[str] = set()
    refused = False
    stated = str(entry.get("name"))
    while True:
        try:
            kind = TypeForm.model_validate(entry).model_copy(update={"name": stated})
            return ReadType(index, kind, frozenset(unread), refused)
        except ValidationError as error:
            refused = True
            first = error.errors(include_url=False)[0]
            if not _leave_out(entry, first["loc"], first["type"] == "missing", unread):
                return None


def refused_types(data: Any) -> list[ReadType]:
    """The types of a catalog file that pydantic refuses, as far as each can be read."""
    if not isinstance(data, Mapping) or not isinstance(data.get("types"), list):
        return []
    found: list[ReadType] = []
    for index, raw in enumerate(data["types"]):
        if not isinstance(raw, Mapping):
            continue
        try:
            ComponentType.model_validate(raw)
        except ValidationError:
            read = _read_type(index, _plain(raw))
            if read is not None:
                found.append(read)
    return found


def _types_beside(data: Any) -> list[str]:
    """What does not fit together in the types whose form is refused, which pydantic then does not look at."""
    lines: list[str] = []
    for read in refused_types(data):
        if read.refused:
            lines.extend(f"types.{read.index}: {line}" for line in type_problems(read.kind, read.unread))
    return lines


class _StatedTypes(StrictModel):
    model_config = ConfigDict(extra="ignore", strict=True, title="ComponentCatalogFile")

    types: list[ComponentType] = Field(default_factory=list)


def read_catalog(path: Path) -> Any:
    try:
        return yaml_loader().load(path.read_text(encoding="utf-8"))
    except Exception as error:
        raise CatalogError(f"{path}: YAML parse error: {one_line(error)}") from error


def _refused(path: Path, lines: Iterable[str]) -> CatalogError:
    return CatalogError("\n".join(f"{path}: {line}" for line in dict.fromkeys(lines)))


def stated_types(path: Path, data: Any, known: Mapping[str, ComponentType] | None = None) -> list[ComponentType]:
    """The types the catalog file `path` states, before its parts are read; `data` is `read_catalog(path)`. When one is
    refused, so is the file; with `known`, the types read so far, what is wrong with its parts is told as well."""
    if not isinstance(data, Mapping):
        return []
    try:
        return _StatedTypes.model_validate(dict(data)).types
    except ValidationError as error:
        lines = format_errors(error)
        if known is not None:
            try:
                CatalogFile.model_validate(data)
            except ValidationError as whole:
                lines = [*format_errors(whole), *_parts_beside(data, whole, known, all_types=False)]
            lines.extend(_types_beside(data))
        raise _refused(path, lines) from error


def catalog_file(path: Path, data: Any, types: Mapping[str, ComponentType] | None = None) -> CatalogFile:
    """`data` (`read_catalog(path)`) as a catalog file, its parts resolved against its own types and `types`."""
    try:
        return CatalogFile.model_validate(data, context={"types": types or {}})
    except ValidationError as error:
        lines = format_errors(error)
        if all(len(item["loc"]) > 0 for item in error.errors(include_url=False)):
            lines.extend(_parts_beside(data, error, types or {}, all_types=types is not None))
        raise _refused(path, lines) from error


def load_catalog_file(path: Path, types: Mapping[str, ComponentType] | None = None) -> CatalogFile:
    return catalog_file(path, read_catalog(path), types)


def component_json_schema() -> dict[str, Any]:
    schema = CatalogFile.model_json_schema()
    schema["$schema"] = "https://json-schema.org/draft/2020-12/schema"
    schema["$id"] = SCHEMA_PATH.name
    return schema


def schema_text() -> str:
    return json.dumps(component_json_schema(), indent=2, sort_keys=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Component catalog schema")
    parser.add_argument("--write-schema", action="store_true", help=f"write {SCHEMA_PATH}")
    arguments = parser.parse_args(argv)
    if arguments.write_schema:
        write_fresh(SCHEMA_PATH, schema_text())
        return 0
    sys.stdout.write(schema_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
