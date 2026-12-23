"""Quantity strings in data files, plain SI floats inside (ruling L5, ADR 0012).

pint takes a radian for dimensionless, so an angle and a ratio, or an angular speed and a frequency, look alike to it.
Here the angle is a dimension of its own, `[angle]`: dimension strings may name it, and the four are told apart
(INV-003). The SI magnitudes are pint's own, since the radian stays the base unit."""

from __future__ import annotations

import re
from collections.abc import Mapping
from typing import Annotated, Any

import pint
from pydantic import BeforeValidator

ANGLE = "[angle]"
RATIO = "dimensionless"
ANGULAR_SPEED = "[angle] / [time]"
FREQUENCY = "1 / [time]"
TRAVEL_PER_ANGLE = "[length] / [angle]"
ROTATIONAL_STIFFNESS = "[mass] * [length] ** 2 / [time] ** 2 / [angle]"
ROTATIONAL_DAMPING = "[mass] * [length] ** 2 / [time] / [angle]"
# Kind -> what a message calls it, and the units it is written in.
KINDS = {
    ANGLE: ("an angle", "rad, deg or turn"),
    RATIO: ("a ratio", "a bare number or a percentage"),
    ANGULAR_SPEED: ("an angular speed", "rad/s, deg/s or rpm"),
    FREQUENCY: ("a frequency", "Hz"),
    TRAVEL_PER_ANGLE: ("a travel per angle", "mm/turn or mm/rad"),
}
# A value of these without its angle is off by 2 pi or by 57.3 as often as not. In the other kinds with an angle in them
# (N m/rad, N m s/rad, rad/s^2) the unit without it is read per radian, as SI writes it.
_ANGLE_STATED = (ANGLE, ANGULAR_SPEED, TRAVEL_PER_ANGLE)
# Units of a level: pint reads 40 dB as the power ratio 1e4, where a gain of 40 dB is 100.
_LEVELS = {"decibel", "neper", "octave", "decade"}
_LEADING_NUMBER = re.compile(r"^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?(\s|$)")


def _angle_registry() -> pint.UnitRegistry:
    registry = pint.UnitRegistry(on_redefinition="ignore")
    registry.define(f"radian = {ANGLE} = rad")
    # pint resolved every unit built on the radian (deg, turn, rpm) when it loaded its table; resolve them again.
    registry._build_cache()
    return registry


_registry = _angle_registry()


class UnitError(ValueError):
    """A quantity string could not be parsed or has the wrong dimension."""


def dimensionality(dimension: str) -> Mapping[str, Any]:
    """The exponents of a dimension string (or of a unit); an unknown one raises pint's error."""
    found: Mapping[str, Any] = _registry.get_dimensionality(dimension)
    return found


def dimensions_equal(left: str, right: str) -> bool:
    return bool(dimensionality(left) == dimensionality(right))


def read_quantity(text: Any) -> Any:
    """The pint quantity of a quantity string of any dimension, finite in SI."""
    if isinstance(text, bool) or not isinstance(text, str):
        raise UnitError(f"quantity must be a string with a unit, got {text!r}")
    stripped = text.strip()
    if stripped == "":
        raise UnitError("quantity string is empty")
    if _LEADING_NUMBER.match(stripped) is None:
        raise UnitError(f"quantity {text!r} must start with a number followed by its unit")
    try:
        quantity = _registry.Quantity(stripped)
        value = float(quantity.to_base_units().magnitude)
    except Exception as error:
        raise UnitError(f"cannot parse quantity {text!r}: {error}") from error
    if value != value or value in (float("inf"), float("-inf")):
        raise UnitError(f"quantity {text!r} is not finite")
    return quantity


def si_value(quantity: Any) -> float:
    return float(quantity.to_base_units().magnitude)


def has_offset(quantity: Any) -> bool:
    """Its unit's zero is not SI's (degC, degF), so its value is a level and not a difference."""
    return float(_registry.Quantity(0.0, quantity.units).to_base_units().magnitude) != 0.0


def _unit_names(quantity: Any) -> set[str]:
    """The quantity's units by name, their prefixes left out."""
    return {_registry.parse_unit_name(name)[0][1] for name, _ in quantity.unit_items()}


def _kind(dimension: Mapping[str, Any]) -> tuple[str, str] | None:
    for kind, words in KINDS.items():
        if dimensionality(kind) == dimension:
            return words
    return None


def _expected(dimension: str) -> str:
    words = _kind(dimensionality(dimension))
    if words is None:
        return f"expected {dimension}"
    return f"expected {words[0]} ({words[1]})"


def _without_angle(dimension: Mapping[str, Any]) -> dict[str, Any]:
    return {name: power for name, power in dimension.items() if name != ANGLE}


def dimension_fits(given: str, expected: str) -> bool:
    """A declared dimension suits a field of another: the same, or the field's without an angle it may leave out."""
    if dimensions_equal(given, expected):
        return True
    return _angle_optional(dimensionality(expected)) and dict(dimensionality(given)) == _without_angle(
        dimensionality(expected)
    )


def _angle_optional(expected: Mapping[str, Any]) -> bool:
    return ANGLE in expected and not any(dimensionality(kind) == expected for kind in _ANGLE_STATED)


def dimension_problem(quantity: Any, dimension: str) -> str | None:
    """Why a quantity (`read_quantity`) is not of `dimension`, as the end of a sentence that starts with the quantity;
    None when it is. An angle, a ratio, an angular speed and a frequency are four kinds (INV-003)."""
    expected = dimensionality(dimension)
    given: Mapping[str, Any] = quantity.dimensionality
    names = _unit_names(quantity)
    if given == expected:
        if expected == dimensionality(FREQUENCY) and "hertz" not in names:
            return f"does not state Hz; {_expected(dimension)}"
        if expected == dimensionality(RATIO) and len(names & _LEVELS) > 0:
            return f"is a level; {_expected(dimension)}"
        return None
    if len(names) == 0:
        return f"has no unit; {_expected(dimension)}"
    if _angle_optional(expected) and dict(given) == _without_angle(expected):
        if "hertz" not in names:
            return None
        return f"states Hz and no angle, which are 2 pi apart; {_expected(dimension)}"
    if given == dimensionality(FREQUENCY) and "hertz" not in names:
        return f"states neither Hz nor an angle; {_expected(dimension)}"
    words = _kind(given)
    if words is not None:
        return f"is {words[0]}; {_expected(dimension)}"
    return f"has dimension {given}, {_expected(dimension)}"


def parse_quantity(text: Any, dimension: str) -> float:
    """Parse a quantity string such as "2.5 kg" into its SI base-unit magnitude.

    `dimension` is a pint dimensionality string such as "[length]", "[mass] / [length] ** 3" or "[angle] / [time]". A
    bare number is a ratio and nothing else: units are explicit in files.
    """
    quantity = read_quantity(text)
    problem = dimension_problem(quantity, dimension)
    if problem is not None:
        raise UnitError(f"quantity {text!r} {problem}")
    return si_value(quantity)


def quantity_field(dimension: str) -> Any:
    """Annotated float type for a pydantic field: accepts a unit string, stores the SI magnitude."""

    def _validate(value: Any) -> float:
        if isinstance(value, float) and not isinstance(value, bool):
            raise UnitError(f"expected a quantity string with a unit, got bare number {value!r}")
        return parse_quantity(value, dimension)

    return Annotated[float, BeforeValidator(_validate)]


Length = quantity_field("[length]")
Mass = quantity_field("[mass]")
Time = quantity_field("[time]")
Angle = quantity_field(ANGLE)
Ratio = quantity_field(RATIO)
Force = quantity_field("[mass] * [length] / [time] ** 2")
Torque = quantity_field("[mass] * [length] ** 2 / [time] ** 2")
Stiffness = quantity_field("[mass] / [time] ** 2")
RotationalStiffness = quantity_field(ROTATIONAL_STIFFNESS)
RotationalDamping = quantity_field(ROTATIONAL_DAMPING)
Pressure = quantity_field("[mass] / [length] / [time] ** 2")
Density = quantity_field("[mass] / [length] ** 3")
Velocity = quantity_field("[length] / [time]")
Acceleration = quantity_field("[length] / [time] ** 2")
Voltage = quantity_field("[mass] * [length] ** 2 / [time] ** 3 / [current]")
Current = quantity_field("[current]")
AngularSpeed = quantity_field(ANGULAR_SPEED)
Frequency = quantity_field(FREQUENCY)
Inertia = quantity_field("[mass] * [length] ** 2")
Area = quantity_field("[length] ** 2")
SecondMomentOfArea = quantity_field("[length] ** 4")
Temperature = quantity_field("[temperature]")
