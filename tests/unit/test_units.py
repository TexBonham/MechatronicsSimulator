"""Quantity strings parse to SI floats and reject everything else (L5, ADR 0012)."""

from __future__ import annotations

import math
import re

import pytest
from pydantic import BaseModel, ValidationError

from mechsim import units


class _Model(BaseModel):
    length: units.Length
    mass: units.Mass
    angle: units.Angle


@pytest.mark.parametrize(
    ("text", "dimension", "expected"),
    [
        ("2.5 kg", "[mass]", 2.5),
        ("1500 g", "[mass]", 1.5),
        ("40 cm", "[length]", 0.4),
        ("1 inch", "[length]", 0.0254),
        ("2 N*m", "[mass] * [length] ** 2 / [time] ** 2", 2.0),
        ("3 kN", "[mass] * [length] / [time] ** 2", 3000.0),
        ("70 GPa", "[mass] / [length] / [time] ** 2", 70e9),
        ("2700 kg/m**3", "[mass] / [length] ** 3", 2700.0),
        ("1 kHz", "1 / [time]", 1000.0),
        ("12 V", "[mass] * [length] ** 2 / [time] ** 3 / [current]", 12.0),
        ("  5 mm  ", "[length]", 0.005),
        ("-3 m", "[length]", -3.0),
        ("0 m", "[length]", 0.0),
        ("1e-3 s", "[time]", 1e-3),
    ],
)
def test_parse_quantity_to_si(text: str, dimension: str, expected: float) -> None:
    assert math.isclose(units.parse_quantity(text, dimension), expected, rel_tol=1e-12, abs_tol=1e-15)


# ===== The four kinds pint takes for two (INV-003) =======================

ANGLE = "expected an angle (rad, deg or turn)"
RATIO = "expected a ratio (a bare number or a percentage)"
SPEED = "expected an angular speed (rad/s, deg/s or rpm)"
FREQUENCY = "expected a frequency (Hz)"


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("text", "kind", "expected"),
    [
        ("1.5 rad", units.ANGLE, 1.5),
        ("90 deg", units.ANGLE, math.pi / 2),
        ("0.5 turn", units.ANGLE, math.pi),
        ("20 mrad", units.ANGLE, 0.02),
        ("0 deg", units.ANGLE, 0.0),
        ("-30 deg", units.ANGLE, -math.pi / 6),
        ("0.25", units.RATIO, 0.25),
        ("5 percent", units.RATIO, 0.05),
        ("2 mV/V", units.RATIO, 0.002),
        ("-20", units.RATIO, -20.0),
        ("2 rad/s", units.ANGULAR_SPEED, 2.0),
        ("180 deg/s", units.ANGULAR_SPEED, math.pi),
        ("60 rpm", units.ANGULAR_SPEED, 2.0 * math.pi),
        ("2 Hz", units.FREQUENCY, 2.0),
        ("1.5 kHz", units.FREQUENCY, 1500.0),
        ("1 mHz", units.FREQUENCY, 0.001),
    ],
)
def test_each_of_the_four_kinds_in_its_own_units(text: str, kind: str, expected: float) -> None:
    assert math.isclose(units.parse_quantity(text, kind), expected, rel_tol=1e-12)


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("text", "kind", "message"),
    [
        ("0.05", units.ANGLE, f"quantity '0.05' has no unit; {ANGLE}"),
        ("0", units.ANGLE, f"quantity '0' has no unit; {ANGLE}"),
        ("5 percent", units.ANGLE, f"quantity '5 percent' is a ratio; {ANGLE}"),
        ("2 rpm", units.ANGLE, f"quantity '2 rpm' is an angular speed; {ANGLE}"),
        ("2 sr", units.ANGLE, f"quantity '2 sr' has dimension [angle] ** 2, {ANGLE}"),
        ("5 mm", units.ANGLE, f"quantity '5 mm' has dimension [length], {ANGLE}"),
        ("3 deg", units.RATIO, f"quantity '3 deg' is an angle; {RATIO}"),
        ("0.1 rad", units.RATIO, f"quantity '0.1 rad' is an angle; {RATIO}"),
        ("2 Hz", units.RATIO, f"quantity '2 Hz' is a frequency; {RATIO}"),
        ("40 dB", units.RATIO, f"quantity '40 dB' is a level; {RATIO}"),
        ("5 kg", units.RATIO, f"quantity '5 kg' has dimension [mass], {RATIO}"),
        ("2 Hz", units.ANGULAR_SPEED, f"quantity '2 Hz' is a frequency; {SPEED}"),
        ("2", units.ANGULAR_SPEED, f"quantity '2' has no unit; {SPEED}"),
        ("2 1/s", units.ANGULAR_SPEED, f"quantity '2 1/s' states neither Hz nor an angle; {SPEED}"),
        ("2 rad", units.ANGULAR_SPEED, f"quantity '2 rad' is an angle; {SPEED}"),
        ("60 rpm", units.FREQUENCY, f"quantity '60 rpm' is an angular speed; {FREQUENCY}"),
        ("6 rad/s", units.FREQUENCY, f"quantity '6 rad/s' is an angular speed; {FREQUENCY}"),
        ("2 1/s", units.FREQUENCY, f"quantity '2 1/s' does not state Hz; {FREQUENCY}"),
        ("1 ms", units.FREQUENCY, f"quantity '1 ms' has dimension [time], {FREQUENCY}"),
    ],
)
def test_one_of_the_four_kinds_is_refused_for_another(text: str, kind: str, message: str) -> None:
    with pytest.raises(units.UnitError) as refused:
        units.parse_quantity(text, kind)
    assert str(refused.value) == message


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("text", "kind", "expected"),
    [
        ("2 N*m/rad", units.ROTATIONAL_STIFFNESS, 2.0),
        ("2 N*m", units.ROTATIONAL_STIFFNESS, 2.0),
        ("2 N*m/deg", units.ROTATIONAL_STIFFNESS, 2.0 * 180.0 / math.pi),
        ("3 N*m*s/rad", units.ROTATIONAL_DAMPING, 3.0),
        ("3 N*m*s", units.ROTATIONAL_DAMPING, 3.0),
        ("3 N*m*s/deg", units.ROTATIONAL_DAMPING, 3.0 * 180.0 / math.pi),
        ("3 N*m/rpm", units.ROTATIONAL_DAMPING, 3.0 * 60.0 / (2.0 * math.pi)),
        ("4 rad/s**2", "[angle] / [time] ** 2", 4.0),
        ("4 1/s**2", "[angle] / [time] ** 2", 4.0),
        ("90 deg/s**2", "[angle] / [time] ** 2", math.pi / 2),
        ("90 deg/s / Hz ** 0.5", "[angle] / [time] ** 0.5", math.pi / 2),
        ("40 mm/turn", units.TRAVEL_PER_ANGLE, 0.04 / (2.0 * math.pi)),
        ("5 mm/rad", units.TRAVEL_PER_ANGLE, 0.005),
    ],
)
def test_a_compound_unit_is_read_per_radian_whatever_its_angle_unit(text: str, kind: str, expected: float) -> None:
    """A unit per degree is 180 / pi of the same number per radian, one per turn 1 / (2 pi) of it; a missing angle is
    the radian in the kinds that may leave it out."""
    assert math.isclose(units.parse_quantity(text, kind), expected, rel_tol=1e-12)


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("text", "kind", "message"),
    [
        ("3 N*m/Hz", units.ROTATIONAL_DAMPING, "states Hz and no angle, which are 2 pi apart"),
        ("4 Hz/s", "[angle] / [time] ** 2", "states Hz and no angle, which are 2 pi apart"),
        ("2 N*m*rad", units.ROTATIONAL_STIFFNESS, "has dimension"),
        ("40 mm", units.TRAVEL_PER_ANGLE, "has dimension [length], expected a travel per angle (mm/turn or mm/rad)"),
        ("8 mm/turn", "[length]", "is a travel per angle; expected [length]"),
        ("2 N*m/deg", "[mass] * [length] ** 2 / [time] ** 2", "has dimension"),
        ("2", units.ROTATIONAL_STIFFNESS, "has no unit"),
        ("2 percent", units.ROTATIONAL_STIFFNESS, "is a ratio"),
    ],
)
def test_a_compound_unit_that_would_give_a_wrong_number_is_refused(text: str, kind: str, message: str) -> None:
    with pytest.raises(units.UnitError, match=re.escape(f"quantity {text!r} {message}")):
        units.parse_quantity(text, kind)


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("given", "expected", "fits"),
    [
        (units.ANGLE, units.ANGLE, True),
        (units.RATIO, units.ANGLE, False),
        (units.ANGLE, units.RATIO, False),
        (units.FREQUENCY, units.ANGULAR_SPEED, False),
        ("[length]", units.TRAVEL_PER_ANGLE, False),
        ("[mass] * [length] ** 2 / [time]", units.ROTATIONAL_DAMPING, True),
        (units.ROTATIONAL_DAMPING, "[mass] * [length] ** 2 / [time]", False),
    ],
)
def test_a_declared_dimension_fits_a_field_that_may_leave_its_angle_out(given: str, expected: str, fits: bool) -> None:
    assert units.dimension_fits(given, expected) is fits


@pytest.mark.parametrize(
    ("text", "dimension"),
    [
        ("2.5", "[mass]"),
        ("", "[mass]"),
        ("   ", "[mass]"),
        ("2.5 m", "[mass]"),
        ("2.5 kg", "[length]"),
        ("kg", "[mass]"),
        ("two kg", "[mass]"),
        ("2.5 parsecs per fortnight squared", "[mass]"),
        ("nan kg", "[mass]"),
        ("inf m", "[length]"),
        ("1e400 m", "[length]"),
        ("1e400", "dimensionless"),
    ],
)
def test_parse_quantity_rejects(text: str, dimension: str) -> None:
    with pytest.raises(units.UnitError):
        units.parse_quantity(text, dimension)


@pytest.mark.parametrize("value", [2.5, 0, 3, True, None, ["2.5 kg"], {"value": 2.5}])
def test_parse_quantity_rejects_non_strings(value: object) -> None:
    with pytest.raises(units.UnitError):
        units.parse_quantity(value, "[mass]")


def test_pydantic_field_stores_si_magnitude() -> None:
    model = _Model(length="40 cm", mass="1500 g", angle="180 deg")
    assert math.isclose(model.length, 0.4, rel_tol=1e-12)
    assert math.isclose(model.mass, 1.5, rel_tol=1e-12)
    assert math.isclose(model.angle, math.pi, rel_tol=1e-12)


@pytest.mark.parametrize(
    "payload",
    [
        {"length": 0.4, "mass": "1 kg", "angle": "0 rad"},
        {"length": "40 cm", "mass": "1 m", "angle": "0 rad"},
        {"length": "40 cm", "mass": "1 kg", "angle": "1 kg"},
        {"length": "", "mass": "1 kg", "angle": "0 rad"},
    ],
)
def test_pydantic_field_rejects(payload: dict[str, object]) -> None:
    with pytest.raises(ValidationError):
        _Model.model_validate(payload)
