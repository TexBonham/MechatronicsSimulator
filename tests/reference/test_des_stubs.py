"""Reference tier tests for the design spec (DES). Converted: DES-018, STEP mass properties against closed-form solids
(brief M5-C1); skips naming the extra mechsim[cad] without it."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy
import pytest

from tests.unit.step_support import box, cylinder, require_cad, transformed, write_step

DENSITY = 2700.0
# DES-018's tolerance, proposed 1e-6 relative (docs/spec/des.md, owed by the owner); report T measured 1e-12 or better
# in the default (exact) mode, INCH 8.3e-13.
TOLERANCE = 1e-6


def _box_reference(a: float, b: float, c: float) -> tuple[float, numpy.ndarray, numpy.ndarray, float]:
    # Box of edges a, b, c (m) from the origin: V = a b c, centre (a, b, c) / 2, about it
    # I_xx = m (b^2 + c^2) / 12, I_yy = m (a^2 + c^2) / 12, I_zz = m (a^2 + b^2) / 12, products zero.
    volume = a * b * c
    mass = DENSITY * volume
    tensor = numpy.diag([mass * (b * b + c * c) / 12.0, mass * (a * a + c * c) / 12.0, mass * (a * a + b * b) / 12.0])
    return volume, numpy.array([a / 2.0, b / 2.0, c / 2.0]), tensor, max(a, b, c)


def _cylinder_reference(r: float, h: float) -> tuple[float, numpy.ndarray, numpy.ndarray, float]:
    # Cylinder of radius r, height h on +z from the origin: V = pi r^2 h, centre (0, 0, h / 2),
    # I_axis = m r^2 / 2, I_perp = m (3 r^2 + h^2) / 12.
    volume = math.pi * r * r * h
    mass = DENSITY * volume
    perpendicular = mass * (3.0 * r * r + h * h) / 12.0
    tensor = numpy.diag([perpendicular, perpendicular, mass * r * r / 2.0])
    return volume, numpy.array([0.0, 0.0, h / 2.0]), tensor, max(2.0 * r, h)


def _rotation(axis: tuple[float, float, float], angle: float) -> numpy.ndarray:
    x, y, z = axis
    k = numpy.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return numpy.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def _moved(
    reference: tuple[float, numpy.ndarray, numpy.ndarray, float],
    turns: list[tuple[tuple[float, float, float], float]],
    move_m: tuple[float, float, float],
) -> tuple[float, numpy.ndarray, numpy.ndarray, float]:
    # A rigid motion x -> R x + t keeps V; the centre goes to R c + t and the tensor about it to R I R^T, R the product
    # of the turns applied in order (the later turn on the left).
    volume, centre, tensor, size = reference
    rotation = numpy.eye(3)
    for axis, angle in turns:
        rotation = _rotation(axis, angle) @ rotation
    return volume, rotation @ centre + numpy.array(move_m), rotation @ tensor @ rotation.T, size


Z30_X20 = [((0.0, 0.0, 1.0), math.radians(30.0)), ((1.0, 0.0, 0.0), math.radians(20.0))]
X90 = [((1.0, 0.0, 0.0), math.radians(90.0))]
CASES: dict[str, tuple[Any, ...]] = {
    "box_mm": (lambda: box(40.0, 20.0, 10.0), "MM", _box_reference(0.04, 0.02, 0.01)),
    "box_m": (lambda: box(40.0, 20.0, 10.0), "M", _box_reference(0.04, 0.02, 0.01)),
    "box_inch": (lambda: box(40.0, 20.0, 10.0), "INCH", _box_reference(0.04, 0.02, 0.01)),
    "cylinder": (lambda: cylinder(5.0, 30.0), "MM", _cylinder_reference(0.005, 0.03)),
    "cylinder_turned_moved": (
        lambda: transformed(cylinder(5.0, 30.0), X90, (100.0, -50.0, 25.0)),
        "MM",
        _moved(_cylinder_reference(0.005, 0.03), X90, (0.1, -0.05, 0.025)),
    ),
    "box_turned_z_then_x": (
        lambda: transformed(box(40.0, 20.0, 10.0), Z30_X20, (10.0, 5.0, -3.0)),
        "MM",
        _moved(_box_reference(0.04, 0.02, 0.01), Z30_X20, (0.01, 0.005, -0.003)),
    ),
}


@pytest.mark.cad
@pytest.mark.req("DES-018")
@pytest.mark.parametrize("case", list(CASES))
def test_des_018_step_mass_properties_match_the_closed_forms(tmp_path: Path, case: str) -> None:
    """STEP import shall compute volume, center of mass and inertia of each body from its geometry and its material's
    density.

    Errors: volume and mass relative; the centre-of-mass offset over the solid's largest edge (a lower bound of its
    bounding box's largest edge, DES-022's body size, so the ratio errs high); each tensor term over the largest
    closed-form principal moment. The tensor terms are entries (ixy = -integral of x y dm), which the turned box's
    off-diagonal terms check.
    """
    require_cad()
    from mechsim.design.step import step_importer

    build, unit, (volume, centre, tensor, size) = CASES[case]
    path = write_step(build(), tmp_path / f"{case}.step", unit)
    result = step_importer().import_body(path, "part", DENSITY)
    properties = result.mass_properties
    ixx, iyy, izz, ixy, ixz, iyz = properties.inertia
    measured = numpy.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    scale = float(numpy.max(numpy.linalg.eigvalsh(tensor)))
    errors = {
        "volume": abs(result.volume - volume) / volume,
        "mass": abs(properties.mass - DENSITY * volume) / (DENSITY * volume),
        "center_of_mass": float(numpy.linalg.norm(numpy.array(properties.center_of_mass) - centre)) / size,
        "inertia": float(numpy.max(numpy.abs(measured - tensor))) / scale,
    }
    print(f"\nDES-018 {case} ({unit}): closed form V {volume!r} m^3, m {DENSITY * volume!r} kg, com {centre.tolist()}")
    print(f"  measured V {result.volume!r}, m {properties.mass!r}, com {list(properties.center_of_mass)}")
    print(f"  closed-form tensor {tensor.tolist()}")
    print(f"  measured tensor {measured.tolist()}")
    print(f"  relative errors {errors} (tolerance {TOLERANCE})")
    worst = max(errors, key=lambda quantity: errors[quantity])
    print(f"DES-018 {case} ({unit}): measured worst relative error {errors[worst]!r} ({worst}) bound {TOLERANCE!r}")
    for quantity, error in errors.items():
        assert error <= TOLERANCE, quantity
