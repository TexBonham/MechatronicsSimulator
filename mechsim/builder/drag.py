"""Air drag data for the neutral model (BLD-042; DES-048, DES-049; the engine's law is ENG-053).

A body's drag comes from its declared shape: its geometry's one primitive (sphere, box or cylinder; the shape's
orientation in the body becomes the drag frame's). Sphere of radius r: A = pi r^2; box of edges (a, b, c): face areas
(b c, a c, a b) normal to its x, y, z axes; cylinder of radius r and length l: diameter 2 r and length l along its z
axis. An explicit `reference_area` gives a scalar area instead, and an explicit `drag_coefficient` wins over the shape's
default. Default coefficients (BLD-042): sphere 0.47, box 1.05 (the face-on cube's, used for every direction), cylinder
1.2 (long cylinder in cross flow); a rope segment 1.2 (a cylinder of the part's diameter in cross flow). Each derived
coefficient gets a note giving the relative air speed range where it holds at the body's size: v = Re nu / L, nu =
1.5e-5 m^2/s (air near 20 C), L the shape's size (sphere and cylinder the diameter, box its longest edge, a scalar area
its square root), Re the range below. The coefficients, the Reynolds ranges, the rope's 1.2 and nu are proposed,
placeholder, not sourced; the owner confirms at the gate (ruling M4-5; candidate sources, not read, in
`docs/gantry-team-inputs.md`). The drag acts at the centre of mass: no aerodynamic torque.

The case payload (BLD-036) is a box of edge `payload.PAYLOAD_EDGE`: with the model's air density stated it gets the
box's drag the same way (`payload_drag`, its note `payload_note`) unless the case's payload declares `drag: none`.
"""

from __future__ import annotations

import math
from typing import Any

from mechsim.design.schema import Body, Box, Cylinder, Design, OpenValue, PrimitiveGeometry, Rope, Sphere
from mechsim.library.schema import CatalogPart

AIR_KINEMATIC_VISCOSITY = 1.5e-5  # m^2/s
DEFAULT_COEFFICIENTS: dict[str, float] = {"sphere": 0.47, "box": 1.05, "cylinder": 1.2}
ROPE_COEFFICIENT = 1.2
REYNOLDS_RANGES: dict[str, tuple[float, float]] = {
    "sphere": (1e3, 2e5),
    "box": (1e4, 1e6),
    "cylinder": (1e3, 2e5),
    "rope": (1e3, 2e5),
}


def _float(value: float | OpenValue | None) -> float:
    if isinstance(value, float):
        return value
    raise TypeError(f"open or absent value {value} reached the drag build")


def _q(value: float, unit: str) -> str:
    return f"{value!r} {unit}"


def speed_range(kind: str, size: float) -> tuple[float, float]:
    """Relative air speeds (m/s) over which the default coefficient of `kind` holds at characteristic size `size`
    (m)."""
    low, high = REYNOLDS_RANGES[kind]
    return (low * AIR_KINEMATIC_VISCOSITY / size, high * AIR_KINEMATIC_VISCOSITY / size)


def _note(owner: str, kind: str, coefficient: float, size: float) -> str:
    low, high = REYNOLDS_RANGES[kind]
    slow, fast = speed_range(kind, size)
    return (
        f"{owner}: drag coefficient {coefficient:.3g} ({kind}, BLD-042; placeholder, not sourced) holds for Reynolds "
        f"number {low:.0e} to {high:.0e}: {slow:.3g} to {fast:.3g} m/s relative to the air at size {size:.3g} m (nu = "
        f"{AIR_KINEMATIC_VISCOSITY:.1e} m^2/s; the range and nu placeholder, not sourced); a run outside that range "
        "reads a different coefficient; the drag acts at the centre of mass (no aerodynamic torque)"
    )


def _table_shape(body: Body) -> Sphere | Box | Cylinder | None:
    geometry = body.geometry
    if not isinstance(geometry, PrimitiveGeometry) or len(geometry.shapes) != 1:
        return None
    shape = geometry.shapes[0]
    if isinstance(shape, Sphere | Box | Cylinder):
        return shape
    return None


def _shape_label(body: Body) -> str:
    geometry = body.geometry
    if not isinstance(geometry, PrimitiveGeometry):
        return "STEP geometry"
    if len(geometry.shapes) != 1:
        return f"{len(geometry.shapes)} primitives"
    return geometry.shapes[0].shape


def _shape_entry(shape: Sphere | Box | Cylinder) -> tuple[dict[str, Any], float]:
    """The neutral drag fields of a table shape and its characteristic size (m)."""
    orientation = [float(value) for value in shape.orientation]
    if isinstance(shape, Sphere):
        radius = _float(shape.radius)
        return {"shape": "sphere", "radius": _q(radius, "m"), "orientation": orientation}, 2.0 * radius
    if isinstance(shape, Box):
        a, b, c = (_float(value) for value in shape.size)
        faces = [_q(b * c, "m**2"), _q(a * c, "m**2"), _q(a * b, "m**2")]
        return {"shape": "box", "face_areas": faces, "orientation": orientation}, max(a, b, c)
    radius = _float(shape.radius)
    length = _float(shape.length)
    entry: dict[str, Any] = {
        "shape": "cylinder",
        "diameter": _q(2.0 * radius, "m"),
        "length": _q(length, "m"),
        "orientation": orientation,
    }
    return entry, 2.0 * radius


def body_drag(body: Body, notes: list[str], failures: list[str]) -> dict[str, Any] | None:
    """The neutral `drag` entry of a design body, or None without drag data; failures and notes appended."""
    declared = body.drag
    if declared is None:
        return None
    owner = f"body '{body.name}'"
    shape = _table_shape(body)
    coefficient: float | None = None
    if declared.drag_coefficient is not None:
        coefficient = _float(declared.drag_coefficient)
    if declared.reference_area is not None:
        area = _float(declared.reference_area)
        size = math.sqrt(area)
        if coefficient is None and shape is None:
            failures.append(
                f"{owner}: drag with a reference_area needs a drag_coefficient: its {_shape_label(body)} gives no "
                "default (BLD-042: sphere, box, cylinder)"
            )
            return None
        if coefficient is None and shape is not None:
            coefficient = DEFAULT_COEFFICIENTS[shape.shape]
            notes.append(_note(owner, shape.shape, coefficient, size))
        return {"shape": "area", "coefficient": coefficient, "area": _q(area, "m**2")}
    if shape is None:
        failures.append(
            f"{owner}: drag shape '{_shape_label(body)}' is not in the table (one sphere, box or cylinder primitive, "
            "BLD-042); declare a reference_area and a drag_coefficient"
        )
        return None
    entry, size = _shape_entry(shape)
    if coefficient is None:
        coefficient = DEFAULT_COEFFICIENTS[shape.shape]
        notes.append(_note(owner, shape.shape, coefficient, size))
    entry["coefficient"] = coefficient
    return entry


def rope_drag(rope: Rope, part: CatalogPart, notes: list[str], failures: list[str]) -> dict[str, str | float]:
    """The neutral rope's drag fields (`drag_coefficient`, `diameter`), empty without drag data."""
    if rope.drag is None:
        return {}
    diameter = part.values.get("diameter")
    if not isinstance(diameter, float) and "diameter" in part.unused:
        failures.append(
            f"rope '{rope.name}': drag needs the part's diameter (LIB-020), which part '{rope.part}' at tier "
            f"'{part.tier}' states above its tier; choose a part at the diameter's tier (LIB-006)"
        )
        return {}
    if not isinstance(diameter, float):
        failures.append(
            f"rope '{rope.name}': drag needs the part's diameter (LIB-020) and part '{rope.part}' states none"
        )
        return {}
    coefficient = ROPE_COEFFICIENT
    if rope.drag.drag_coefficient is not None:
        coefficient = _float(rope.drag.drag_coefficient)
    else:
        notes.append(_note(f"rope '{rope.name}'", "rope", coefficient, diameter))
    return {"drag_coefficient": coefficient, "diameter": _q(diameter, "m")}


def environment_entries(design: Design) -> dict[str, Any]:
    """The neutral model's `air_density` and `wind` (DES-048), empty when the environment states no air density."""
    environment = design.environment
    if environment.air_density is None:
        return {}
    out: dict[str, Any] = {"air_density": _q(_float(environment.air_density), "kg/m**3")}
    if environment.wind is not None:
        out["wind"] = [_q(_float(value), "m/s") for value in environment.wind]
    return out


def missing_density(design: Design) -> list[str]:
    """DES-048: drag data or a wind without the environment's air density is a build error naming each owner."""
    if design.environment.air_density is not None:
        return []
    out: list[str] = []
    if design.environment.wind is not None:
        out.append("environment: wind is stated but no air_density (DES-048): the wind acts only through drag")
    owners = [f"body '{body.name}'" for body in design.bodies if body.drag is not None]
    owners += [f"rope '{rope.name}'" for rope in design.ropes if rope.drag is not None]
    out += [f"{owner} declares drag but the environment states no air_density (DES-048)" for owner in owners]
    return out


def payload_drag(edge: float) -> dict[str, Any]:
    """The case payload's drag (BLD-036, BLD-042): a box of edge `edge`, its default coefficient."""
    face = _q(edge * edge, "m**2")
    return {
        "shape": "box",
        "coefficient": DEFAULT_COEFFICIENTS["box"],
        "face_areas": [face, face, face],
        "orientation": [1.0, 0.0, 0.0, 0.0],
    }


def payload_note(name: str, edge: float) -> str:
    """The run's note line for a case payload given box drag (BLD-036, BLD-042). The builder does not know the case's
    speeds, so the note states the coefficient's speed range alone."""
    low, high = REYNOLDS_RANGES["box"]
    slow, fast = speed_range("box", edge)
    return (
        f"payload '{name}': box drag, coefficient {DEFAULT_COEFFICIENTS['box']:.3g} for every direction (the face-on "
        "cube's, BLD-042; placeholder, not sourced), projected area (abs(u_x) + abs(u_y) + abs(u_z)) a^2 for edge "
        f"a = {edge:.3g} m, at the centre of mass (no aerodynamic torque); the coefficient holds for Reynolds number "
        f"{low:.0e} to {high:.0e}, {slow:.3g} to {fast:.3g} m/s relative to the air (nu = "
        f"{AIR_KINEMATIC_VISCOSITY:.1e} m^2/s; the range and nu placeholder, not sourced): a slower or faster payload "
        "reads a different coefficient; `drag: none` in the case's payload turns it off (BLD-036)"
    )
