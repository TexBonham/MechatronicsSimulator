"""Tip-over (INT-018): the combined centre of mass of every body plus the design load (rated load times 1 + allowance,
INT-019) at the payload point, projected along gravity onto the plane of the declared support footprint (points on a
base body, in its frame), must stay inside the footprint's convex hull by at least `margin`, for every sampled
configuration: each limited joint at its lower limit, its upper limit and its reference (all combinations, at most
`MAX_SAMPLED_JOINTS` limited joints), or the explicit `configurations`. Value: the least signed distance from the
projected centre of mass to the hull's boundary over the configurations (negative outside); flagged below `margin`."""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence

from pydantic import Field

from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.plugin import (
    DesignRule,
    LengthQuantity,
    LengthVector,
    RuleInputs,
    RuleRow,
    Vector,
    body_poses,
    world_point,
)
from mechsim.physics.neutral import Body, Joint
from mechsim.schema_base import StrictModel
from mechsim.units import UnitError, parse_quantity

MAX_SAMPLED_JOINTS = 8
PLANE_TOLERANCE = 1e-9
SAMPLED_TYPES = {"prismatic": "[length]", "revolute": "dimensionless"}
Point2 = tuple[float, float]


class TipOverParameters(StrictModel):
    base: str = Field(description="The body the footprint points are on.")
    footprint: list[LengthVector] = Field(
        min_length=3, description="Support points in the base body's frame; their plane is the support plane."
    )
    payload_body: str = Field(description="The body the design load hangs from.")
    payload_point: LengthVector = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="Where the design load acts, in the payload body's frame."
    )
    margin: LengthQuantity = Field(
        default=0.0,
        description="Least distance inside the hull. Default 0 m: the static stability condition itself, the centre "
        "of mass over the support polygon (docs/gantry-team-inputs.md, REPLACEABLE).",
    )
    configurations: list[dict[str, str]] | None = Field(
        default=None,
        description="Explicit configurations (joint name to coordinate, a length or an angle) in place of the "
        "sampled limits; required above 8 limited joints.",
    )


def _sub(a: Sequence[float], b: Sequence[float]) -> Vector:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Sequence[float], b: Sequence[float]) -> Vector:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a: Sequence[float]) -> Vector:
    norm = math.sqrt(_dot(a, a))
    return (a[0] / norm, a[1] / norm, a[2] / norm)


def convex_hull(points: Sequence[Point2]) -> list[Point2]:
    """Counter-clockwise hull (Andrew's monotone chain), collinear points dropped."""
    ordered = sorted(set(points))
    if len(ordered) < 3:
        return ordered

    def turn(o: Point2, a: Point2, b: Point2) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[Point2] = []
    for point in ordered:
        while len(lower) >= 2 and turn(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper: list[Point2] = []
    for point in reversed(ordered):
        while len(upper) >= 2 and turn(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def _segment_distance(p: Point2, a: Point2, b: Point2) -> float:
    ex = b[0] - a[0]
    ey = b[1] - a[1]
    length2 = ex * ex + ey * ey
    t = ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / length2
    t = min(1.0, max(0.0, t))
    dx = p[0] - (a[0] + t * ex)
    dy = p[1] - (a[1] + t * ey)
    return math.sqrt(dx * dx + dy * dy)


def signed_distance(point: Point2, hull: Sequence[Point2]) -> float:
    """Distance from `point` to the boundary of the counter-clockwise convex polygon `hull`: positive inside (the
    least distance to an edge line), negative outside (minus the distance to the polygon)."""
    inside = math.inf
    outside = False
    for index, a in enumerate(hull):
        b = hull[(index + 1) % len(hull)]
        ex = b[0] - a[0]
        ey = b[1] - a[1]
        cross = ex * (point[1] - a[1]) - ey * (point[0] - a[0])
        if cross < 0.0:
            outside = True
        inside = min(inside, cross / math.sqrt(ex * ex + ey * ey))
    if not outside:
        return inside
    nearest = math.inf
    for index, a in enumerate(hull):
        nearest = min(nearest, _segment_distance(point, a, hull[(index + 1) % len(hull)]))
    return -nearest


def footprint_margin(points: Sequence[Vector], centre: Vector, gravity: Vector) -> float:
    """Signed distance of `centre` projected along `gravity` onto the plane of `points` from their hull's boundary."""
    origin = points[0]
    normal: Vector | None = None
    first: Vector | None = None
    for a, b in itertools.combinations(points[1:], 2):
        candidate = _cross(_sub(a, origin), _sub(b, origin))
        if _dot(candidate, candidate) > 0.0:
            normal = _unit(candidate)
            first = _sub(a, origin)
            break
    if normal is None or first is None or _dot(first, first) == 0.0:
        raise IntegrityError("design rule tip_over: the footprint points are collinear; they span no support area")
    for point in points:
        if abs(_dot(normal, _sub(point, origin))) > PLANE_TOLERANCE:
            raise IntegrityError("design rule tip_over: the footprint points do not lie in one plane")
    along = _dot(normal, gravity)
    if along == 0.0:
        raise IntegrityError("design rule tip_over: gravity lies in the support plane; nothing projects onto it")
    t = _dot(normal, _sub(origin, centre)) / along
    projected = (centre[0] + t * gravity[0], centre[1] + t * gravity[1], centre[2] + t * gravity[2])
    u = _unit(first)
    v = _cross(normal, u)

    def flat(point: Sequence[float]) -> Point2:
        offset = _sub(point, origin)
        return (_dot(offset, u), _dot(offset, v))

    hull = convex_hull([flat(point) for point in points])
    if len(hull) < 3:
        raise IntegrityError("design rule tip_over: the footprint points are collinear; they span no support area")
    return signed_distance(flat(projected), hull)


def _bounds(joint: Joint) -> list[float | None]:
    out: list[float | None] = []
    for linear in joint.linear:
        out.extend((linear.lower, linear.upper))
    for angular in joint.angular:
        out.extend((angular.lower, angular.upper))
    return out


def _limits(body: Body) -> list[float] | None:
    joint = body.joint
    if joint is None or joint.type not in SAMPLED_TYPES:
        if joint is not None and any(value is not None for value in _bounds(joint)):
            raise IntegrityError(
                f"design rule tip_over: joint {joint.name!r} ({joint.type}) is limited; only prismatic and revolute "
                "joints are sampled, so list explicit configurations"
            )
        return None
    values: list[float] = []
    for value in _bounds(joint):
        if value is not None:
            values.append(float(value))
    if len(values) == 0:
        return None
    values.append(0.0)
    unique: list[float] = []
    for value in values:
        if value not in unique:
            unique.append(value)
    return unique


def sampled_configurations(bodies: Sequence[Body]) -> list[dict[str, float]]:
    """Every combination of each limited joint at its lower limit, upper limit and reference (coordinate 0)."""
    names: list[str] = []
    choices: list[list[float]] = []
    for body in bodies:
        found = _limits(body)
        if found is not None and body.joint is not None:
            names.append(body.joint.name)
            choices.append(found)
    if len(names) > MAX_SAMPLED_JOINTS:
        raise IntegrityError(
            f"design rule tip_over: {len(names)} limited joints (more than {MAX_SAMPLED_JOINTS}); list explicit "
            "configurations under the rule's parameters"
        )
    return [dict(zip(names, combination, strict=True)) for combination in itertools.product(*choices)]


def explicit_configurations(bodies: Sequence[Body], given: Sequence[dict[str, str]]) -> list[dict[str, float]]:
    types = {body.joint.name: body.joint.type for body in bodies if body.joint is not None}
    out: list[dict[str, float]] = []
    for index, entry in enumerate(given):
        configuration: dict[str, float] = {}
        for name, text in entry.items():
            kind = types.get(name)
            if kind is None or kind not in SAMPLED_TYPES:
                raise IntegrityError(
                    f"design rule tip_over: configuration {index}: {name!r} is not a prismatic or revolute joint"
                )
            try:
                configuration[name] = parse_quantity(text, SAMPLED_TYPES[kind])
            except UnitError as error:
                raise IntegrityError(f"design rule tip_over: configuration {index}: {name!r}: {error}") from error
        out.append(configuration)
    return out


class TipOver(DesignRule):
    name = "tip_over"
    requirement = "INT-018"
    parameters = TipOverParameters

    def evaluate(self, inputs: RuleInputs, parameters: StrictModel) -> tuple[RuleRow, ...]:
        if not isinstance(parameters, TipOverParameters):
            raise TypeError("tip_over takes TipOverParameters")
        if inputs.design_load is None:
            raise IntegrityError(
                "design rule tip_over: the design states no design-load rule (structural.design_load), so there is "
                "no design load to place"
            )
        names = {body.name for body in inputs.bodies}
        for role, name in (("base", parameters.base), ("payload_body", parameters.payload_body)):
            if name not in names:
                raise IntegrityError(f"design rule tip_over: {role} {name!r} is not a body of the build")
        if parameters.configurations is None:
            configurations = sampled_configurations(inputs.bodies)
        else:
            configurations = explicit_configurations(inputs.bodies, parameters.configurations)
        if len(configurations) == 0:
            raise IntegrityError("design rule tip_over: the explicit configuration list is empty")
        worst = math.inf
        worst_configuration: dict[str, float] = {}
        for configuration in configurations:
            poses = body_poses(inputs.bodies, configuration)
            total = inputs.design_load
            load_at = world_point(poses[parameters.payload_body], parameters.payload_point)
            weighted = [inputs.design_load * load_at[axis] for axis in range(3)]
            for body in inputs.bodies:
                centre = world_point(poses[body.name], body.com)
                total += float(body.mass)
                for axis in range(3):
                    weighted[axis] += float(body.mass) * centre[axis]
            combined = (weighted[0] / total, weighted[1] / total, weighted[2] / total)
            points = [world_point(poses[parameters.base], point) for point in parameters.footprint]
            value = footprint_margin(points, combined, inputs.gravity)
            if value < worst:
                worst = value
                worst_configuration = configuration
        detail = tuple(sorted(worst_configuration.items()))
        return (RuleRow("design", "tip_over_margin", worst, parameters.margin, worst < parameters.margin, detail),)


RULE = TipOver
