"""Tip-over (INT-018): the combined centre of mass of every body plus the design load (rated load times 1 + allowance,
INT-019) at the payload point, projected along gravity onto the plane of the declared support footprint (points on a
base body, in its frame), must stay inside the footprint's convex hull by at least `margin`, for every sampled
configuration, or the explicit `configurations`. The base must be fixed to the world through fixed joints (an error
naming it otherwise): a base that moves would carry its footprint between samples, which no bound here covers.

Sampling (`sampling`): a limited prismatic joint at its lower and upper limit (and coordinate 0 when inside them): the
combined centre of mass is affine in the prismatic coordinates and the signed distance to a convex polygon is concave,
so at fixed revolute coordinates the least margin over the box lies at a corner. A limited revolute joint over a
uniform grid of `samples_per_rotary_joint` values from lower to upper (and 0 when inside), spacing delta; between
samples its subtree (mass m_s, every point within r of the axis) turns at most delta / 2 from the nearest sample,
moving the combined centre of mass by at most (m_s / M) r delta / 2 (a revolute joint limited on one side only: its
limit and 0, delta / 2 taken as pi). The bound is rigorous, not an approximation: turning the joints one at a time
from the root outward, a parent's turn moves a joint's axis and its subtree together, so each joint's r is the one
measured at the sample, and a chord is never longer than its arc. The sum over the joints, times abs(g) / abs(n . g)
(the oblique projection's stretch onto the support plane), bounds what lies between samples and is subtracted from
each sampled margin. Corners stay exact with the bound: at a revolute sample the margin is concave in the prismatic
coordinates and the bound convex (r is the largest distance from the axis of points affine in them), so their
difference is least at a corner, and the value is never above the true least margin. The configurations
are counted (the product of the per-joint counts) and capped by `max_configurations`. The neutral model refuses
limits on spherical, planar and free joints; a limited joint of another type than prismatic or revolute is an error.
Unlimited joints stay at their reference. Value: the least bounded margin (negative outside); flagged below
`margin`."""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass

from pydantic import Field

from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.plugin import (
    DesignRule,
    LengthQuantity,
    LengthVector,
    Pose,
    RuleInputs,
    RuleRow,
    Vector,
    body_poses,
    world_axis,
    world_point,
)
from mechsim.integrity.rules.sampling import (
    DEFAULT_MAX_CONFIGURATIONS,
    check_configurations,
    configuration_count,
    uniform_grid,
)
from mechsim.physics.neutral import Body, Joint
from mechsim.schema_base import StrictModel
from mechsim.units import UnitError, parse_quantity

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
        default_factory=lambda: ["0 m", "0 m", "0 m"],
        validate_default=True,
        description="Where the design load acts, in the payload body's frame.",
    )
    margin: LengthQuantity = Field(
        default="0 m",
        validate_default=True,
        description="Least distance inside the hull. Default 0 m, placeholder, not sourced: the bare static stability "
        "condition, no safety margin.",
    )
    samples_per_rotary_joint: int = Field(
        default=9,
        ge=2,
        description="Uniform samples over a limited revolute joint's range, both limits included; the bound on what "
        "lies between samples shrinks as 1 / (samples - 1).",
    )
    configurations: list[dict[str, str]] | None = Field(
        default=None,
        description="Explicit configurations (joint name to coordinate, a length or an angle) in place of the "
        "sampled limits, judged as given with no bound between them; required when the sampled configurations "
        "exceed max_configurations.",
    )
    max_configurations: int = Field(
        default=DEFAULT_MAX_CONFIGURATIONS,
        ge=1,
        description="Most sampled configurations (the product of the per-joint sample counts); above it an error asks "
        "for coarser sampling or explicit configurations.",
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


def footprint_margin(points: Sequence[Vector], centre: Vector, gravity: Vector) -> tuple[float, float]:
    """Signed distance of `centre` projected along `gravity` onto the plane of `points` from their hull's boundary, and
    the projection's largest stretch of a displacement, abs(g) / abs(n . g) (1 when gravity is normal to the plane). A
    footprint off one plane by more than PLANE_TOLERANCE is an error, never projected."""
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
    stretch = math.sqrt(_dot(gravity, gravity)) / abs(along)
    return signed_distance(flat(projected), hull), stretch


def _bounds(joint: Joint) -> list[float | None]:
    out: list[float | None] = []
    for linear in joint.linear:
        out.extend((linear.lower, linear.upper))
    for angular in joint.angular:
        out.extend((angular.lower, angular.upper))
    return out


@dataclass(frozen=True)
class Rotary:
    """A limited revolute joint's contribution to the between-samples bound: its child body and the largest turn of
    its subtree from the nearest sample (delta / 2)."""

    joint: str
    child: str
    turn: float


def _values(lower: float | None, upper: float | None, grid: int) -> list[float]:
    values: list[float] = []
    if lower is not None and upper is not None and grid > 0:
        values.extend(uniform_grid(lower, upper, grid))
    else:
        values.extend(value for value in (lower, upper) if value is not None)
    inside = (lower is None or lower <= 0.0) and (upper is None or upper >= 0.0)
    if inside:
        values.append(0.0)
    unique: list[float] = []
    for value in values:
        if value not in unique:
            unique.append(value)
    return unique


def sampled_configurations(
    bodies: Sequence[Body], grid: int, cap: int = DEFAULT_MAX_CONFIGURATIONS
) -> tuple[list[dict[str, float]], list[Rotary]]:
    """The sampled configurations and the limited rotary joints whose between-samples motion is bounded; more
    configurations than `cap` is an error."""
    names: list[str] = []
    choices: list[list[float]] = []
    rotary: list[Rotary] = []
    for body in bodies:
        joint = body.joint
        if joint is None:
            continue
        bounds = _bounds(joint)
        if all(value is None for value in bounds):
            continue
        if joint.type == "prismatic":
            names.append(joint.name)
            choices.append(_values(bounds[0], bounds[1], 0))
        elif joint.type == "revolute":
            names.append(joint.name)
            values = _values(bounds[0], bounds[1], grid)
            choices.append(values)
            if bounds[0] is not None and bounds[1] is not None:
                rotary.append(Rotary(joint.name, body.name, (bounds[1] - bounds[0]) / (grid - 1) / 2.0))
            else:
                rotary.append(Rotary(joint.name, body.name, math.pi))
        else:
            raise IntegrityError(
                f"design rule tip_over: joint {joint.name!r} ({joint.type}) is limited; only prismatic and revolute "
                "joints are sampled, so list explicit configurations"
            )
    check_configurations(
        "tip_over",
        configuration_count(choices),
        cap,
        "sample more coarsely (samples_per_rotary_joint), raise max_configurations, or list explicit configurations "
        "under the rule's parameters",
    )
    return [dict(zip(names, combination, strict=True)) for combination in itertools.product(*choices)], rotary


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


def _subtree(bodies: Sequence[Body], root: str) -> set[str]:
    found = {root}
    grew = True
    while grew:
        grew = False
        for body in bodies:
            if body.parent in found and body.name not in found:
                found.add(body.name)
                grew = True
    return found


def _distance_from_axis(point: Vector, origin: Vector, axis: Vector) -> float:
    offset = (point[0] - origin[0], point[1] - origin[1], point[2] - origin[2])
    along = offset[0] * axis[0] + offset[1] * axis[1] + offset[2] * axis[2]
    squared = offset[0] ** 2 + offset[1] ** 2 + offset[2] ** 2 - along * along
    return math.sqrt(max(0.0, squared))


def between_samples(
    rotary: Sequence[Rotary],
    bodies: Sequence[Body],
    poses: dict[str, Pose],
    masses: Sequence[tuple[str, float, Vector]],
    total: float,
) -> float:
    """Bound on the combined centre of mass's motion between samples: sum over the limited revolute joints of
    (m_s / M) r turn, r the largest distance of a subtree point mass from the joint's axis."""
    bound = 0.0
    for item in rotary:
        members = _subtree(bodies, item.child)
        pose = poses[item.child]
        joint_body = next(body for body in bodies if body.name == item.child)
        if joint_body.joint is None:
            raise TypeError("rotary joint without a joint")
        axis = world_axis(pose, joint_body.joint.axis)
        subtree_mass = 0.0
        radius = 0.0
        for owner, mass, point in masses:
            if owner not in members:
                continue
            subtree_mass += mass
            radius = max(radius, _distance_from_axis(point, pose[0], axis))
        bound += subtree_mass / total * radius * item.turn
    return bound


def fixed_base(bodies: Sequence[Body], base: str) -> None:
    """An error unless every joint from `base` up to the world is fixed: a moving base carries its footprint."""
    by_name = {body.name: body for body in bodies}
    name = base
    while name in by_name:
        body = by_name[name]
        if body.joint is not None and body.joint.type != "fixed":
            raise IntegrityError(
                f"design rule tip_over: base {base!r} is not fixed to the world through fixed joints (joint "
                f"{body.joint.name!r} is {body.joint.type}); its footprint would move between samples"
            )
        name = body.parent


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
        fixed_base(inputs.bodies, parameters.base)
        rotary: list[Rotary] = []
        if parameters.configurations is None:
            configurations, rotary = sampled_configurations(
                inputs.bodies, parameters.samples_per_rotary_joint, parameters.max_configurations
            )
        else:
            configurations = explicit_configurations(inputs.bodies, parameters.configurations)
        if len(configurations) == 0:
            raise IntegrityError("design rule tip_over: the explicit configuration list is empty")
        worst = math.inf
        worst_detail: tuple[tuple[str, float], ...] = ()
        for configuration in configurations:
            poses = body_poses(inputs.bodies, configuration)
            masses: list[tuple[str, float, Vector]] = [
                (
                    parameters.payload_body,
                    inputs.design_load,
                    world_point(poses[parameters.payload_body], parameters.payload_point),
                )
            ]
            for body in inputs.bodies:
                masses.append((body.name, float(body.mass), world_point(poses[body.name], body.com)))
            total = 0.0
            weighted = [0.0, 0.0, 0.0]
            for _owner, mass, point in masses:
                total += mass
                for axis in range(3):
                    weighted[axis] += mass * point[axis]
            combined = (weighted[0] / total, weighted[1] / total, weighted[2] / total)
            points = [world_point(poses[parameters.base], point) for point in parameters.footprint]
            margin, stretch = footprint_margin(points, combined, inputs.gravity)
            bound = stretch * between_samples(rotary, inputs.bodies, poses, masses, total)
            value = margin - bound
            if value < worst:
                worst = value
                worst_detail = (
                    *sorted(configuration.items()),
                    ("sampled_margin", margin),
                    ("between_samples_bound", bound),
                )
        note = (
            "sampled margin minus the between-samples bound: sum over limited revolute joints of "
            "(m_s / M) r delta / 2, times abs(g) / abs(n . g)"
        )
        if parameters.configurations is not None:
            note = "explicit configurations, judged as given with no bound between them"
        return (
            RuleRow(
                "design", "tip_over_margin", worst, parameters.margin, worst < parameters.margin, worst_detail, note
            ),
        )


RULE = TipOver
