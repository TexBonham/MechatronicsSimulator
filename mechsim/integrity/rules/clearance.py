"""Clearance (INT-016): for every pair of bodies that both carry collision shapes, the least distance between their
shapes anywhere in their joint ranges, against `min_clearance`.

Pairs: a body with itself never; a pair joined directly by a joint (parent and child touch by construction) only when
`include_jointed` lists it; pairs under `ignore` never; a pair the design's contact model excludes
(`contacts.exclusions`, an intended contact) never, unless `include_jointed` lists it. World shapes (the fixed
environment) are not judged. Each pair left out for a stated reason leaves an unflagged report row (quantity
`not_judged`): one per ignored or excluded pair, one with the count of jointed pairs, one with the count of world
shapes. A shape outside the v1 contact scope (ADR 0002: primitives and convex hulls; a mesh) is an error naming the
body, never skipped.

Distance: the engine's narrow phase answers only whether two shapes touch (boolean GJK, then EPA for the depth), with
no separation distance, and the rule must not cross the engine boundary (invariant 5), so the distance is computed
here: GJK distance (Gilbert, Johnson, Keerthi 1988) on the shapes' cores, a sphere a point and a capsule a segment
rounded by their radii, a box, a cylinder and a hull as they are. Each iteration's support point w in the direction
-v gives the lower bound v . w / abs(v) on the distance (the Minkowski difference lies on the far side of the plane
through w normal to v); iteration stops when abs(v) less that bound is within GJK_TOLERANCE + GJK_RELATIVE_TOLERANCE
times the pair's size (`pair_size`) and the bound is the value, so the distance is never read high. Near contact the
direction of v carries rounding of about 1e-16 size / distance and abs(v) stops falling before that: the loop then
returns the bound with the bounds' gap (`Separation.gap`, detail `distance_bound_gap`), an error only above
GJK_GAP_LIMIT times the size. Rounded shapes subtract their radii from the core distance; a negative result is the
penetration depth (exact while the cores stay apart). Cores within the stop tolerance of meeting give zero with the
detail `overlap` (no depth is known). A cylinder's support takes its in-plane part from the direction's components on
its own x and y axes, zero below CYLINDER_IN_PLANE of the direction's length (the cap centre then: every point of the
disc supports it, and the dropped part lowers the support value by at most 1e-14 r).

Joint ranges: the relative pose of a pair depends only on the joints on the tree path between the two bodies (below
their common ancestor). A limited prismatic joint contributes its limits, its reference 0 when inside them and
`samples_per_prismatic_joint` interior uniform samples; between adjacent samples (a cell) the rule does not sample but
finds the minimum: with the revolute joints fixed a prismatic joint only translates its side of the pair along a fixed
world axis, so the body swept over a cell is the Minkowski sum of its shapes with the cell's segments, still convex,
and GJK on it gives the least distance over the whole cell (the cell's coordinates recovered from the closest point's
barycentric weights). A revolute joint contributes a uniform grid of `samples_per_rotary_joint` values over its limits
(spacing delta, the turn to the nearest sample at most delta / 2), or, unlimited, over the whole turn (spacing
2 pi / n, at most pi / n). A point at radius r from the axis moves at most r delta / 2 from its place at the nearest
sample, and the distance between the shapes moves no more than the shapes do, so the value is the cell minimum less
sum over the path's revolute joints of r_max delta / 2, r_max the farthest point of the moving body's shapes from the
joint's axis at the sample, plus the travel of the cell's prismatic joints below it on the path. The bound is
rigorous: turning the joints from the common ancestor outward, a parent's turn carries a joint's axis and the body
together, so r is the one measured at the sample. Any other joint on the path that moves (spherical, planar, free, a
prismatic joint without both limits) is an error naming it. The configurations (the product of the per-joint sample
counts) per pair are capped by `max_configurations`. Value per pair: the least bounded distance (m), detail the
configuration where it occurs (a configuration where the cores meet before any other), `sampled_distance`,
`between_samples_bound` and `overlap` (1) when the cores meet; flagged below `min_clearance` or on overlap; when only
the between-samples bound takes the value below `min_clearance` the note asks for finer sampling."""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Annotated

from pydantic import Field

from mechsim.builder import mass
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.plugin import (
    NOT_JUDGED,
    DesignRule,
    LengthQuantity,
    Pose,
    RuleInputs,
    RuleRow,
    Vector,
    body_poses,
    world_axis,
)
from mechsim.integrity.rules.sampling import (
    DEFAULT_MAX_CONFIGURATIONS,
    check_configurations,
    configuration_count,
    full_circle,
    joint_limits,
    uniform_grid,
)
from mechsim.physics.neutral import Body, Box, Capsule, ConvexHull, Cylinder, Joint, Sphere
from mechsim.schema_base import StrictModel

SHAPE_KINDS = ("sphere", "capsule", "box", "cylinder", "convex_hull")
GJK_TOLERANCE = 1e-10
GJK_RELATIVE_TOLERANCE = 1e-12
GJK_GAP_LIMIT = 1e-6
GJK_ITERATIONS = 256
CYLINDER_IN_PLANE = 1e-14
WEIGHT_TOLERANCE = 1e-12
BodyPair = Annotated[list[str], Field(min_length=2, max_length=2)]


class ClearanceParameters(StrictModel):
    min_clearance: LengthQuantity = Field(
        default="0 m",
        validate_default=True,
        description="Least distance between two bodies' shapes anywhere in their joint ranges. Default 0 m, "
        "placeholder, not sourced: the bare interference condition, no clearance.",
    )
    samples_per_rotary_joint: int = Field(
        default=9,
        ge=2,
        description="Uniform samples over a revolute joint's range (its limits included), or over a whole turn when "
        "it is unlimited; the bound on what lies between samples shrinks with the spacing.",
    )
    samples_per_prismatic_joint: int = Field(
        default=0,
        ge=0,
        description="Interior uniform samples over a limited prismatic joint's range, besides its limits and its "
        "reference; the minimum between samples is found exactly, so they only tighten the revolute bound of a "
        "prismatic joint below a revolute one.",
    )
    max_configurations: int = Field(
        default=DEFAULT_MAX_CONFIGURATIONS,
        ge=1,
        description="Most sampled configurations per pair (the product of the per-joint sample counts); above it "
        "an error asks for coarser sampling.",
    )
    include_jointed: list[BodyPair] = Field(
        default_factory=list, description="Pairs joined directly by a joint that are judged all the same."
    )
    ignore: list[BodyPair] = Field(default_factory=list, description="Pairs never judged.")


def _add(a: Sequence[float], b: Sequence[float]) -> Vector:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Sequence[float], b: Sequence[float]) -> Vector:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a: Sequence[float], k: float) -> Vector:
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sign(x: float) -> float:
    if x < 0.0:
        return -1.0
    return 1.0


def axis_distance(point: Sequence[float], origin: Sequence[float], axis: Sequence[float]) -> float:
    """Distance of `point` from the line through `origin` along the unit `axis`."""
    offset = _sub(point, origin)
    along = _dot(offset, axis)
    return math.sqrt(max(0.0, _dot(offset, offset) - along * along))


@dataclass(frozen=True)
class WorldShape:
    """A collision shape placed in the world: its core (support mapping) and the radius rounding it."""

    body: str
    kind: str
    centre: Vector
    axes: tuple[Vector, Vector, Vector]
    half: Vector = (0.0, 0.0, 0.0)
    radius: float = 0.0
    half_length: float = 0.0
    vertices: tuple[Vector, ...] = ()

    @property
    def rounding(self) -> float:
        if self.kind in ("sphere", "capsule"):
            return self.radius
        return 0.0

    def support(self, d: Vector) -> Vector:
        """A point of the core farthest along `d`."""
        z = self.axes[2]
        if self.kind == "sphere":
            return self.centre
        if self.kind == "capsule":
            return _add(self.centre, _scale(z, _sign(_dot(d, z)) * self.half_length))
        if self.kind == "box":
            point = self.centre
            for index in range(3):
                axis = self.axes[index]
                point = _add(point, _scale(axis, _sign(_dot(d, axis)) * self.half[index]))
            return point
        if self.kind == "cylinder":
            point = _add(self.centre, _scale(z, _sign(_dot(d, z)) * self.half_length))
            dx = _dot(d, self.axes[0])
            dy = _dot(d, self.axes[1])
            norm = math.hypot(dx, dy)
            if norm > CYLINDER_IN_PLANE * math.sqrt(_dot(d, d)):
                rim = _add(_scale(self.axes[0], dx), _scale(self.axes[1], dy))
                point = _add(point, _scale(rim, self.radius / norm))
            return point
        best = self.vertices[0]
        for vertex in self.vertices[1:]:
            if _dot(vertex, d) > _dot(best, d):
                best = vertex
        return best

    def farthest(self, origin: Vector, axis: Vector) -> float:
        """An upper bound on the distance of any point of the shape from the line (origin, axis); exact but for the
        cylinder (its cap centres' distance plus its radius)."""
        z = self.axes[2]
        if self.kind == "sphere":
            return axis_distance(self.centre, origin, axis) + self.radius
        if self.kind in ("capsule", "cylinder"):
            ends = (_add(self.centre, _scale(z, self.half_length)), _sub(self.centre, _scale(z, self.half_length)))
            return max(axis_distance(end, origin, axis) for end in ends) + self.radius
        points = self.vertices
        if self.kind == "box":
            points = tuple(self._corners())
        return max(axis_distance(point, origin, axis) for point in points)

    def circumscribed(self) -> float:
        """Radius of the least sphere about the shape's centre that holds the whole shape (core and rounding)."""
        if self.kind == "sphere":
            return self.radius
        if self.kind == "capsule":
            return self.half_length + self.radius
        if self.kind == "box":
            return math.sqrt(_dot(self.half, self.half))
        if self.kind == "cylinder":
            return math.hypot(self.radius, self.half_length)
        return max(math.sqrt(_dot(offset, offset)) for offset in (_sub(v, self.centre) for v in self.vertices))

    def _corners(self) -> list[Vector]:
        out: list[Vector] = []
        for signs in itertools.product((-1.0, 1.0), repeat=3):
            point = self.centre
            for index in range(3):
                point = _add(point, _scale(self.axes[index], signs[index] * self.half[index]))
            out.append(point)
        return out


def _scope_error(body: str, kind: object) -> IntegrityError:
    return IntegrityError(
        f"design rule clearance: body {body!r} has a {kind} shape, outside the v1 contact scope (primitives and "
        "convex hulls, ADR 0002); replace it by primitives or a convex hull"
    )


def world_shape(body: str, shape: object, pose: Pose) -> WorldShape:
    """The neutral shape `shape` of `body` placed at the body pose; a kind outside the v1 contact scope is an error."""
    if not isinstance(shape, Sphere | Capsule | Box | Cylinder | ConvexHull):
        raise _scope_error(body, getattr(shape, "shape", type(shape).__name__))
    placed = mass.compose(pose, shape.position, shape.orientation)
    matrix = mass.rotation(placed[1])
    axes = (
        mass.apply(matrix, (1.0, 0.0, 0.0)),
        mass.apply(matrix, (0.0, 1.0, 0.0)),
        mass.apply(matrix, (0.0, 0.0, 1.0)),
    )
    centre = placed[0]
    if isinstance(shape, Sphere):
        return WorldShape(body, shape.shape, centre, axes, radius=float(shape.radius))
    if isinstance(shape, Capsule | Cylinder):
        return WorldShape(
            body, shape.shape, centre, axes, radius=float(shape.radius), half_length=float(shape.length) / 2.0
        )
    if isinstance(shape, Box):
        size = shape.size
        return WorldShape(body, shape.shape, centre, axes, half=(size[0] / 2.0, size[1] / 2.0, size[2] / 2.0))
    vertices = tuple(_add(centre, mass.apply(matrix, vertex)) for vertex in shape.vertices)
    return WorldShape(body, shape.shape, centre, axes, vertices=vertices)


@dataclass(frozen=True)
class Separation:
    """Least distance between two shapes (m; negative: penetration depth), whether their cores meet, and the weight
    in [0, 1] of each sweep generator at the closest point."""

    distance: float
    overlap: bool
    weights: tuple[float, ...] = field(default_factory=tuple)
    gap: float = 0.0


@dataclass(frozen=True)
class _Point:
    w: Vector
    s: tuple[float, ...]


def _affine(points: Sequence[_Point]) -> tuple[list[float], Vector] | None:
    """Barycentric weights and the point of the affine hull of `points` nearest the origin; None when degenerate."""
    p0 = points[0].w
    edges = [_sub(point.w, p0) for point in points[1:]]
    k = len(edges)
    if k == 0:
        return [1.0], p0
    rows = [[_dot(edges[i], edges[j]) for j in range(k)] + [-_dot(edges[i], p0)] for i in range(k)]
    scale = max(rows[i][i] for i in range(k))
    if scale <= 0.0:
        return None
    for column in range(k):
        pivot = max(range(column, k), key=lambda row: abs(rows[row][column]))
        if abs(rows[pivot][column]) <= 1e-13 * scale:
            return None
        rows[column], rows[pivot] = rows[pivot], rows[column]
        for row in range(k):
            if row != column:
                factor = rows[row][column] / rows[column][column]
                for entry in range(column, k + 1):
                    rows[row][entry] -= factor * rows[column][entry]
    mu = [rows[i][k] / rows[i][i] for i in range(k)]
    weights = [1.0 - sum(mu), *mu]
    point = p0
    for index in range(k):
        point = _add(point, _scale(edges[index], mu[index]))
    return weights, point


def _closest(simplex: Sequence[_Point]) -> tuple[Vector, list[_Point], list[float]]:
    """The point of the simplex's hull nearest the origin, the face holding it and its weights there."""
    best: tuple[float, list[_Point], list[float], Vector] | None = None
    for size in range(1, len(simplex) + 1):
        for face in itertools.combinations(simplex, size):
            found = _affine(face)
            if found is None:
                continue
            weights, point = found
            if min(weights) < -WEIGHT_TOLERANCE:
                continue
            clamped = [max(0.0, weight) for weight in weights]
            total = sum(clamped)
            clamped = [weight / total for weight in clamped]
            point = (0.0, 0.0, 0.0)
            for index, item in enumerate(face):
                point = _add(point, _scale(item.w, clamped[index]))
            norm = _dot(point, point)
            if best is None or norm < best[0]:
                best = (norm, list(face), clamped, point)
    if best is None:
        raise IntegrityError("design rule clearance: the distance query met an empty simplex")
    kept = [index for index, weight in enumerate(best[2]) if weight > 0.0]
    if len(kept) == 0:
        kept = [0]
    return best[3], [best[1][index] for index in kept], [best[2][index] for index in kept]


def separation(a: WorldShape, b: WorldShape, generators: Sequence[Vector] = ()) -> Separation:
    """Least distance between `a` and `b` with the Minkowski difference a - b swept by the segments [0, 1] g of each
    generator g (GJK distance, never read high; see the module text)."""

    def support(d: Vector) -> _Point:
        point = _sub(a.support(d), b.support(_scale(d, -1.0)))
        weights: list[float] = []
        for generator in generators:
            if _dot(d, generator) > 0.0:
                point = _add(point, generator)
                weights.append(1.0)
            else:
                weights.append(0.0)
        return _Point(point, tuple(weights))

    size = pair_size(a, b, generators)
    tolerance = GJK_TOLERANCE + GJK_RELATIVE_TOLERANCE * size
    count = len(generators)
    first = support(_sub(b.centre, a.centre))
    if _dot(first.w, first.w) == 0.0:
        first = support((1.0, 0.0, 0.0))
    simplex = [first]
    weights = [1.0]
    v = first.w
    lower = -math.inf
    best = math.inf
    best_state = _weights(simplex, weights, count)
    for _ in range(GJK_ITERATIONS):
        norm = math.sqrt(_dot(v, v))
        if norm <= tolerance:
            return Separation(0.0, True, _weights(simplex, weights, count))
        if norm >= best:
            return _stalled(a, b, lower, best, size, best_state)
        best = norm
        best_state = _weights(simplex, weights, count)
        w = support(_scale(v, -1.0))
        lower = max(lower, _dot(v, w.w) / norm)
        if norm - lower <= tolerance:
            core = max(lower, 0.0)
            return Separation(core - a.rounding - b.rounding, False, best_state)
        simplex.append(w)
        v, simplex, weights = _closest(simplex)
    return _stalled(a, b, lower, best, size, best_state)


def pair_size(a: WorldShape, b: WorldShape, generators: Sequence[Vector] = ()) -> float:
    """The pair's size (m) the distance query's tolerances scale with: the larger shape's circumscribed radius about
    its centre, plus the lengths of the sweep generators."""
    swept = sum(math.sqrt(_dot(generator, generator)) for generator in generators)
    return max(a.circumscribed(), b.circumscribed()) + swept


def _stalled(
    a: WorldShape, b: WorldShape, lower: float, upper: float, size: float, weights: tuple[float, ...]
) -> Separation:
    limit = GJK_GAP_LIMIT * size
    if lower <= 0.0:
        if upper <= limit:
            return Separation(0.0, True, weights, upper)
        raise IntegrityError(
            f"design rule clearance: the distance between {a.body!r} ({a.kind}) and {b.body!r} ({b.kind}) did not "
            f"converge: no separation is proven and the distance may be up to {upper:.3g} m, above "
            f"{GJK_GAP_LIMIT:g} of the pair's size {size:.6g} m"
        )
    gap = upper - lower
    if gap > limit:
        raise IntegrityError(
            f"design rule clearance: the distance between {a.body!r} ({a.kind}) and {b.body!r} ({b.kind}) did not "
            f"converge: the bounds stay {gap:.3g} m apart, above {GJK_GAP_LIMIT:g} of the pair's size {size:.6g} m"
        )
    return Separation(lower - a.rounding - b.rounding, False, weights, gap)


def _weights(simplex: Sequence[_Point], weights: Sequence[float], count: int) -> tuple[float, ...]:
    out = [0.0] * count
    for point, weight in zip(simplex, weights, strict=True):
        for index in range(count):
            out[index] += weight * point.s[index]
    return tuple(min(1.0, max(0.0, value)) for value in out)


@dataclass(frozen=True)
class PathJoint:
    """A moving joint on the tree path of a pair: its side (+1 the first body's, -1 the second's), its depth on that
    side's chain (0 the body's own joint), its samples, and for a revolute joint the largest turn to a sample."""

    joint: Joint
    child: str
    side: float
    depth: int
    values: tuple[float, ...]
    turn: float = 0.0


def _chain(by_name: dict[str, Body], name: str) -> list[str]:
    out: list[str] = []
    while name in by_name:
        out.append(name)
        name = by_name[name].parent
    return out


def path_joints(
    by_name: dict[str, Body], first: str, second: str, parameters: ClearanceParameters
) -> tuple[list[PathJoint], list[PathJoint]]:
    """The prismatic and revolute joints on the tree path between two bodies, with their samples; fixed joints add
    nothing, any other moving joint is an error naming it."""
    up_first = _chain(by_name, first)
    up_second = _chain(by_name, second)
    common = set(up_first) & set(up_second)
    prismatic: list[PathJoint] = []
    revolute: list[PathJoint] = []
    for side, chain in ((1.0, up_first), (-1.0, up_second)):
        for depth, name in enumerate(chain):
            if name in common:
                break
            joint = by_name[name].joint
            if joint is None or joint.type == "fixed":
                continue
            lower, upper = joint_limits(joint)
            where = f"on the path between {first!r} and {second!r}"
            if joint.type == "prismatic":
                if lower is None or upper is None:
                    raise IntegrityError(
                        f"design rule clearance: prismatic joint {joint.name!r} {where} is not limited on both sides; "
                        "give it limits or ignore the pair"
                    )
                values = {lower, upper}
                if lower <= 0.0 <= upper:
                    values.add(0.0)
                interior = uniform_grid(lower, upper, parameters.samples_per_prismatic_joint + 2)[1:-1]
                values.update(interior)
                prismatic.append(PathJoint(joint, name, side, depth, tuple(sorted(values))))
            elif joint.type == "revolute":
                count = parameters.samples_per_rotary_joint
                if lower is not None and upper is not None:
                    grid = sorted(set(uniform_grid(lower, upper, count)))
                    turn = (upper - lower) / (count - 1) / 2.0
                else:
                    grid = full_circle(count)
                    turn = math.pi / count
                revolute.append(PathJoint(joint, name, side, depth, tuple(grid), turn))
            else:
                raise IntegrityError(
                    f"design rule clearance: joint {joint.name!r} ({joint.type}) {where} moves without limits; only "
                    "fixed, limited prismatic and revolute joints are sampled, so ignore the pair"
                )
    return prismatic, revolute


def _cells(values: Sequence[float]) -> list[tuple[float, float]]:
    if len(values) == 1:
        return [(values[0], values[0])]
    return [(values[index], values[index + 1]) for index in range(len(values) - 1)]


def _pair_key(first: str, second: str) -> frozenset[str]:
    return frozenset((first, second))


@dataclass
class _Worst:
    value: float = math.inf
    detail: tuple[tuple[str, float], ...] = ()
    overlap: bool = False


def _not_judged(subject: str, value: float, note: str) -> RuleRow:
    """A line of the report for what the rule leaves out for a stated reason; never flagged."""
    return RuleRow(subject, NOT_JUDGED, value, math.nan, False, (), note)


class Clearance(DesignRule):
    name = "clearance"
    requirement = "INT-016"
    parameters = ClearanceParameters

    def evaluate(self, inputs: RuleInputs, parameters: StrictModel) -> tuple[RuleRow, ...]:
        if not isinstance(parameters, ClearanceParameters):
            raise TypeError("clearance takes ClearanceParameters")
        by_name = {body.name: body for body in inputs.bodies}
        for body in inputs.bodies:
            for shape in body.shapes:
                kind = getattr(shape, "shape", None)
                if kind not in SHAPE_KINDS:
                    raise _scope_error(body.name, kind)
        jointed = {_pair_key(body.name, body.parent) for body in inputs.bodies if body.parent in by_name and body.joint}
        for role, pairs in (("include_jointed", parameters.include_jointed), ("ignore", parameters.ignore)):
            for pair in pairs:
                for name in pair:
                    if name not in by_name:
                        raise IntegrityError(f"design rule clearance: {role} names {name!r}, not a body of the build")
                if pair[0] == pair[1]:
                    raise IntegrityError(f"design rule clearance: {role} pairs {pair[0]!r} with itself")
                if role == "include_jointed" and _pair_key(pair[0], pair[1]) not in jointed:
                    raise IntegrityError(
                        f"design rule clearance: include_jointed lists {pair[0]!r} and {pair[1]!r}, which no joint "
                        "joins directly"
                    )
        included = {_pair_key(pair[0], pair[1]) for pair in parameters.include_jointed}
        ignored = {_pair_key(pair[0], pair[1]) for pair in parameters.ignore}
        excluded = {_pair_key(pair[0], pair[1]) for pair in inputs.contact_exclusions}
        shaped = [body for body in inputs.bodies if len(body.shapes) > 0]
        rows: list[RuleRow] = []
        skipped: list[RuleRow] = []
        jointed_count = 0
        for first, second in itertools.combinations(shaped, 2):
            key = _pair_key(first.name, second.name)
            subject = f"{first.name}/{second.name}"
            if key in ignored:
                skipped.append(
                    _not_judged(subject, math.nan, f"clearance: {subject} not judged: ignored by the design")
                )
                continue
            if key in included:
                rows.append(self._pair(inputs.bodies, by_name, first, second, parameters))
                continue
            if key in excluded:
                skipped.append(
                    _not_judged(
                        subject,
                        math.nan,
                        f"clearance: {subject} not judged: a contact exclusion of the design (contacts.exclusions), "
                        "an intended contact",
                    )
                )
                continue
            if key in jointed:
                jointed_count += 1
                continue
            rows.append(self._pair(inputs.bodies, by_name, first, second, parameters))
        skipped.append(
            _not_judged(
                "jointed_pairs",
                float(jointed_count),
                f"clearance: pairs joined directly by a joint not judged: {jointed_count}",
            )
        )
        skipped.append(
            _not_judged(
                "world",
                float(inputs.world_shapes),
                f"clearance: world shapes not judged: {inputs.world_shapes}",
            )
        )
        return (*rows, *skipped)

    def _pair(
        self,
        bodies: Sequence[Body],
        by_name: dict[str, Body],
        first: Body,
        second: Body,
        parameters: ClearanceParameters,
    ) -> RuleRow:
        subject = f"{first.name}/{second.name}"
        prismatic, revolute = path_joints(by_name, first.name, second.name, parameters)
        choices = [item.values for item in prismatic] + [item.values for item in revolute]
        check_configurations(
            "clearance",
            configuration_count(choices),
            parameters.max_configurations,
            "sample more coarsely (samples_per_rotary_joint, samples_per_prismatic_joint), raise "
            "max_configurations, or ignore the pair",
            subject,
        )
        worst = _Worst()
        cells = [_cells(item.values) for item in prismatic]
        for angles in itertools.product(*[item.values for item in revolute]):
            for cell in itertools.product(*cells):
                coordinates: dict[str, float] = {}
                for item, angle in zip(revolute, angles, strict=True):
                    coordinates[item.joint.name] = angle
                for item, (low, _high) in zip(prismatic, cell, strict=True):
                    coordinates[item.joint.name] = low
                poses = body_poses(bodies, coordinates)
                generators = [
                    _scale(world_axis(poses[item.child], item.joint.axis), item.side * (high - low))
                    for item, (low, high) in zip(prismatic, cell, strict=True)
                ]
                shapes_first = [world_shape(first.name, shape, poses[first.name]) for shape in first.shapes]
                shapes_second = [world_shape(second.name, shape, poses[second.name]) for shape in second.shapes]
                nearest: Separation | None = None
                for a, b in itertools.product(shapes_first, shapes_second):
                    found = separation(a, b, generators)
                    if nearest is None or found.distance < nearest.distance:
                        nearest = found
                if nearest is None:
                    raise TypeError("a judged pair without shapes")
                bound = 0.0
                for item in revolute:
                    moving = shapes_first
                    if item.side < 0.0:
                        moving = shapes_second
                    origin = poses[item.child][0]
                    axis = world_axis(poses[item.child], item.joint.axis)
                    radius = max(shape.farthest(origin, axis) for shape in moving)
                    for other, (low, high) in zip(prismatic, cell, strict=True):
                        if other.side == item.side and other.depth < item.depth:
                            radius += high - low
                    bound += radius * item.turn
                value = nearest.distance - bound
                worse = value < worst.value and nearest.overlap == worst.overlap
                if worse or (nearest.overlap and not worst.overlap):
                    configuration = dict(coordinates)
                    for item, (low, high), weight in zip(prismatic, cell, nearest.weights, strict=True):
                        configuration[item.joint.name] = low + weight * (high - low)
                    detail: tuple[tuple[str, float], ...] = (
                        *sorted(configuration.items()),
                        ("sampled_distance", nearest.distance),
                        ("between_samples_bound", bound),
                    )
                    if nearest.gap > 0.0:
                        detail = (*detail, ("distance_bound_gap", nearest.gap))
                    if nearest.overlap:
                        detail = (*detail, ("overlap", 1.0))
                    worst = _Worst(value, detail, nearest.overlap)
        note = (
            "least distance over the joint ranges: prismatic joints swept exactly between samples, revolute joints "
            "sampled less sum r_max delta / 2"
        )
        if worst.overlap:
            note = f"{note}; the shapes overlap (cores meet), value 0 with no depth"
        flagged = worst.value < parameters.min_clearance or worst.overlap
        sampled = dict(worst.detail).get("sampled_distance", math.nan)
        if flagged and not worst.overlap and sampled >= parameters.min_clearance:
            note = (
                f"{note}; flagged by the between-samples bound alone: the sampled distance {sampled:.6g} m is at or "
                "above min_clearance, so sample finer (raise samples_per_rotary_joint) before reading an interference"
            )
        return RuleRow(subject, "clearance", worst.value, parameters.min_clearance, flagged, worst.detail, note)


RULE = Clearance
