"""Build-time design rule plugin interface (INT-038, ADR 0009 Consequences).

A design rule reads the design and its build (the neutral model and the structural member list), never a run. Each is
one class like a check (INT-001): `name`, its `parameters` model (its entry under `rules:` in `schemas/integrity.json`)
and `evaluate(inputs, parameters) -> rows`. A row names a subject, a quantity, the measured value, the limit and
whether it is flagged; the severity (`fail` or `warn`) comes from the rule's configuration entry. A rule that cannot be
evaluated for a subject raises `IntegrityError` naming what is missing, never a pass (invariant 7).
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Annotated, ClassVar, Literal

from pydantic import BeforeValidator, Field, WithJsonSchema

from mechsim.builder import mass
from mechsim.integrity.plugin import QUANTITY_PATTERN, IntegrityError, NoParameters
from mechsim.physics.neutral import Body, StructuralMember
from mechsim.schema_base import StrictModel
from mechsim.units import UnitError, parse_quantity

if TYPE_CHECKING:
    from mechsim.builder.result import BuildResult

Severity = Literal["fail", "warn"]
Vector = tuple[float, float, float]
Pose = tuple[Vector, mass.Quaternion]
WORLD = "world"


def _parser(dimension: str) -> BeforeValidator:
    def _parse(value: object) -> float:
        try:
            return parse_quantity(value, dimension)
        except UnitError as error:
            raise ValueError(str(error)) from error

    return BeforeValidator(_parse)


_QUANTITY_SCHEMA = WithJsonSchema({"type": "string", "pattern": QUANTITY_PATTERN})
LengthQuantity = Annotated[float, _parser("[length]"), _QUANTITY_SCHEMA]
AngleQuantity = Annotated[float, _parser("dimensionless"), _QUANTITY_SCHEMA]
LengthVector = Annotated[list[LengthQuantity], Field(min_length=3, max_length=3)]


NOT_JUDGED = "not_judged"


@dataclass(frozen=True)
class RuleRow:
    """One rule result: subject (member, joint pair, design), quantity, value and limit (SI), flagged or not."""

    subject: str
    quantity: str
    value: float
    limit: float
    flagged: bool
    detail: tuple[tuple[str, float], ...] = ()
    note: str = ""


@dataclass(frozen=True)
class RuleInputs:
    """What a rule reads from a build: gravity (m/s^2), the neutral bodies, the structural member list, and the design
    load mass (kg; rated load times 1 + allowance, INT-019) or None when the design states no design-load rule, the
    contact model's excluded body pairs (`contacts.exclusions`) and the count of world shapes."""

    gravity: Vector
    bodies: tuple[Body, ...]
    members: tuple[StructuralMember, ...]
    design_load: float | None
    symmetric: frozenset[str] = frozenset()
    contact_exclusions: tuple[tuple[str, str], ...] = ()
    world_shapes: int = 0


def rule_inputs(build: BuildResult) -> RuleInputs:
    """The rule inputs of a build; a build without a physics model (open values) is an error."""
    model = build.physics
    if model is None:
        raise IntegrityError("design rules: the build has no physics model (open values remain); resolve them first")
    load: float | None = None
    structural = build.design.structural
    if structural is not None:
        rated = structural.design_load.rated_load
        allowance = structural.design_load.allowance
        if isinstance(rated, float) and isinstance(allowance, float):
            load = rated * (1.0 + allowance)
    gravity = (float(model.gravity[0]), float(model.gravity[1]), float(model.gravity[2]))
    symmetric = frozenset(
        body.name
        for body in build.design.bodies
        if body.flexible is not None and body.flexible.section is not None and body.flexible.section.shape is not None
    )
    exclusions: tuple[tuple[str, str], ...] = ()
    if model.contacts is not None:
        exclusions = tuple((pair[0], pair[1]) for pair in model.contacts.exclusions)
    return RuleInputs(
        gravity, tuple(model.bodies), tuple(build.members), load, symmetric, exclusions, len(model.world_shapes)
    )


@dataclass(frozen=True)
class SectionDepth:
    """A member's depth in its bending plane (m), the depth in the other plane (None when the section states no
    fibre there) and the note the row carries."""

    depth: float
    other: float | None
    note: str


def section_depth(member: StructuralMember, rule: str, symmetric: frozenset[str] = frozenset()) -> SectionDepth:
    """The section depth h in the bending plane, the member's x-y plane the lumped chain bends in (round 5 ruling 65):
    c_plus + c_minus, which for the neutral section's one extreme fibre distance c_y is 2 c_y. Exact for a section
    stated by its shape (symmetric); for an explicit fibre distance the row says 2 c_y overstates the depth of an
    asymmetric section. The x-z plane is not judged; its depth 2 c_z gives the information ratio in the detail."""
    fibre = member.section.fibre_y
    if fibre is None:
        raise IntegrityError(
            f"design rule {rule}: member {member.name!r} has no extreme fibre distance in its bending plane "
            "(section fibre_y); state the section's shape, or fibre_y and fibre_z"
        )
    note = (
        "depth in the bending plane (member x-y, ruling 65); the x-z plane is not judged, its ratio is "
        "other_plane_ratio"
    )
    if member.name not in symmetric:
        note = f"{note}; depth 2 c_y from the stated extreme fibre, which overstates the depth of an asymmetric section"
    other: float | None = None
    if member.section.fibre_z is not None:
        other = 2.0 * float(member.section.fibre_z)
    return SectionDepth(2.0 * float(fibre), other, note)


def _axis_quaternion(axis: Sequence[float], angle: float) -> mass.Quaternion:
    half = 0.5 * angle
    s = math.sin(half)
    return (math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)


def body_poses(bodies: Sequence[Body], coordinates: Mapping[str, float]) -> dict[str, Pose]:
    """World pose of each body's frame with each named single-DOF joint at its coordinate (m or rad; absent: 0, the
    reference configuration). The child frame is the joint frame (placement in the parent's frame) moved along (a
    prismatic joint) or turned about (a revolute joint) the joint's axis; other joint types stay at their reference."""
    by_name = {body.name: body for body in bodies}
    poses: dict[str, Pose] = {WORLD: (mass.ORIGIN, mass.IDENTITY)}

    def resolve(name: str, trail: tuple[str, ...]) -> Pose:
        found = poses.get(name)
        if found is not None:
            return found
        body = by_name.get(name)
        if body is None or name in trail:
            raise IntegrityError(f"design rules: body {name!r} is not in the build's body tree")
        parent = resolve(body.parent, (*trail, name))
        joint = body.joint
        if joint is None:
            pose = parent
        else:
            pose = mass.compose(parent, joint.position, joint.orientation)
            value = coordinates.get(joint.name, 0.0)
            if joint.type == "prismatic" and value != 0.0:
                along = mass.apply(mass.rotation(pose[1]), joint.axis)
                pose = (
                    (pose[0][0] + along[0] * value, pose[0][1] + along[1] * value, pose[0][2] + along[2] * value),
                    pose[1],
                )
            elif joint.type == "revolute" and value != 0.0:
                pose = (pose[0], mass.multiply(pose[1], _axis_quaternion(joint.axis, value)))
        poses[name] = pose
        return pose

    for body in bodies:
        resolve(body.name, ())
    return poses


def world_point(pose: Pose, point: Sequence[float]) -> Vector:
    offset = mass.apply(mass.rotation(pose[1]), point)
    return (pose[0][0] + offset[0], pose[0][1] + offset[1], pose[0][2] + offset[2])


def world_axis(pose: Pose, axis: Sequence[float]) -> Vector:
    return mass.apply(mass.rotation(pose[1]), axis)


class DesignRule(ABC):
    """A build-time design rule plugin (INT-038)."""

    name: ClassVar[str]
    requirement: ClassVar[str]
    parameters: ClassVar[type[StrictModel]] = NoParameters

    @abstractmethod
    def evaluate(self, inputs: RuleInputs, parameters: StrictModel) -> tuple[RuleRow, ...]: ...


__all__ = [
    "AngleQuantity",
    "DesignRule",
    "LengthQuantity",
    "LengthVector",
    "Pose",
    "RuleInputs",
    "RuleRow",
    "SectionDepth",
    "Severity",
    "body_poses",
    "rule_inputs",
    "section_depth",
    "world_axis",
    "world_point",
]
