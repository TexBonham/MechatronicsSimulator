"""The mass that moves rigidly with a joint's child body in the neutral model: its joint subtree and the lumped member
chains rooted on it (BLD-041, PHY-037). One count, read by the builder's damping anchor, the run-damping line and the
native translation's mode lines; it depends on the neutral model only. `driven_inertia` is the same subtree's
inertia about the joint's axis, the count a revolute output (a gear pair) uses in place of the mass (BLD-041,
BLD-035)."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from mechsim.physics.neutral import LumpedMember, PhysicsModel


def chain_mass(member: LumpedMember) -> float:
    """The mass of a lumped member's chain bodies as the engine builds them (`core/engine` lumped beam): segments of
    density x area x span, l = L / N, N - 1 full spans and a half span at the tip, a pinned root adding a half-span pin
    segment (a clamped root leaves its half span on the parent, so rho A (L - l / 2)), and a roller body of
    roller_mass_fraction x rho A L at a roller or clamped far end."""
    section = member.section
    per_length = float(section.density) * float(section.area)
    length = float(section.length)
    segment = length / member.segments
    spans = [segment] * (member.segments - 1) + [0.5 * segment]
    if member.root == "pinned":
        spans = [0.5 * segment, *spans]
    total = 0.0
    for span in spans:
        total += per_length * span
    if member.end != "free":
        total += float(member.roller_mass_fraction) * per_length * length
    return total


@dataclass(frozen=True)
class DrivenSubtree:
    """What moves rigidly with a joint's child `root`: the bodies of its joint subtree, their mass, and the mass of the
    lumped member chains rooted on any of them (each chain's bodies are the engine's children of its parent body, so a
    body a member carries is a child of the member's parent and already in the subtree, ENG-052)."""

    bodies: frozenset[str]
    body_mass: float
    chain_mass: float

    @property
    def mass(self) -> float:
        return self.body_mass + self.chain_mass


def driven_subtree(model: PhysicsModel, root: str) -> DrivenSubtree:
    """`root`'s subtree in `model` (every parent listed before its children) with its member chains (BLD-041, PHY-037);
    the one count of the driven mass for the builder's damping anchor, the run-damping line and the mode line."""
    names = {root}
    total = 0.0
    for body in model.bodies:
        if body.name in names or body.parent in names:
            names.add(body.name)
            total += float(body.mass)
    chains = 0.0
    for member in model.lumped_members:
        if member.parent in names:
            chains += chain_mass(member)
    return DrivenSubtree(frozenset(names), total, chains)


def driven_mass(model: PhysicsModel, root: str) -> float:
    """The mass the engine moves with the joint whose child is `root`: its subtree's bodies and member chains."""
    return driven_subtree(model, root).mass


Vector = tuple[float, float, float]
Turn = tuple[float, float, float, float]


def _multiply(a: Sequence[float], b: Sequence[float]) -> Turn:
    aw, ax, ay, az = (float(value) for value in a)
    bw, bx, by, bz = (float(value) for value in b)
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _rotate(q: Sequence[float], v: Sequence[float]) -> Vector:
    w, x, y, z = (float(value) for value in q)
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    )


def _conjugate(q: Sequence[float]) -> Turn:
    return (float(q[0]), -float(q[1]), -float(q[2]), -float(q[3]))


def _add(a: Sequence[float], b: Sequence[float]) -> Vector:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return float(a[0] * b[0] + a[1] * b[1] + a[2] * b[2])


def reference_poses(model: PhysicsModel) -> dict[str, tuple[Vector, Turn]]:
    """Each body's world origin and orientation with every joint at zero: the joint's placement in the parent frame
    (bodies are listed parent first)."""
    poses: dict[str, tuple[Vector, Turn]] = {}
    for body in model.bodies:
        position: Vector = (0.0, 0.0, 0.0)
        orientation: Turn = (1.0, 0.0, 0.0, 0.0)
        if body.parent in poses:
            position, orientation = poses[body.parent]
        joint = body.joint
        if joint is not None:
            position = _add(position, _rotate(orientation, [float(value) for value in joint.position]))
            orientation = _multiply(orientation, joint.orientation)
        poses[body.name] = (position, orientation)
    return poses


def _off_axis(point: Sequence[float], origin: Sequence[float], axis: Sequence[float]) -> Vector:
    r = (point[0] - origin[0], point[1] - origin[1], point[2] - origin[2])
    along = _dot(r, axis)
    return (r[0] - along * axis[0], r[1] - along * axis[1], r[2] - along * axis[2])


def driven_inertia(model: PhysicsModel, root: str) -> float:
    """The inertia (kg m^2) about the axis of `root`'s joint, at the reference configuration (every joint at zero), of
    what moves rigidly with it (`driven_subtree`): each body's centroidal inertia about the axis, a^T I a in its own
    axes, plus m |r_perp|^2, r_perp its centre of mass's offset from the axis line through the joint origin; each
    lumped member chain rooted on one of them as the engine masses it (`chain_mass`: the span [l / 2, L] on a clamped
    root, [0, L] on a pinned one) taken as a uniform bar along its frame x, m / 3 (|p0|^2 + p0 . p1 + |p1|^2) with
    p0, p1 its ends' offsets from the axis (exact for a line of uniform density), plus its sections' polar term
    2 rho I s (a . e)^2, and a roller or clamped far end's roller body at x = L with its m l^2 (the composite's terms
    in `builder.breakable.held_composite`)."""
    subtree = driven_subtree(model, root)
    poses = reference_poses(model)
    bodies = {body.name: body for body in model.bodies}
    origin, turn = poses[root]
    joint = bodies[root].joint
    raw: Sequence[float] = (0.0, 0.0, 1.0)
    if joint is not None and joint.axis is not None:
        raw = [float(value) for value in joint.axis]
    norm = math.sqrt(_dot(raw, raw))
    axis = _rotate(turn, (raw[0] / norm, raw[1] / norm, raw[2] / norm))
    total = 0.0
    for name in sorted(subtree.bodies):
        body = bodies[name]
        position, orientation = poses[name]
        local = _rotate(_conjugate(orientation), axis)
        i = body.inertia
        tensor = ((i.ixx, i.ixy, i.ixz), (i.ixy, i.iyy, i.iyz), (i.ixz, i.iyz, i.izz))
        own = sum(local[r] * float(tensor[r][c]) * local[c] for r in range(3) for c in range(3))
        com = _add(position, _rotate(orientation, [float(value) for value in body.com]))
        arm = _off_axis(com, origin, axis)
        total += own + float(body.mass) * _dot(arm, arm)
    for member in model.lumped_members:
        if member.parent not in subtree.bodies:
            continue
        section = member.section
        length = float(section.length)
        step = length / int(member.segments)
        start = 0.0
        if member.root == "clamped":
            start = 0.5 * step
        rho = float(section.density)
        position, orientation = poses[member.parent]
        frame = _multiply(orientation, member.orientation)
        base = _add(position, _rotate(orientation, [float(value) for value in member.position]))
        direction = _rotate(frame, (1.0, 0.0, 0.0))
        near = _off_axis(_add(base, tuple(start * value for value in direction)), origin, axis)
        far = _off_axis(_add(base, tuple(length * value for value in direction)), origin, axis)
        span = length - start
        mass = rho * float(section.area) * span
        total += mass / 3.0 * (_dot(near, near) + _dot(near, far) + _dot(far, far))
        total += 2.0 * rho * float(section.second_moment_of_area) * span * _dot(axis, direction) ** 2
        if member.end != "free":
            roller = float(member.roller_mass_fraction) * rho * float(section.area) * length
            total += roller * (_dot(far, far) + step * step)
    return total
