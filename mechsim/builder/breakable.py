"""Breakable fastenings (INT-030, BLD-031, ADR 0010 tier 2): the build of a fastening a modeled failure can release.

A fastening holds its body across a fixed joint inside the kinematic tree, which has no constraint row to disable
(ENG-033 disables loop constraints only). `breakable_fastenings(model, names)` rebuilds each named fastening's held
body as a free body under world at its world pose with every joint at zero, its joint keeping its name (so the
fastening still names it), its children unchanged, and returns the payload map {held body: parent body} the run welds
with the adapter's releasable payload weld (ENG-035, `release_load`); the held pair is added to the contact exclusions
(a fixed joint excluded it, translate.py). Every fastening not named is built exactly as before. Refused: an unknown
name, a held joint that is not fixed (the weld replaces a rigid joint only), a fastening held on the world (the weld
needs a carrier body), and a body held by a rope or already a payload.

The weld does not take the held body's own mass: `weld_gains(model, held, welds, masses)` sizes it for the composite
it holds (`held_composite`, review blocker of brief M4-I6b), the entry the run writes into the native document's
`payloads[].weld`; `WELD_FREQUENCY` is the one weld frequency of a breakable fastening.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from mechsim.builder.payload import _pose
from mechsim.builder.result import BuildError
from mechsim.physics.neutral import WORLD, PhysicsModel


def breakable_fastenings(model: PhysicsModel, names: Sequence[str]) -> tuple[PhysicsModel, dict[str, str]]:
    """The model with each named fastening's held body free under world, and the welds {held body: parent}."""
    if len(names) == 0:
        return model, {}
    problems: list[str] = []
    held: dict[str, str] = {}
    known = {str(fastening.name): fastening for fastening in model.fastenings}
    joints = {str(body.joint.name): body for body in model.bodies if body.joint is not None}
    rope_ends = {str(rope.to_body) for rope in model.ropes} | {str(rope.from_body) for rope in model.ropes}
    for name in names:
        fastening = known.get(str(name))
        if fastening is None:
            problems.append(f"fastener break: no fastening '{name}' in the model")
            continue
        body = joints.get(str(fastening.joint))
        if body is None or body.joint is None:
            problems.append(f"fastener break: fastening '{name}': joint '{fastening.joint}' is not in the model")
            continue
        if body.joint.type != "fixed":
            problems.append(
                f"fastener break: fastening '{name}': held across the {body.joint.type} joint '{body.joint.name}'; "
                "only a fixed joint is replaced by a releasable weld"
            )
            continue
        if body.parent == WORLD:
            problems.append(
                f"fastener break: fastening '{name}': '{body.name}' is held on the world; the weld needs a carrier body"
            )
            continue
        if str(body.name) in rope_ends:
            problems.append(f"fastener break: fastening '{name}': '{body.name}' ends a rope")
            continue
        held[str(body.name)] = str(body.parent)
    if problems:
        raise BuildError(problems)
    data = json.loads(model.model_dump_json())
    for entry in data["bodies"]:
        if entry["name"] not in held:
            continue
        position, orientation = _pose(model, entry["name"])
        entry["parent"] = WORLD
        entry["joint"] = {
            "name": entry["joint"]["name"],
            "type": "free",
            "position": [f"{value!r} m" for value in position],
            "orientation": list(orientation),
        }
    contacts = data.get("contacts")
    if contacts is not None:
        listed = {frozenset(pair) for pair in contacts.get("exclusions", [])}
        for child, parent in sorted(held.items()):
            if frozenset((child, parent)) not in listed:
                contacts["exclusions"] = [*contacts.get("exclusions", []), [parent, child]]
    return PhysicsModel.model_validate(data), held


WELD_FREQUENCY = 1000.0


def _rotation(q: Sequence[float]) -> np.ndarray:
    w, x, y, z = (float(value) for value in q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _dot(a: Sequence[float] | np.ndarray, b: Sequence[float] | np.ndarray) -> float:
    """a . b of two 3-vectors, summed in a fixed order: numpy's `@` and `dot` go to OpenBLAS, whose kernel (picked
    by CPU at run time) changes the last bits (INV-023)."""
    return float(a[0]) * float(b[0]) + float(a[1]) * float(b[1]) + float(a[2]) * float(b[2])


def _apply(matrix: np.ndarray, vector: Sequence[float] | np.ndarray) -> np.ndarray:
    """matrix vector for a 3 x 3 matrix, elementwise (`_dot` per row)."""
    return np.array([_dot(matrix[row], vector) for row in range(3)], dtype=np.float64)


def _product(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a b for 3 x 3 matrices, elementwise (`_dot` per entry)."""
    return np.array([[_dot(a[row], b[:, column]) for column in range(3)] for row in range(3)], dtype=np.float64)


def _point(model: PhysicsModel, body: str, local: Sequence[float]) -> np.ndarray:
    origin, turn = _pose(model, body)
    point: np.ndarray = np.asarray(origin, dtype=np.float64) + _apply(_rotation(turn), [float(v) for v in local])
    return point


def _about(tensor: np.ndarray, mass: float, arm: np.ndarray) -> np.ndarray:
    shifted: np.ndarray = tensor + mass * (_dot(arm, arm) * np.eye(3) - np.outer(arm, arm))
    return shifted


def held_composite(
    model: PhysicsModel,
    held: str,
    welds: Mapping[str, str],
    masses: Mapping[str, float] | None = None,
    fastening: str | None = None,
) -> tuple[float, np.ndarray, tuple[str, ...]]:
    """The composite mass M (kg), inertia tensor (kg m^2, about the held body's centre of mass, in its body frame)
    and element names of everything weld `held` carries at the reference configuration (every joint at zero): the
    held body; every body below it through any joint; every body welded (`welds`, welded body to carrier) to one of
    those; every lumped member rooted on one of those, as the engine builds it (its massed span, [l / 2, L] for a
    clamped root whose stub is the parent's, [0, L] for a pinned one, a uniform bar rho A s with m s^2 / 12 about the
    two transverse axes and the segments' axial term 2 rho I s, exact for the straight chain; a roller end's mass at
    x = L with its m l^2); every rope hung from one of those (mass mu L_rest uniform along the line between its end
    points, m d d^T / 12 about its midpoint) and the body at its far end; recursively. `masses` replaces a body's
    mass (its inertia scaled with it, as the engine's mass change does). Refused (`BuildError` naming `fastening` and
    the element): a loop constraint or a rope joining the subtree to a body outside it, whose load the composite
    cannot carry."""
    label = fastening or held
    below: dict[str, list[str]] = {}
    for body in model.bodies:
        below.setdefault(str(body.parent), []).append(str(body.name))
    for child, carrier in welds.items():
        below.setdefault(str(carrier), []).append(str(child))
    for rope in model.ropes:
        below.setdefault(str(rope.from_body), []).append(str(rope.to_body))
    bodies = {str(body.name): body for body in model.bodies}
    given = dict(masses or {})
    position, orientation = _pose(model, held)
    rotation = _rotation(orientation)
    point = np.asarray(position, dtype=np.float64) + _apply(rotation, [float(value) for value in bodies[held].com])
    seen: set[str] = set()
    pending = [held]
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        pending.extend(below.get(name, []))
    problems: list[str] = []
    for constraint in model.constraints:
        if (str(constraint.body_a) in seen) != (str(constraint.body_b) in seen):
            problems.append(
                f"fastener break: '{label}': the {constraint.type} constraint between '{constraint.body_a}' and "
                f"'{constraint.body_b}' joins the held subtree to a body outside it"
            )
    for rope in model.ropes:
        if str(rope.to_body) in seen and str(rope.from_body) not in seen:
            problems.append(
                f"fastener break: '{label}': rope '{rope.name}' pulls the held subtree from '{rope.from_body}', "
                "outside it"
            )
    if problems:
        raise BuildError(problems)
    mass = 0.0
    tensor = np.zeros((3, 3), dtype=np.float64)
    names: list[str] = []
    for name in sorted(seen):
        body = bodies[name]
        _, turn = _pose(model, name)
        r_body = _rotation(turn)
        i = body.inertia
        own = np.array(
            [[i.ixx, i.ixy, i.ixz], [i.ixy, i.iyy, i.iyz], [i.ixz, i.iyz, i.izz]],
            dtype=np.float64,
        )
        m = float(body.mass)
        if name in given:
            own = own * (given[name] / m)
            m = given[name]
        mass += m
        tensor += _about(_product(_product(r_body, own), r_body.T), m, _point(model, name, body.com) - point)
        names.append(name)
    for member in model.lumped_members:
        if str(member.parent) not in seen:
            continue
        section = member.section
        length = float(section.length)
        step = length / int(member.segments)
        start = 0.0
        if member.root == "clamped":
            start = 0.5 * step
        span = length - start
        rho = float(section.density)
        m = rho * float(section.area) * span
        _, turn = _pose(model, str(member.parent))
        r_member = _product(_rotation(turn), _rotation(member.orientation))
        root = _point(model, str(member.parent), member.position)
        own = np.diag([2.0 * rho * float(section.second_moment_of_area) * span, m * span**2 / 12.0, m * span**2 / 12.0])
        centroid = root + _apply(r_member, [0.5 * (start + length), 0.0, 0.0])
        mass += m
        tensor += _about(_product(_product(r_member, own), r_member.T), m, centroid - point)
        if member.end != "free":
            roller = float(member.roller_mass_fraction) * rho * float(section.area) * length
            mass += roller
            tensor += _about(
                roller * step * step * np.eye(3), roller, root + _apply(r_member, [length, 0.0, 0.0]) - point
            )
        names.append(str(member.name))
    for rope in model.ropes:
        if str(rope.from_body) not in seen:
            continue
        top = _point(model, str(rope.from_body), rope.from_point)
        bottom = _point(model, str(rope.to_body), rope.to_point)
        line = bottom - top
        m = float(rope.mass_per_length) * float(rope.rest_length)
        mass += m
        tensor += _about(
            m / 12.0 * (_dot(line, line) * np.eye(3) - np.outer(line, line)), m, 0.5 * (top + bottom) - point
        )
        names.append(str(rope.name))
    local = _product(_product(rotation.T, tensor), rotation)
    return mass, 0.5 * (local + local.T), tuple(sorted(names))


def weld_gains(
    model: PhysicsModel,
    held: str,
    welds: Mapping[str, str],
    masses: Mapping[str, float] | None = None,
    fastening: str | None = None,
) -> dict[str, Any]:
    """The weld entry of a breakable fastening's held body (the native document's `payloads[].weld`): w = 2 pi
    `WELD_FREQUENCY`, translational k = M w^2 and c = 2 M w, rotational K = I w^2 and C = 2 I w with the composite
    (`held_composite`; I tensor-valued, in the held body's frame, about its centre of mass where the weld acts).
    `masses` gives a payload whose mass a fault changes mid-run its heaviest scheduled mass, so the weld is critical
    at the heaviest load it holds and overdamped (smaller sag, never less stable) below it; a payload released
    mid-run stays in the composite on the same rule."""
    mass, inertia, _ = held_composite(model, held, welds, masses, fastening)
    w = 2.0 * math.pi * WELD_FREQUENCY
    return {
        "frequency": WELD_FREQUENCY,
        "mass": mass,
        "stiffness": mass * w * w,
        "damping": 2.0 * mass * w,
        "rotational_stiffness": [float(value) for value in (w * w * inertia).reshape(9)],
        "rotational_damping": [float(value) for value in (2.0 * w * inertia).reshape(9)],
    }
