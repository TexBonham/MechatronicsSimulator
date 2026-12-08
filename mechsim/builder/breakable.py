"""Breakable fastenings (INT-030, BLD-031, ADR 0010 tier 2): the build of a fastening a modeled failure can release.

A fastening holds its body across a fixed joint inside the kinematic tree, which has no constraint row to disable
(ENG-033 disables loop constraints only). `breakable_fastenings(model, names)` rebuilds each named fastening's held
body as a free body under world at its world pose with every joint at zero, its joint keeping its name (so the
fastening still names it), its children unchanged, and returns the payload map {held body: parent body} the run welds
with the adapter's releasable payload weld (ENG-035, `release_load`); the held pair is added to the contact exclusions
(a fixed joint excluded it, translate.py). Every fastening not named is built exactly as before. Refused: an unknown
name, a held joint that is not fixed (the weld replaces a rigid joint only), a fastening held on the world (the weld
needs a carrier body), and a body held by a rope or already a payload.
"""

from __future__ import annotations

import json
from collections.abc import Sequence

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
