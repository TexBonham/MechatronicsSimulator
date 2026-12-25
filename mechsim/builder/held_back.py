"""What the model builder refuses of one item of a design while it gives no model (DES-058): `held_back`.

`build_physics` stops before the bodies, ropes and transmissions while a value of the design is open, or once it has
refused something: a rope part without the diameter its drag needs was then told only when the last value was closed.
Here each of those items is put to the builder's own function for it, as soon as nothing that function reads is open."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any, cast

from mechsim.builder import drag
from mechsim.builder.physics import Collector, _check_overlap, _order, _primitive_shapes, _step_body, _transmission
from mechsim.design.schema import (
    Body,
    ComponentInstance,
    Design,
    Joint,
    PrimitiveGeometry,
    StepGeometry,
    iter_open_values,
    open_name,
)
from mechsim.library.registry import Registry


def held_back(design: Design, registry: Registry) -> list[str]:
    """The builder's failures of single items, in its words and, as it does, each once."""
    collector = Collector()
    ordered = _order(design, Collector())
    shapes = _shapes(design, ordered, collector)
    for body, _ in ordered:
        if _closed(body.geometry):
            stood = body.model_copy(update={"drag": _numbers(body.drag)})
            drag.body_drag(stood, collector.notes, collector.failures)
    for rope in design.ropes:
        drawn = rope.model_copy(update={"drag": _numbers(rope.drag)})
        drag.rope_drag(drawn, registry.part(rope.part), collector.notes, collector.failures)
    for component in design.components:
        kind = registry.component_type(component.type)
        if kind.category == "transmission" and kind.transmission is not None:
            _check_values(component, registry, collector)
    _check_placed(design, ordered, shapes, collector)
    return collector.failures


def _closed(value: Any) -> bool:
    return next(iter_open_values(value, ""), None) is None


def _numbers(declared: Any) -> Any:
    """Drag data with a number for each open one: whichever it comes to be, the builder refuses the same."""
    if declared is None:
        return None
    return declared.model_copy(update={path.removeprefix("."): 1.0 for path, _ in iter_open_values(declared, "")})


def _shapes(design: Design, ordered: list[tuple[Body, Joint]], collector: Collector) -> dict[str, list[dict[str, Any]]]:
    """Each body's collision shapes where its geometry is closed; a STEP body's hull files are read and checked."""
    shapes: dict[str, list[dict[str, Any]]] = {}
    for body, _ in ordered:
        geometry = body.geometry
        shapes[body.name] = []
        if not _closed(geometry):
            continue
        if isinstance(geometry, PrimitiveGeometry):
            shapes[body.name] = _primitive_shapes(geometry, "")
        if isinstance(geometry, StepGeometry):
            # Without an importer the declared mass and the density, which may be open, are not read.
            unread = cast(Any, None)
            shapes[body.name] = _step_body(body, geometry, unread, 0.0, None, design._source_dir, collector)
    return shapes


def _check_values(component: ComponentInstance, registry: Registry, collector: Collector) -> None:
    """The values of a transmission, whatever it is mounted on: the mounts are `preflight.py`'s to check, so it is put
    to the builder on a shaft and a driven joint made to suit any."""
    unset = {name for name, value in component.overrides.items() if open_name(value) is not None}
    if "self_locking" in unset:
        return
    overrides = dict(component.overrides)
    if "damping_ratio" in unset:
        overrides["damping_ratio"] = "0"
    shafts = [item.name for item in registry.component_type(component.type).mechanical.mounts if item.kind == "shaft"]
    mounts = [SimpleNamespace(mount=name, joint="shaft", body=None) for name in shafts]
    mounts.append(SimpleNamespace(mount="", joint=None, body="moved"))
    stood = component.model_copy(update={"overrides": overrides, "mechanical": mounts})
    joints = {"moved": cast(Joint, SimpleNamespace(name="moved", child="moved"))}
    _transmission(stood, registry, joints, collector)


def _check_placed(
    design: Design,
    ordered: list[tuple[Body, Joint]],
    shapes: dict[str, list[dict[str, Any]]],
    collector: Collector,
) -> None:
    """The overlap of the bodies whose place no open value decides."""
    contact = design.environment.contact
    exclusions: set[tuple[str, str]] = set()
    if contact is not None:
        exclusions = {(min(pair), max(pair)) for pair in contact.exclusions}
    placed: list[tuple[Body, Joint]] = []
    reached = {"world"}
    for body, joint in ordered:
        if joint.parent in reached and _closed(joint.placement):
            reached.add(body.name)
            placed.append((body, joint))
    _check_overlap(placed, shapes, exclusions, design.closures, collector)
