"""`build`: a validated design to the neutral physics model, wiring table, chip configuration and member list."""

from __future__ import annotations

import math
from collections.abc import Collection, Mapping
from pathlib import Path

from mechsim.builder.physics import Collector, build_physics, payload_ropes
from mechsim.builder.result import BuildError, BuildResult
from mechsim.builder.wiring import build_wiring
from mechsim.design.cad import StepImporter
from mechsim.design.chip import Chip, shipped_chips
from mechsim.design.schema import Design, StepGeometry, open_name
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import Registry, RegistryError
from mechsim.materials.schema import Material
from mechsim.physics.neutral import Rope

UNSET_BLOB = "0" * 40

# KER-009 tick order: physics, tier 1 integrity, sensors, controller, signal layer, then the rail (power and its
# safety gates), drivers, steppers and transmissions; the recorder last. Instances keep design order in a group.
COMPONENT_GROUPS: tuple[tuple[str, ...], ...] = (("power", "safety"), ("driver",), ("actuator",), ("transmission",))


def module_order(design: Design, registry: Registry) -> tuple[str, ...]:
    """Module instances in the KER-009 tick order, the order the runner spawns seeds in (D1)."""

    def category(name: str) -> str:
        return registry.component_type(name).category

    components = [component for component in design.components if registry.has_type(component.type)]
    order = ["physics", "integrity"]
    order += [component.name for component in components if category(component.type) in ("sensor", "front_end")]
    order += ["controller", "signals"]
    for group in COMPONENT_GROUPS:
        order += [component.name for component in components if category(component.type) in group]
    placed = set(order)
    order += [component.name for component in components if component.name not in placed]
    order.append("recorder")
    return tuple(order)


def unused_value_lines(design: Design, registry: Registry) -> list[str]:
    """One line per catalog part of the design that gives values above its tier, naming them (LIB-006): the build and
    the integrity checks read the part's tier's values and the lower tiers' only, so these change nothing. A
    signal-layer part gets none, as sig.md has it: its line is for a selected tier that is not evaluated (SIG-031)."""
    names = [str(component.part) for component in design.components]
    names += [str(rope.part) for rope in design.ropes]
    names += [str(bearing.part) for joint in design.joints for bearing in joint.bearings]
    names += [str(body.catalog_part.part) for body in design.bodies if body.catalog_part is not None]
    lines: list[str] = []
    for name in dict.fromkeys(names):
        if not registry.has_part(name) or len(registry.part(name).unused) == 0:
            continue
        part = registry.part(name)
        kind = registry.component_type(part.type)
        if kind.category in SIGNAL_CATEGORIES:
            continue
        values = ", ".join(f"{value} (tier '{kind.parameter_tier(value)}')" for value in part.unused)
        lines.append(f"part '{name}' is at tier '{part.tier}'; its values above that tier are not used: {values}")
    return lines


def component_mass_lines(design: Design, registry: Registry) -> list[str]:
    """One line naming the components whose parts state a mass, with their sum (BLD-047): the builder adds none of them
    to a body, so a design whose bodies leave them out runs too light."""
    masses: dict[str, float] = {}
    open_masses: list[str] = []
    for component in design.components:
        if not registry.has_part(str(component.part)):
            continue
        if open_name(component.overrides.get("mass")) is not None:
            open_masses.append(component.name)
            continue
        overrides = {name: value for name, value in component.overrides.items() if open_name(value) is None}
        try:
            mass = registry.resolve_part(str(component.part), overrides).values.get("mass")
        except RegistryError:
            continue
        if isinstance(mass, float) and mass > 0.0:
            masses[component.name] = mass
    if len(masses) + len(open_masses) == 0:
        return []
    named = ", ".join(
        [f"{name} {mass:.6g} kg" for name, mass in masses.items()]
        + [f"{name} an open value, not in the sum" for name in open_masses]
    )
    return [
        f"component masses are in no body's mass, which states all it carries: {math.fsum(masses.values()):.6g} kg in "
        f"{len(masses)} components (BLD-047): {named}"
    ]


def _unbacked_step_bodies(design: Design, importer: StepImporter | None, base: Path | None) -> list[str]:
    """Coordinator ruling 10 (BLD-044): on a release design, a STEP body with neither hull files nor an importer (so no
    collision shapes) fails the build naming the body; a draft keeps the builder's note."""
    failures: list[str] = []
    for body in design.bodies:
        geometry = body.geometry
        if not isinstance(geometry, StepGeometry) or len(geometry.hulls) > 0:
            continue
        if importer is None or base is None:
            failures.append(
                f"body '{body.name}': STEP geometry with no hull files and no importer has no collision shapes, "
                "refused on a release design (BLD-044, ruling 10)"
            )
    return failures


def build(
    design: Design,
    registry: Registry,
    materials: Mapping[str, Material],
    *,
    chips: Mapping[str, Chip] | None = None,
    supported_elements: Collection[str] | None = None,
    adapter: str = "any",
    step_importer: StepImporter | None = None,
    base: Path | None = None,
    blob: str | None = None,
    rigid_members: bool = False,
) -> BuildResult:
    """Build `design`; raise `BuildError` listing every failure, emitting nothing (BLD-025).

    `supported_elements` (element kinds, `physics.element_kinds`) is the target adapter's list; None accepts all.
    `blob` is the design file's git blob hash (D3); it defaults to the design's source_hash, or zeros when unset.
    `base` (the folder STEP and hull files resolve against) defaults to the loaded design file's folder (BLD-044).
    """
    collector = Collector()
    if base is None:
        base = design._source_dir
    stamp = blob
    if stamp is None:
        stamp = design.source_hash
        if stamp == "unset":
            stamp = UNSET_BLOB
    if chips is None:
        chips = shipped_chips()
    physics = build_physics(
        design,
        registry,
        dict(materials),
        collector,
        blob=stamp,
        supported_elements=supported_elements,
        adapter=adapter,
        step_importer=step_importer,
        base=base,
        rigid_members=rigid_members,
    )
    ropes: tuple[Rope, ...] = ()
    if physics.model is not None:
        ropes = payload_ropes(design, registry, collector)
    wiring, chip = build_wiring(design, registry, chips, collector)
    if design.status == "release":
        collector.failures.extend(_unbacked_step_bodies(design, step_importer, base))
    collector.notes.extend(unused_value_lines(design, registry))
    collector.notes.extend(component_mass_lines(design, registry))
    if len(collector.failures) > 0:
        raise BuildError(collector.failures)
    if len(collector.pending) > 0 and design.status == "release":
        raise BuildError([f"release design holds an open value at {path}" for path in collector.pending])
    return BuildResult.model_validate(
        {
            "design": design,
            "module_instances": module_order(design, registry),
            "physics": physics.model,
            "wiring": wiring,
            "chip": chip,
            "members": physics.members,
            "lumped": physics.lumped,
            "pending": tuple(sorted(set(collector.pending))),
            "notes": tuple(collector.notes),
            "payload_ropes": ropes,
        },
        context={"registry": registry},
    )
