"""INV-006: fidelity tiers are additive. The signal-layer types are `test_signal_tiers.py`'s (every tiered type of the
catalog stepped at its lower tier with and without the higher tier's values), and the engine's second-order tier leaves
the default tier's recordings at their stored digests (INV-022). Here: the types outside the signal layer, whose tier
acts through the build, by comparing the whole build result of a design that uses the part, and the bearing, which only
the integrity check reads, by what the check reads of the part."""

from __future__ import annotations

import json
from collections.abc import Iterator
from typing import Any

import pytest

from mechsim.builder import BuildError, build
from mechsim.design.schema import Design, load_design, shipped_materials
from mechsim.integrity.plugin import BearingPart
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import Registry, default_registry
from mechsim.library.schema import CATALOG_DIR, CatalogPart, ComponentType, PartEntry, load_catalog_file
from mechsim.testing.schema import DESIGNS_ROOT
from tests.unit.test_builder_support import filled_gantry

# Type -> a shipped design with a part of it. A tiered type added later fails the walk until it has one here.
HOSTS = {
    "bearing": "gantry",
    "belt_pulley": "gantry",
    "gear_pair": "arm",
    "lead_screw": "gantry",
    "rope": "rope_pendulum",
}
# No shipped design has a lead screw: the shipped one takes the place of each of the gantry's belts.
SCREW = "tr8x8_generic"
SCREW_MOUNTS = {"pulley_bore": "drive_end", "belt_clamp": "nut"}
# Every higher-tier parameter's value where the shipped part gives none, in the type's own units.
VALUES = {"breaking_tension": "100 N", "diameter": "3 mm", "rolling_diameter": "20 mm"}
TRANSMISSIONS = {"stiffness": "2000 N*m/rad", "backlash": "0.01 rad", "damping_ratio": "0.05"}
LINEAR = {"stiffness": "20 N/um", "backlash": "0.1 mm", "damping_ratio": "0.05"}


def tiered_types() -> list[str]:
    registry = default_registry()
    kinds = [registry.component_type(name) for name in registry.type_names()]
    return sorted(kind.name for kind in kinds if kind.category not in SIGNAL_CATEGORIES and len(kind.tiers) > 1)


def shipped_entries() -> dict[str, PartEntry]:
    """Every catalog part as its file writes it, by name."""
    files = sorted(CATALOG_DIR.glob("*.yaml"))
    return {str(entry.name): entry for path in files for entry in load_catalog_file(path).parts}


def up_to(kind: ComponentType, tier: str) -> ComponentType:
    """The type as it was before its tiers above `tier` were added: neither the tiers nor their parameters."""
    names = [item.name for item in kind.tiers]
    kept = kind.tier_parameters(tier)
    parameters = [item for item in kind.parameters if item.name in kept]
    return kind.model_copy(update={"tiers": kind.tiers[: names.index(tier) + 1], "parameters": parameters})


def host(kind: ComponentType) -> tuple[Design, str]:
    """A design that uses the type, without overrides above its lowest tier, and the part it uses."""
    design = load_design(DESIGNS_ROOT / HOSTS[kind.name] / "design.yaml")
    if design.name == "gantry":
        design = filled_gantry()
    lowest = kind.tier_parameters(kind.tiers[0].name)
    components = []
    for component in design.components:
        if kind.name == "lead_screw" and component.type == "belt_pulley":
            mounts = [item.model_copy(update={"mount": SCREW_MOUNTS[item.mount]}) for item in component.mechanical]
            component = component.model_copy(update={"type": kind.name, "part": SCREW, "mechanical": mounts})
        if component.type == kind.name:
            kept = {name: value for name, value in component.overrides.items() if name in lowest}
            component = component.model_copy(update={"overrides": kept})
        components.append(component)
    users: list[Any] = [item for item in components if item.type == kind.name]
    if kind.name == "rope":
        users = list(design.ropes)
    if kind.name == "bearing":
        users = [bearing for joint in design.joints for bearing in joint.bearings]
    parts = [str(item.part) for item in users]
    assert len(parts) > 0, f"{HOSTS[kind.name]} has no {kind.name}"
    return design.model_copy(update={"components": components}), parts[0]


def built(design: Design, kind: ComponentType, entry: PartEntry) -> str:
    """The build's result as text, or its failures; of a bearing, what the check reads of the part."""
    part = CatalogPart.resolve(entry, kind, {})
    if kind.name == "bearing":
        return repr(BearingPart.from_values(str(part.name), part.values))
    shipped = default_registry()
    types = {name: shipped.component_type(name) for name in shipped.type_names()} | {kind.name: kind}
    parts = {name: shipped.part(name) for name in shipped.part_names()} | {entry.name: part}
    registry = Registry(types, shipped_entries() | {entry.name: entry}, parts)
    try:
        result = build(design, registry, shipped_materials())
    except BuildError as error:
        return "\n".join(error.failures)
    assert result.physics is not None
    data = result.model_dump(mode="json")
    for instance in data["wiring"]["instances"]:
        # Which of the type's parameters are lengths; one the part gives no value for reaches no run.
        lengths = instance["length_parameters"]
        instance["length_parameters"] = [name for name in lengths if name in instance["parameters"]]
    return json.dumps(data, sort_keys=True)


def lower_and_higher(kind: ComponentType) -> Iterator[tuple[str, str, Design, PartEntry, PartEntry]]:
    """For each pair of neighbouring tiers: their names, the host design, the part at the lower tier with that tier's
    values only, and the same part, still at the lower tier, with the higher tier's values as well."""
    design, part = host(kind)
    entry = shipped_entries()[part]
    for lower, higher in zip(kind.tiers, kind.tiers[1:], strict=False):
        kept = kind.tier_parameters(lower.name)
        defaults = VALUES | LINEAR
        if kind.name == "gear_pair":
            defaults = VALUES | TRANSMISSIONS
        own = {name: value for name, value in entry.values.items() if name in kept}
        stated = {name: entry.values.get(name, defaults[name]) for name in higher.parameters}
        plain = entry.model_copy(update={"tier": lower.name, "values": own, "placeholders": []})
        yield lower.name, higher.name, design, plain, plain.model_copy(update={"values": own | stated})


@pytest.mark.req("INV-006")
def test_every_tiered_type_outside_the_signal_layer_is_checked() -> None:
    assert set(tiered_types()) == set(HOSTS)


@pytest.mark.req("INV-006")
@pytest.mark.parametrize("name", sorted(HOSTS))
def test_a_tier_added_to_a_type_leaves_the_lower_tiers_build_as_it_was(name: str) -> None:
    """The type with and without its higher tier, the same part at the lower tier: the whole build result, the neutral
    model the engine takes included, is the same text. A rigid transmission has no engine form, and its build is
    refused for that reason either way."""
    kind = default_registry().component_type(name)
    for lower, higher, design, plain, _ in lower_and_higher(kind):
        alone = built(design, up_to(kind, lower), plain)
        assert alone == built(design, kind, plain), (lower, higher)
        assert ("sets no stiffness" in alone) == (lower == "rigid"), alone[:400]


@pytest.mark.req("INV-006")
@pytest.mark.xfail(
    strict=True,
    raises=AssertionError,
    reason="INV-006 holds outside the signal layer only for parts that give no higher tier's value (brief M7-V2): the "
    "builder and the bearing check read a part's values and never its tier, so a rope at tier `ideal` with a breaking "
    "tension snaps and a transmission at tier `rigid` is refused without a stiffness and compliant with one (the "
    "shipped belts, gear pair and lead screw are such)",
)
@pytest.mark.parametrize("name", sorted(HOSTS))
def test_a_part_at_its_lower_tier_builds_the_same_with_the_higher_tiers_values_present(name: str) -> None:
    """What `test_signal_tiers.py` asks of a signal-layer type: the part's selected tier, not the values beside it,
    decides what is modeled."""
    kind = default_registry().component_type(name)
    for lower, higher, design, plain, everything in lower_and_higher(kind):
        assert built(design, kind, plain) == built(design, kind, everything), (lower, higher)
