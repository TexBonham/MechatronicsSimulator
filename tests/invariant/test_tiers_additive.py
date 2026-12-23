"""INV-006: fidelity tiers are additive. The signal-layer types are `test_signal_tiers.py`'s (every tiered type of the
catalog stepped at its lower tier with and without the higher tier's values), and the engine's second-order tier leaves
the default tier's recordings at their stored digests (INV-022). Here: the types outside the signal layer, whose tier
acts through the build, by comparing the whole build result of a design that uses the part, and the bearing, which only
the integrity check reads, by what the check reads of the part."""

from __future__ import annotations

import json
from collections.abc import Iterator
from fractions import Fraction
from typing import Any

import pytest

from mechsim.builder import BuildError, build
from mechsim.builder.build import unused_value_lines
from mechsim.design.schema import Design, load_design, shipped_materials
from mechsim.integrity.plugin import BearingPart
from mechsim.library.plugin import SIGNAL_CATEGORIES, override_tier_problem
from mechsim.library.registry import Registry, default_registry
from mechsim.library.schema import CATALOG_DIR, CatalogPart, ComponentType, PartEntry, load_catalog_file
from mechsim.testing.core_driver import CoreDriver, core_builder
from mechsim.testing.driver import EndSpec, RunConfig
from mechsim.testing.runner import prepare
from mechsim.testing.schema import DESIGNS_ROOT, ROOT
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


CHOOSE = "; choose a part at tier"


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
    """The build's result as text, or its failures; of a bearing, what the check reads of the part. Left out: the tier
    a refusal says to choose, and the lines naming the values that are not used (the last tests hold both)."""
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
        return "\n".join(failure.split(CHOOSE)[0] for failure in error.failures)
    assert result.physics is not None
    data = result.model_dump(mode="json")
    unused = unused_value_lines(design, registry)
    data["notes"] = [note for note in data["notes"] if note not in unused]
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
@pytest.mark.parametrize("name", sorted(HOSTS))
def test_a_part_at_its_lower_tier_builds_the_same_with_the_higher_tiers_values_present(name: str) -> None:
    """What `test_signal_tiers.py` asks of a signal-layer type: the part's selected tier, not the values beside it,
    decides what is modeled."""
    kind = default_registry().component_type(name)
    for lower, higher, design, plain, everything in lower_and_higher(kind):
        assert built(design, kind, plain) == built(design, kind, everything), (lower, higher)


def _registry_with(entry: PartEntry) -> Registry:
    """The shipped catalog with `entry` in place of its part of that name."""
    shipped = default_registry()
    kinds = {name: shipped.component_type(name) for name in shipped.type_names()}
    parts = {name: shipped.part(name) for name in shipped.part_names()}
    parts[entry.name] = CatalogPart.resolve(entry, kinds[entry.type], {})
    return Registry(kinds, shipped_entries() | {entry.name: entry}, parts)


# Type -> the values its tiers add, lowest first, as the line of a part one tier below lists them.
UNUSED = {
    "bearing": ["rolling_diameter (tier 'rolling')"],
    "belt_pulley": ["backlash (tier 'compliant')", "damping_ratio (tier 'compliant')", "stiffness (tier 'compliant')"],
    "gear_pair": ["backlash (tier 'compliant')", "damping_ratio (tier 'compliant')", "stiffness (tier 'compliant')"],
    "lead_screw": ["backlash (tier 'compliant')", "damping_ratio (tier 'compliant')", "stiffness (tier 'compliant')"],
    "rope": ["breaking_tension (tier 'breaking')", "diameter (tier 'drag')"],
}


@pytest.mark.req("INV-006", "LIB-006")
@pytest.mark.parametrize("name", sorted(HOSTS))
def test_a_part_with_values_above_its_tier_gets_one_line_naming_them(name: str) -> None:
    """Each tier pair: one line for the part, none for it without the values; a build that is not refused carries the
    line in its notes once, however many of the design's items use the part."""
    kind = default_registry().component_type(name)
    pairs = list(lower_and_higher(kind))
    assert len(pairs) == len(UNUSED[name]) or name in ("belt_pulley", "gear_pair", "lead_screw")
    for place, (lower, _, design, plain, everything) in enumerate(pairs):
        listed = UNUSED[name]
        if name == "rope":
            listed = UNUSED[name][place : place + 1]
        assert unused_value_lines(design, _registry_with(plain)) == []
        registry = _registry_with(everything)
        (line,) = unused_value_lines(design, registry)
        head, _, values = line.partition(" are not used: ")
        assert head == f"part '{plain.name}' is at tier '{lower}'; its values above that tier"
        assert sorted(values.split(", ")) == listed
        if lower != "rigid":
            assert build(design, registry, shipped_materials()).notes.count(line) == 1


@pytest.mark.req("INV-006", "LIB-006")
def test_the_report_of_a_run_carries_the_line_once() -> None:
    *_, (_, _, _, plain, everything) = lower_and_higher(default_registry().component_type("rope"))
    prepared = prepare(ROOT / "test_cases" / "rope_pendulum" / "R1_period.yaml")
    said = []
    for entry in (plain, everything):
        registry = _registry_with(entry)
        driver = CoreDriver(registry=registry)
        driver.load(core_builder(prepared.design, registry=registry), prepared.case)
        driver.configure(RunConfig(Fraction(1000), None, Fraction(1000), 0, (), None))
        driver.set_initial_state(prepared.case.initial_state)
        driver.run(EndSpec(max_tick=3, at_tick=3))
        said.append([line for line in driver.recording().approximations if "above that tier are not used" in line])
    line = f"part '{plain.name}' is at tier 'breaking'; its values above that tier are not used: diameter (tier 'drag')"
    assert said == [[], [line]]


@pytest.mark.req("INV-006", "BLD-005")
@pytest.mark.parametrize("name", ["belt_pulley", "gear_pair", "lead_screw"])
def test_a_rigid_transmission_is_refused_by_name_with_the_tier_to_choose(name: str) -> None:
    """With and without a stiffness beside the tier, once per instance of the design."""
    kind = default_registry().component_type(name)
    ((_, _, design, plain, everything),) = lower_and_higher(kind)
    users = [str(item.name) for item in design.components if item.type == name and item.part == plain.name]
    assert len(users) > 0
    for entry in (plain, everything):
        with pytest.raises(BuildError) as refused:
            build(design, _registry_with(entry), shipped_materials())
        found = [failure for failure in refused.value.failures if "sets no stiffness" in failure]
        assert found == [
            f"transmission '{user}': part '{plain.name}' at tier 'rigid' sets no stiffness, which the engine needs; "
            "choose a part at tier 'compliant' (BLD-005)"
            for user in users
        ]


@pytest.mark.req("INV-006", "LIB-006")
def test_no_shipped_part_outside_the_signal_layer_gives_a_value_above_its_tier() -> None:
    registry = default_registry()
    above = {name: registry.part(name).unused for name in registry.part_names()}
    kinds = {name: registry.component_type(registry.part(name).type) for name in above}
    assert [name for name in above if above[name] and kinds[name].category not in SIGNAL_CATEGORIES] == []


@pytest.mark.req("INV-006", "LIB-016")
@pytest.mark.parametrize("name", sorted(HOSTS))
def test_an_override_above_the_tier_of_its_part_is_refused(name: str) -> None:
    """A design's or a case's override of a value the part's tier does not have would be recorded and not read."""
    kind = default_registry().component_type(name)
    for lower, higher in zip(kind.tiers, kind.tiers[1:], strict=False):
        for parameter in higher.parameters:
            problem = override_tier_problem(kind, "a_part", lower.name, parameter)
            assert problem is not None
            assert f"parameter '{parameter}' belongs to tier '{higher.name}' of type '{name}'" in problem
            assert override_tier_problem(kind, "a_part", higher.name, parameter) is None
        assert all(override_tier_problem(kind, "a_part", lower.name, item) is None for item in lower.parameters)
