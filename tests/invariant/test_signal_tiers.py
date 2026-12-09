"""SIG-031, invariant 6: a signal-layer component at its lower fidelity tier is built from exactly the same values
whether or not the higher tier's parameters are present in its catalog entry, and selecting the higher tier changes
only that tier's own parameters. The types are enumerated from the shipped catalog, so a tiered type added later is
covered without an edit; its instance comes from the shipped gantry, the design that wires every signal type."""

from __future__ import annotations

from typing import Any

import pytest

from mechsim import _core as core
from mechsim.builder.result import InstanceWiring
from mechsim.library.registry import Registry, default_registry
from mechsim.library.schema import CatalogPart, ComponentType, FlagParameter, PartEntry
from mechsim.testing.core_driver import core_builder
from mechsim.testing.core_wiring import STAGES, _component, component_parameters, joint_places, tier_parameters
from mechsim.testing.runner import prepare
from mechsim.testing.schema import ROOT

G1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
# Tiers a type accepts in data and does not evaluate (sig.md note "Tiers accepted, not evaluated"): selecting them
# changes nothing, which keeps the lower tier's results by construction.
NOT_EVALUATED = {
    "power_supply": "resistive",
    "step_dir_driver": "timing",
    "stepper_behavioral": "electrical",
}


def _tiered(registry: Registry) -> list[ComponentType]:
    return [
        registry.component_type(name)
        for name in registry.type_names()
        if registry.component_type(name).category in STAGES and len(registry.component_type(name).tiers) > 1
    ]


def _plain(value: Any) -> Any:
    if hasattr(value, "axis"):
        return (str(value.kind), value.body, value.reference, tuple(value.axis))
    if isinstance(value, list | tuple):
        return tuple(_plain(item) for item in value)
    return value


def _synthetic(kind: ComponentType, name: str) -> float | bool:
    parameter = kind.parameter(name)
    if isinstance(parameter, FlagParameter):
        return not parameter.default
    if parameter.maximum is not None:
        return float(parameter.maximum)
    if parameter.default is not None:
        return float(parameter.default) + 1.0
    return 1.0


@pytest.fixture(scope="module")
def gantry() -> tuple[Any, Any, Any]:
    build = core_builder(prepare(G1).design)
    model = build.physics
    places, _ = joint_places(model)
    return build, model, places


@pytest.mark.req("SIG-031", "LIB-006")
def test_the_shipped_tiered_signal_types_are_known() -> None:
    names = sorted(kind.name for kind in _tiered(default_registry()))
    assert names == ["limit_switch", "load_cell", "power_supply", "step_dir_driver", "stepper_behavioral"]


@pytest.mark.req("SIG-031", "LIB-006")
def test_a_lower_tier_is_untouched_by_higher_tier_values_and_a_higher_tier_adds_only_its_own(
    gantry: tuple[Any, Any, Any],
) -> None:
    build, model, places = gantry
    registry = default_registry()
    for kind in _tiered(registry):
        instances = [item for item in build.wiring.instances if item.type == kind.name]
        assert len(instances) > 0, f"type {kind.name}: no shipped instance to build it from"
        instance = instances[0]
        lowest = kind.tiers[0].name
        base = tier_parameters(kind, lowest, instance.parameters)
        everything = dict(base)
        for tier in kind.tiers[1:]:
            for name in tier.parameters:
                everything[name] = _synthetic(kind, name)

        def built(
            tier: str, values: dict[str, Any], item: InstanceWiring = instance, owner: ComponentType = kind
        ) -> dict[str, Any]:
            chosen = item.model_copy(update={"parameters": tier_parameters(owner, tier, values)})
            made = component_parameters(chosen, places, model)
            return {key: _plain(value) for key, value in made.items()}

        lower = built(lowest, base)
        assert built(lowest, everything) == lower, kind.name
        for tier in kind.tiers[1:]:
            higher = built(tier.name, everything)
            changed = {key for key in set(lower) | set(higher) if lower.get(key) != higher.get(key)}
            if NOT_EVALUATED.get(kind.name) == tier.name:
                assert changed == set(), kind.name
                continue
            assert changed == set(tier.parameters), (kind.name, tier.name, changed)


@pytest.mark.req("SIG-031")
def test_the_wiring_builds_a_lower_tier_part_from_its_tier_only() -> None:
    # A limit switch part at tier `ideal` that also lists the bounce tier's debounce_time: the component is built
    # without it, so its ideal-tier output is the undebounced one.
    shipped = default_registry()
    kind = shipped.component_type("limit_switch")
    entry = PartEntry.model_validate(
        {
            "name": "switch_with_bounce_listed",
            "type": "limit_switch",
            "tier": "ideal",
            "values": {
                "mass": "2 g",
                "resolution": "0.1 mm",
                "sample_rate": "1 kHz",
                "max_voltage": "30 V",
                "max_current": "0.1 A",
                "debounce_time": "5 ms",
            },
        }
    )
    part = CatalogPart.resolve(entry, kind)
    assert part.values["debounce_time"] == pytest.approx(0.005)
    registry = Registry({"limit_switch": kind}, {entry.name: entry}, {entry.name: part})
    instance = InstanceWiring(
        name="s",
        type="limit_switch",
        category="sensor",
        part=entry.name,
        parameters=part.values,
        emits=("s.out",),
        consumes=(),
        mounts=(),
        rails=(),
        core_type="limit_switch",
    )
    seen: list[dict[str, Any]] = []

    def parameters(item: InstanceWiring) -> dict[str, Any]:
        seen.append(dict(item.parameters))
        return {"coordinate": core.JointCoordinate(core.CoordinateKind.linear, 0), "position": 0.5}

    _component(instance, registry, (), parameters)
    assert "debounce_time" not in seen[0]
    assert set(seen[0]) == set(kind.tier_parameters("ideal"))
