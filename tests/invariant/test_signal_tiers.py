"""SIG-031, LIB-006, invariant 6: every tiered signal-layer type of the shipped catalog (enumerated, so a type added
later is covered or the harness test fails) is built through the wiring's own path (`_component`, its part's tier,
`tier_parameters`) in a design-free harness and stepped over a seeded input sequence. A lower-tier part gives
bit-identical outputs whether or not it also lists the higher tier's values; a higher tier either is one the
component does not evaluate (`unevaluated_tiers`, which also writes the run's approximation lines) and
gives the lower tier's outputs bit for bit, or changes them only by the effect its spec row states (`EFFECTS`).
LIB-016: an override of a parameter above the instance's tier is a validation error, in a case or a design."""

from __future__ import annotations

import json
import math
import random
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim import _core as core
from mechsim.builder.result import InstanceWiring
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import Registry, default_registry
from mechsim.library.schema import CatalogPart, ComponentType, FlagParameter
from mechsim.testing.core_driver import core_builder
from mechsim.testing.core_wiring import (
    STAGES,
    JointPlace,
    _component,
    component_parameters,
    tier_approximations,
    unevaluated_tiers,
)
from mechsim.testing.runner import RunnerError, prepare
from mechsim.testing.schema import ROOT

SEED = 20261209
TICKS = 400
POSITION = 0.5
DEBOUNCE = 0.005
DEBOUNCE_PERIODS = 5
NONLINEARITY = 0.5
G1 = ROOT / "test_cases" / "gantry" / "G1.yaml"


def _tiered(registry: Registry) -> list[ComponentType]:
    found = [registry.component_type(name) for name in registry.type_names()]
    return [kind for kind in found if kind.category in SIGNAL_CATEGORIES and len(kind.tiers) > 1]


def _synthetic(kind: ComponentType, name: str) -> float | bool:
    parameter = kind.parameter(name)
    if isinstance(parameter, FlagParameter):
        return not parameter.default
    if parameter.maximum is not None:
        return float(parameter.maximum)
    if parameter.default is not None:
        return float(parameter.default) + 1.0
    return 1.0


# ===== Harness =============================================================


def _levels(rng: random.Random) -> list[float]:
    # Alternating runs above and below the switch position, well clear of the hysteresis band, of lengths 1 to N - 1
    # (shorter than the debounce) or N + 1 to 3N (longer); never exactly N, where the flip and the return coincide.
    lengths = [*range(1, DEBOUNCE_PERIODS), *range(DEBOUNCE_PERIODS + 1, 3 * DEBOUNCE_PERIODS + 1)]
    levels: list[float] = []
    above = False
    while len(levels) < TICKS:
        offset = -0.01
        if above:
            offset = 0.01
        levels.extend([POSITION + offset] * rng.choice(lengths))
        above = not above
    return levels[:TICKS]


def _states(overload: float) -> list[Any]:
    rng = random.Random(SEED)
    states: list[Any] = []
    for x in _levels(rng):
        state = core.PhysicsOutputs()
        body = core.BodyState()
        body.position = [x, 0.0, 0.0]
        angle = rng.uniform(-math.pi, math.pi)
        body.orientation = [math.cos(angle / 2.0), 0.0, 0.0, math.sin(angle / 2.0)]
        state.bodies = [body]
        joint = core.JointForce()
        joint.generalized_force = [rng.uniform(-1.2 * overload, 1.2 * overload)]
        state.joints = [joint]
        transmission = core.TransmissionState()
        transmission.shaft_load_torque = rng.uniform(-0.5, 0.5)
        state.transmissions = [transmission]
        state.joint_positions = [rng.uniform(-0.1, 0.1)]
        states.append(state)
    return states


def _inputs(count: int) -> list[list[float]]:
    rng = random.Random(SEED + 1)
    return [[rng.choice((0.0, 1.0, 2.0, 24.0)) for _ in range(count)] for _ in range(TICKS)]


def _built(kind: ComponentType, part: CatalogPart, tier: str, values: dict[str, Any]) -> Any:
    chosen = part.model_copy(update={"name": "harness_part", "tier": tier, "values": values})
    registry = Registry({kind.name: kind}, {}, {chosen.name: chosen})
    rotor = float(values.get("rotor_inertia", 1e-5))
    inertia = SimpleNamespace(ixx=rotor, iyy=rotor, izz=rotor, ixy=0.0, ixz=0.0, iyz=0.0)
    model: Any = SimpleNamespace(
        transmissions=[SimpleNamespace(name="drive", shaft_joint="j")],
        bodies=[SimpleNamespace(name="rotor", joint=SimpleNamespace(axis=(0.0, 0.0, 1.0)), inertia=inertia)],
    )
    places = {"j": JointPlace(0, None, "prismatic", (1.0, 0.0, 0.0), 0.0, 0)}
    holding = float(values.get("holding_torque", 1.0))
    instance = InstanceWiring.model_construct(
        name="unit",
        type=kind.name,
        category=kind.category,
        part=chosen.name,
        parameters=values,
        emits=(),
        consumes=(),
        mounts=(SimpleNamespace(kind="shaft", joint="j"),),
        rails=(),
        core_type=kind.plugin.cpp,
        senses=SimpleNamespace(
            joint="j", payload=None, joint_reaction=None, body=None, position=POSITION, actuate_above=True
        ),
        torque_speed=((0.0, holding), (100.0, 0.5 * holding)),
        length_parameters=(),
    )
    return _component(instance, registry, (), lambda item: component_parameters(item, places, model))


def _run(component: Any, overload: float) -> list[Any]:
    component.start(core.ComponentClock(core.Rate(1000), core.Duration(1), SEED))
    rows: list[Any] = []
    for tick, (state, values) in enumerate(zip(_states(overload), _inputs(len(component.inputs())), strict=True)):
        component.begin_tick(core.SimTime(tick))
        out = tuple(core.signal_component_tick(component, state, values))
        drives = tuple((d.joint, d.rest, d.stiffness, d.damping, d.enabled) for d in component.joint_drives())
        rows.append((out, drives, tuple(component.take_notes())))
    return rows


def _debounced(lower: list[float], periods: int) -> list[float]:
    # SIG-010: a level held for at least N + 1 samples from sample i is shown from sample i + N; a shorter one is
    # suppressed. The runs of `_levels` are either shorter than N or longer, so this is the whole effect.
    shown = lower[0]
    expected: list[float] = []
    start = 0
    for k, level in enumerate(lower):
        if k > 0 and level != lower[k - 1]:
            start = k
        if level != shown and k - start >= periods:
            shown = level
        expected.append(shown)
    return expected


def _bounce(lower: list[Any], higher: list[Any], values: dict[str, Any]) -> None:
    levels = [row[0][0] for row in lower]
    assert [row[0][0] for row in higher] == _debounced(levels, DEBOUNCE_PERIODS)
    assert levels != _debounced(levels, DEBOUNCE_PERIODS)


def _nonlinear(lower: list[Any], higher: list[Any], values: dict[str, Any]) -> None:
    # Lower tier V_l = fl(SE r) (its term is 0 r r SE = 0); higher V_h = SE r + n r^2 SE. With r recovered as
    # V_l / SE, each of the at most eight roundings is a relative 2^-53, so V_h is n (V_l / SE)^2 SE + V_l within
    # 16 eps max(|V_l|, |V_h|).
    full_scale = float(values["sensitivity"]) * float(values["excitation_voltage"])
    differing = 0
    for low, high in zip(lower, higher, strict=True):
        v_l = low[0][0]
        v_h = high[0][0]
        ratio = v_l / full_scale
        predicted = v_l + (NONLINEARITY * ratio * ratio * full_scale)
        assert abs(v_h - predicted) <= 16.0 * 2.0**-52 * max(abs(v_l), abs(v_h)), (v_l, v_h)
        if v_h != v_l:
            differing += 1
    assert differing > TICKS // 2


EFFECTS: dict[tuple[str, str], tuple[dict[str, float], Callable[[list[Any], list[Any], dict[str, Any]], None]]] = {
    ("limit_switch", "bounce"): ({"debounce_time": DEBOUNCE}, _bounce),
    ("rotary_limit_switch", "bounce"): ({"debounce_time": DEBOUNCE}, _bounce),
    ("load_cell", "nonlinear"): ({"nonlinearity": NONLINEARITY}, _nonlinear),
}


def _part(registry: Registry, kind: ComponentType) -> CatalogPart:
    names = sorted(name for name in registry.part_names() if registry.part(name).type == kind.name)
    assert len(names) > 0, f"type {kind.name}: no shipped part"
    return registry.part(names[0])


# ===== Tests ===============================================================


@pytest.mark.req("SIG-031", "LIB-006", "INV-006")
def test_every_higher_tier_of_a_tiered_signal_type_is_either_unevaluated_or_has_its_effect_stated() -> None:
    registry = default_registry()
    tiered = _tiered(registry)
    assert len(tiered) > 0
    assert set(SIGNAL_CATEGORIES) == set(STAGES)
    for kind in tiered:
        for tier in kind.tiers[1:]:
            unevaluated = tier.name in unevaluated_tiers(kind)
            assert unevaluated != ((kind.name, tier.name) in EFFECTS), (kind.name, tier.name)
    assert {kind.name: unevaluated_tiers(kind) for kind in tiered if len(unevaluated_tiers(kind)) > 0} == {
        "power_supply": ("resistive",),
        "step_dir_driver": ("timing",),
        "stepper_behavioral": ("electrical",),
    }


@pytest.mark.req("SIG-031", "LIB-006", "INV-006")
def test_a_lower_tier_steps_bit_identically_with_higher_tier_values_present_and_a_higher_tier_adds_its_effect() -> None:
    registry = default_registry()
    for kind in _tiered(registry):
        part = _part(registry, kind)
        lowest = kind.tiers[0].name
        own = {name: value for name, value in part.values.items() if name in kind.tier_parameters(lowest)}
        overload = float(own.get("overload_limit", 100.0))
        lower = _run(_built(kind, part, lowest, own), overload)
        for tier in kind.tiers[1:]:
            stated: dict[str, float] = {}
            check = None
            if (kind.name, tier.name) in EFFECTS:
                stated, check = EFFECTS[(kind.name, tier.name)]
            everything = dict(part.values)
            for name in tier.parameters:
                if name in stated:
                    everything[name] = stated[name]
                elif name not in everything:
                    everything[name] = _synthetic(kind, name)
            assert _run(_built(kind, part, lowest, everything), overload) == lower, (kind.name, tier.name)
            higher = _run(_built(kind, part, tier.name, everything), overload)
            if check is None:
                assert higher == lower, (kind.name, tier.name)
                continue
            check(lower, higher, everything)


@pytest.mark.req("SIG-031")
def test_an_instance_at_an_unevaluated_tier_gets_one_approximation_line() -> None:
    shipped = default_registry()
    build = core_builder(prepare(G1).design)
    assert tier_approximations(build, shipped) == []
    supply = next(item for item in build.wiring.instances if item.type == "power_supply")
    driver = next(item for item in build.wiring.instances if item.type == "step_dir_driver")
    parts = {name: shipped.part(name) for name in shipped.part_names()}
    parts[supply.part] = parts[supply.part].model_copy(update={"tier": "resistive"})
    parts[driver.part] = parts[driver.part].model_copy(update={"tier": "timing"})
    types = {name: shipped.component_type(name) for name in shipped.type_names()}
    lines = tier_approximations(build, Registry(types, {}, parts))
    supplies = [item.name for item in build.wiring.instances if item.part == supply.part]
    drivers = [item.name for item in build.wiring.instances if item.part == driver.part]
    expected = [
        *(f"{name}: tier resistive of power_supply is not evaluated; results are tier ideal's" for name in supplies),
        *(
            f"{name}: tier timing of step_dir_driver is not evaluated; results are tier behavioral's"
            for name in drivers
        ),
    ]
    assert sorted(lines) == sorted(expected)
    assert len(lines) == len(supplies) + len(drivers)


@pytest.mark.req("LIB-016", "SIG-031")
def test_a_set_override_of_a_parameter_above_the_instance_s_tier_is_a_validation_error() -> None:
    with pytest.raises(RunnerError) as raised:
        prepare(G1, {"instance:x_min_switch.debounce_time": "5 ms"})
    text = str(raised.value)
    assert "instance:x_min_switch.debounce_time: instance 'x_min_switch'" in text
    assert "parameter 'debounce_time' belongs to tier 'bounce' of type 'limit_switch'" in text
    assert "above the instance's tier 'ideal'" in text
    prepare(G1, {"instance:x_min_switch.resolution": "0.2 mm"})
    prepare(G1, {"instance:load_cell.resolution": "0.01 N"})


@pytest.mark.req("LIB-016", "SIG-031")
def test_a_design_override_of_a_parameter_above_the_instance_s_tier_is_a_validation_error(tmp_path: Path) -> None:
    data = YAML(typ="safe").load((ROOT / "designs" / "gantry" / "design.yaml").read_text(encoding="utf-8"))
    for component in data["components"]:
        if component["name"] == "load_cell":
            component["overrides"] = {"nonlinearity": "0.1"}
    design = tmp_path / "designs" / "gantry" / "design.yaml"
    design.parent.mkdir(parents=True)
    design.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(RunnerError) as raised:
        prepare(G1, designs_root=tmp_path / "designs")
    text = str(raised.value)
    assert "overrides.nonlinearity: parameter 'nonlinearity' belongs to tier 'nonlinear' of type 'load_cell'" in text
    assert "above the instance's tier 'ideal'" in text
