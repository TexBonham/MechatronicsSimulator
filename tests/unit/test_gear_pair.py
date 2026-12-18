"""The gear pair transmission and the rotary limit switch, unit tier (LIB-040, LIB-041, BLD-045, BLD-041, BLD-035,
DES-043; briefs M5-G1, M5-G1b, round 8 ruling 1). Fixtures: `tests/reference/gear_support.py`: a shaft (axial
inertia SHAFT_IZZ) geared to a link of mass m whose centre of mass is c from its joint, centroidal inertia LINK_IC
about the joint axis, so the link's inertia about its joint is I_o = LINK_IC + m c^2 (parallel axes)."""

from __future__ import annotations

import math
from fractions import Fraction
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError

from mechsim.builder import BuildError
from mechsim.builder.physics import transmission_damping
from mechsim.builder.run_damping import run_damping_lines, stated_ratios
from mechsim.design.schema import AngleValue, Design, shipped_materials
from mechsim.library.registry import RegistryError, default_registry
from mechsim.library.schema import QuantityParameter, check_bounds, dimensions_equal, load_catalog_file
from mechsim.physics.driven import driven_inertia
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import GearPair, PhysicsModel
from mechsim.testing import core_wiring
from tests.reference.gear_support import (
    GEAR_PART,
    LINK_IC,
    RATE,
    SHAFT_IZZ,
    brake,
    built,
    controlled,
    geared_design,
    model_of,
    rotary_switch,
)

CATALOG = Path(__file__).resolve().parents[2] / "mechsim" / "library" / "catalog"
MASS = 0.5
ARM = 0.2
STIFFNESS = 2000.0
TORQUE = "[mass] * [length] ** 2 / [time] ** 2"


def _link_inertia(mass: float = MASS, arm: float = ARM) -> float:
    return LINK_IC + mass * arm * arm


def _gear(model: PhysicsModel) -> GearPair:
    transmission = model.transmissions[0]
    assert isinstance(transmission, GearPair)
    return transmission


def _quantity(name: str, type_name: str = "gear_pair") -> QuantityParameter:
    parameter = default_registry().component_type(type_name).parameter(name)
    assert isinstance(parameter, QuantityParameter)
    return parameter


def _validate(data: dict[str, Any]) -> None:
    built(data)


@pytest.mark.req("LIB-040")
def test_gear_pair_catalog_type_and_part() -> None:
    registry = default_registry()
    kind = registry.component_type("gear_pair")
    assert kind.category == "transmission"
    assert kind.plugin.cpp == "gear_pair"
    assert {(mount.name, mount.kind) for mount in kind.mechanical.mounts} == {("input", "shaft"), ("output", "clamp")}
    ratio = _quantity("ratio")
    assert dimensions_equal(ratio.dimension, "dimensionless")
    assert (ratio.minimum, ratio.maximum, ratio.nonzero) == (-1000.0, 1000.0, True)
    assert dimensions_equal(_quantity("stiffness").dimension, TORQUE)
    assert dimensions_equal(_quantity("backlash").dimension, "dimensionless")
    assert _quantity("backlash").default == 0.0
    assert _quantity("damping_ratio").default == 0.0
    assert _quantity("slip").default == 0.0
    assert (_quantity("efficiency").minimum, _quantity("efficiency").maximum) == (0.01, 1.0)
    assert kind.parameter("self_locking").default is False
    assert not any("rated" in parameter.name for parameter in kind.parameters)
    part = registry.resolve_part(GEAR_PART)
    expected = {
        "ratio": 20.0,
        "efficiency": 0.90,
        "stiffness": 2000.0,
        "backlash": 0.0,
        "damping_ratio": 0.0,
        "self_locking": False,
        "slip": 0.0,
    }
    assert {name: part.values[name] for name in expected} == expected
    placeholders = set(registry.part(GEAR_PART).placeholders)
    assert {"ratio", "efficiency", "stiffness", "backlash", "damping_ratio"} <= placeholders


@pytest.mark.req("LIB-040")
def test_a_nonzero_parameter_refuses_zero_as_default_part_value_and_override(tmp_path: Path) -> None:
    ratio = _quantity("ratio")
    with pytest.raises(ValueError, match=r"'ratio' value 0\.0 must be nonzero"):
        check_bounds(ratio, 0.0)
    check_bounds(ratio, -20.0)
    check_bounds(ratio, 1e-6)
    check_bounds(_quantity("backlash"), 0.0)
    assert QuantityParameter(name="plain", dimension="dimensionless").nonzero is False
    with pytest.raises(RegistryError, match="must be nonzero"):
        default_registry().resolve_part(GEAR_PART, {"ratio": "0"})
    assert default_registry().resolve_part(GEAR_PART, {"ratio": "-20"}).values["ratio"] == -20.0
    text = (CATALOG / "gear_pair.yaml").read_text(encoding="utf-8")
    zero_part = tmp_path / "zero_part.yaml"
    zero_part.write_text(text.replace('ratio: "20"', 'ratio: "0"'), encoding="utf-8")
    with pytest.raises((ValidationError, ValueError), match="must be nonzero"):
        load_catalog_file(zero_part)
    zero_default = tmp_path / "zero_default.yaml"
    zero_default.write_text(
        text.replace('maximum: "1000"\n', 'maximum: "1000"\n        default: "0"\n'), encoding="utf-8"
    )
    with pytest.raises((ValidationError, ValueError), match="must be nonzero"):
        load_catalog_file(zero_default)


@pytest.mark.req("LIB-041")
def test_rotary_limit_switch_catalog_type() -> None:
    registry = default_registry()
    rotary = registry.component_type("rotary_limit_switch")
    linear = registry.component_type("limit_switch")
    assert rotary.category == "sensor"
    assert (rotary.plugin.cpp, rotary.plugin.python) == ("limit_switch", "mechsim.library.slow_path:LimitSwitch")
    assert (linear.plugin.cpp, linear.plugin.python) == (rotary.plugin.cpp, rotary.plugin.python)
    for name in ("resolution", "noise"):
        assert dimensions_equal(_quantity(name, "rotary_limit_switch").dimension, "dimensionless")
        assert dimensions_equal(_quantity(name, "limit_switch").dimension, "[length]")
    assert {parameter.name for parameter in rotary.parameters} == {parameter.name for parameter in linear.parameters}
    part = registry.resolve_part("rotary_microswitch_generic")
    assert part.values["resolution"] == pytest.approx(0.1 * math.pi / 180.0, rel=1e-12)
    assert part.values["noise"] == 0.0


@pytest.mark.req("BLD-045")
def test_gear_pair_builds_the_neutral_gear_and_its_oracles() -> None:
    gear = _gear(model_of(geared_design(MASS, ARM, True)))
    assert (gear.shaft_joint, gear.driven_joint) == ("shaft_spin", "swing")
    assert (gear.ratio, gear.stiffness, gear.backlash, gear.efficiency, gear.slip, gear.damping) == (
        20.0,
        2000.0,
        0.0,
        0.9,
        0.0,
        0.0,
    )
    reversed_gear = _gear(model_of(geared_design(MASS, ARM, True, gear={"ratio": "-20", "backlash": "0.5 deg"})))
    assert reversed_gear.ratio == -20.0
    assert reversed_gear.backlash == pytest.approx(0.5 * math.pi / 180.0, rel=1e-12)
    stiffer = _gear(model_of(geared_design(MASS, ARM, True, gear={"stiffness": "3 kN*m/rad", "slip": "0.01"})))
    assert (stiffer.stiffness, stiffer.slip) == (3000.0, 0.01)


@pytest.mark.req("BLD-045")
def test_a_gear_driving_a_prismatic_joint_is_refused() -> None:
    data = geared_design(MASS, ARM, True, link_joint="prismatic", link_axis=(1.0, 0.0, 0.0))
    with pytest.raises(BuildError, match="transmission 'gear': driven joint 'swing' must be revolute, is prismatic"):
        built(data)


@pytest.mark.req("BLD-045")
def test_a_self_locking_gear_is_refused_naming_the_instance() -> None:
    with pytest.raises(BuildError, match="transmission 'gear': part 'gear_pair_generic_20to1' is self-locking"):
        built(geared_design(MASS, ARM, True, gear={"self_locking": True}))  # type: ignore[dict-item]


@pytest.mark.req("BLD-041")
@pytest.mark.parametrize("hanging", [True, False])
@pytest.mark.parametrize("ratio", ["20", "-20"])
def test_gear_damping_is_two_zeta_root_k_i(hanging: bool, ratio: str) -> None:
    # BLD-041: I theta'' + D theta' + k theta = 0 on the held shaft, so D = 2 zeta sqrt(k I) with I = I_c + m c^2 the
    # link's inertia about its joint; the gear's sign does not enter.
    zeta = 0.1
    gear = _gear(model_of(geared_design(MASS, ARM, hanging, gear={"damping_ratio": f"{zeta}", "ratio": ratio})))
    expected = 2.0 * zeta * math.sqrt(STIFFNESS * _link_inertia())
    print(f"D {gear.damping} N m s/rad, closed form {expected}")
    assert gear.damping == pytest.approx(expected, rel=1e-12)
    assert transmission_damping(zeta, STIFFNESS, _link_inertia()) == pytest.approx(expected, rel=1e-15)


def _with_body(model: PhysicsModel, body: dict[str, Any]) -> PhysicsModel:
    data = model.model_dump(mode="json")
    data["bodies"].append({**body, "material": data["bodies"][-1]["material"]})
    return PhysicsModel.model_validate(data)


def _with_member(model: PhysicsModel, root: str, segments: int, section: dict[str, str]) -> PhysicsModel:
    data = model.model_dump(mode="json")
    data["lumped_members"] = [
        {
            "name": "arm_beam",
            "parent": "link",
            "position": ["0 m", "0 m", "0 m"],
            "section": section,
            "root": root,
            "end": "free",
            "segments": segments,
        }
    ]
    return PhysicsModel.model_validate(data)


@pytest.mark.req("BLD-041")
def test_driven_inertia_closed_forms() -> None:
    declared = model_of(geared_design(MASS, ARM, True))
    assert driven_inertia(declared, "link") == pytest.approx(_link_inertia(), rel=1e-12)

    # A box link with no declared mass properties: m = rho V, I_zz = m (a^2 + b^2) / 12 about its centre, plus m c^2.
    data = geared_design(MASS, ARM, True)
    del data["bodies"][1]["mass_properties"]
    size = 0.02
    density = float(shipped_materials()["aluminium_6063_t5_extrusion"].density.typ)
    box_mass = density * size**3
    expected_box = box_mass * (size * size + size * size) / 12.0 + box_mass * ARM * ARM
    print(f"box link: I {driven_inertia(model_of(data), 'link')} kg m^2, closed form {expected_box}")
    assert driven_inertia(model_of(data), "link") == pytest.approx(expected_box, rel=1e-9)

    # Two bodies: a point-like tip (mass m2, centroidal I2 about z) welded 0.3 m below the link's joint and 0.1 m
    # along x adds I2 + m2 (0.3^2 + 0.1^2); the shaft, outside the subtree, adds nothing.
    tip_mass, tip_izz = 0.25, 3e-4
    tip = {
        "name": "tip",
        "parent": "link",
        "mass": f"{tip_mass} kg",
        "com": ["0 m", "0 m", "0 m"],
        "inertia": {"ixx": f"{tip_izz} kg*m**2", "iyy": f"{tip_izz} kg*m**2", "izz": f"{tip_izz} kg*m**2"},
        "joint": {"name": "weld", "type": "fixed", "position": ["0.1 m", "-0.3 m", "0 m"]},
    }
    two = _with_body(declared, tip)
    expected_two = _link_inertia() + tip_izz + tip_mass * (0.3**2 + 0.1**2)
    assert driven_inertia(two, "link") == pytest.approx(expected_two, rel=1e-12)

    # A lumped member chain along the link's x from the joint axis, a uniform bar about its end: m L^2 / 3 with
    # m = rho A L on a pinned root; on a clamped root the engine masses the span [l / 2, L] (l = L / n), so
    # m' = rho A (L - l / 2) and I = m' / 3 ((l / 2)^2 + (l / 2) L + L^2) (a uniform line from r0 to r1:
    # m (r0^2 + r0 r1 + r1^2) / 3). The section's polar term is about the bar's own axis x, normal to z: 0.
    length, area, rho, segments = 0.4, 1e-4, 2700.0, 8
    section = {
        "elastic_modulus": "69 GPa",
        "second_moment_of_area": "1e-9 m**4",
        "density": f"{rho} kg/m**3",
        "area": f"{area} m**2",
        "length": f"{length} m",
    }
    bar = rho * area * length
    pinned = _with_member(declared, "pinned", segments, section)
    assert driven_inertia(pinned, "link") == pytest.approx(_link_inertia() + bar * length**2 / 3.0, rel=1e-12)
    segment = length / segments
    clamped_mass = rho * area * (length - segment / 2.0)
    clamped_bar = clamped_mass / 3.0 * ((segment / 2.0) ** 2 + (segment / 2.0) * length + length**2)
    clamped = _with_member(declared, "clamped", segments, section)
    assert driven_inertia(clamped, "link") == pytest.approx(_link_inertia() + clamped_bar, rel=1e-12)


def _reader(orientation: tuple[float, float, float, float], axis: tuple[float, float, float], q: float) -> float:
    """The angular reader's value (SIG-030's operation order) for the child turned q about the joint-frame axis
    within a joint placed at `orientation`: relative = o t(q) in the parent frame, read about a' = R(o) a."""
    w, x, y, z = orientation
    s, c = math.sin(q / 2.0), math.cos(q / 2.0)
    tw, tx, ty, tz = c, s * axis[0], s * axis[1], s * axis[2]
    rw = w * tw - x * tx - y * ty - z * tz
    rx = w * tx + x * tw + y * tz - z * ty
    ry = w * ty - x * tz + y * tw + z * tx
    rz = w * tz + x * ty - y * tx + z * tw
    tx2 = 2.0 * (y * axis[2] - z * axis[1])
    ty2 = 2.0 * (z * axis[0] - x * axis[2])
    tz2 = 2.0 * (x * axis[1] - y * axis[0])
    a = (
        axis[0] + w * tx2 + (y * tz2 - z * ty2),
        axis[1] + w * ty2 + (z * tx2 - x * tz2),
        axis[2] + w * tz2 + (x * ty2 - y * tx2),
    )
    angle = 2.0 * math.atan2(rx * a[0] + ry * a[1] + rz * a[2], rw)
    return math.fmod(angle + math.pi, 2.0 * math.pi) - math.pi


def _turn(angle: float, axis: tuple[float, float, float]) -> tuple[float, float, float, float]:
    s = math.sin(angle / 2.0)
    return (math.cos(angle / 2.0), s * axis[0], s * axis[1], s * axis[2])


def _wrap(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


@pytest.mark.req("BLD-035")
def test_revolute_offset_is_the_placement_twist_about_the_axis() -> None:
    z = (0.0, 0.0, 1.0)
    assert core_wiring.revolute_offset((1.0, 0.0, 0.0, 0.0), z) == 0.0
    for beta in (0.7, -2.5, 3.0):
        assert core_wiring.revolute_offset(_turn(beta, z), z) == pytest.approx(beta, abs=1e-12)
    assert core_wiring.revolute_offset(_turn(3.5, z), z) == pytest.approx(3.5 - 2.0 * math.pi, abs=1e-12)
    # A tilt about x then a twist about z: the reader's own formula at several q gives q + phi, wrapped.
    tilt = _turn(0.4, (1.0, 0.0, 0.0))
    twist = _turn(0.9, z)
    w1, x1, y1, z1 = tilt
    w2, x2, y2, z2 = twist
    placed = (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )
    phi = core_wiring.revolute_offset(placed, z)
    assert phi is not None
    for q in (-2.0, 0.0, 0.3, 1.3):
        assert _wrap(_reader(placed, z, q) - (q + phi)) == pytest.approx(0.0, abs=1e-12)
    assert core_wiring.revolute_offset((0.0, 1.0, 0.0, 0.0), z) is None
    assert core_wiring.revolute_offset((0.0, 0.6, 0.8, 0.0), z) is None
    assert core_wiring.revolute_offset((0.0, 0.0, 0.0, 1.0), z) == pytest.approx(math.pi, abs=1e-12)


def _switch_design(position: str, placement: list[float] | None = None) -> dict[str, Any]:
    data = geared_design(MASS, ARM, True, geared=False, components=[rotary_switch(position, False)])
    if placement is not None:
        data["joints"][1]["placement"]["orientation"] = placement
    return controlled(data)


@pytest.mark.req("BLD-035")
def test_a_switch_on_a_joint_placed_a_half_turn_about_a_normal_is_wired_to_read_the_joint() -> None:
    """Since brief M5-E17b the reader reads a half-turn placement's joint coordinate (SIG-030), so the wiring no longer
    refuses it (BLD-035): the placement has no twist offset and the signal layer builds."""
    result = built(_switch_design("-1.5 rad", [0.0, 1.0, 0.0, 0.0]))
    model = result.physics
    assert model is not None
    places, _ = core_wiring.joint_places(model)
    assert places["swing"].offset is None
    core_wiring.signal_layer(result, model, Fraction(RATE), 0, [], Fraction(RATE))


@pytest.mark.req("BLD-035")
def test_a_rotary_switch_position_carries_the_placement_twist() -> None:
    beta = 0.3
    twisted = built(_switch_design("-1.5 rad", list(_turn(beta, (0.0, 0.0, 1.0)))))
    model = twisted.physics
    assert model is not None
    places, _ = core_wiring.joint_places(model)
    instance = next(item for item in twisted.wiring.instances if item.name == "switch")
    params = core_wiring.component_parameters(instance, places, model)
    assert params["position"] == pytest.approx(-1.5 + beta, abs=1e-12)
    assert params["actuate_above"] is False


@pytest.mark.req("BLD-035")
@pytest.mark.parametrize("ratio", [20.0, -20.0])
def test_a_brake_through_a_gear_reflects_the_link_inertia(ratio: float) -> None:
    # A0 = 1 / (J + I / N^2): the link turns 1 / N rad per shaft radian, so its kinetic energy I (omega / N)^2 / 2
    # reflects as I / N^2 on the shaft; J is the shaft's axial inertia (no rotor here).
    result = built(controlled(geared_design(MASS, ARM, False, gear={"ratio": f"{ratio}"}, components=[brake(0.05)])))
    model = result.physics
    assert model is not None
    places, _ = core_wiring.joint_places(model)
    instance = next(item for item in result.wiring.instances if item.name == "brake")
    params = core_wiring.brake_parameters(instance, places, model)
    expected = 1.0 / (SHAFT_IZZ + _link_inertia() / (ratio * ratio))
    print(f"A0 {params['inverse_inertia']} 1/(kg m^2), closed form {expected}")
    assert params["inverse_inertia"] == pytest.approx(expected, rel=1e-12)
    assert params["brake_torque"] == pytest.approx(0.05, rel=1e-12)
    assert core_wiring.driven_per_shaft_radian(model.transmissions[0]) == 1.0 / ratio


def _expect_refused(data: dict[str, Any], *fragments: str) -> None:
    with pytest.raises(ValidationError) as caught:
        _validate(data)
    text = str(caught.value)
    for fragment in fragments:
        assert fragment in text


@pytest.mark.req("DES-043")
def test_a_switch_position_follows_its_joint() -> None:
    angle_design = controlled(
        geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("-1.5 rad", False)])
    )
    switch = next(item for item in built(angle_design).design.components if item.name == "switch")
    assert switch.senses is not None
    assert isinstance(switch.senses.position, AngleValue)
    assert switch.senses.position == -1.5
    degrees = controlled(geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("-60 deg", False)]))
    switch = next(item for item in built(degrees).design.components if item.name == "switch")
    assert switch.senses is not None
    assert switch.senses.position == pytest.approx(-math.pi / 3.0, rel=1e-12)

    _expect_refused(
        controlled(geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("-1.5 m", False)])),
        "limit switch 'switch' on revolute joint 'swing' takes an angle as its position, got a length",
    )
    _expect_refused(
        controlled(geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("-1.5", False)])),
        "has no unit",
    )
    _expect_refused(
        controlled(geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("-1.5 kg", False)])),
        "a position is a length or an angle",
    )
    linear_on_revolute = rotary_switch("-1.5 rad", False)
    linear_on_revolute.update({"type": "limit_switch", "part": "microswitch_generic", "overrides": {}})
    _expect_refused(
        controlled(geared_design(MASS, ARM, True, geared=False, components=[linear_on_revolute])),
        "limit switch 'switch' on revolute joint 'swing': type 'limit_switch' reads a length (its resolution), the "
        "joint an angle",
    )
    prismatic = {"link_joint": "prismatic", "link_axis": (1.0, 0.0, 0.0), "geared": False}
    linear_switch = rotary_switch("-1.5 rad", False)
    linear_switch.update({"type": "limit_switch", "part": "microswitch_generic", "overrides": {}})
    _expect_refused(
        controlled(geared_design(MASS, ARM, True, components=[linear_switch], **prismatic)),  # type: ignore[arg-type]
        "limit switch 'switch' on prismatic joint 'swing' takes a length as its position, got an angle",
    )
    _expect_refused(
        controlled(geared_design(MASS, ARM, True, components=[rotary_switch("0.1 m", False)], **prismatic)),  # type: ignore[arg-type]
        "limit switch 'switch' on prismatic joint 'swing': type 'rotary_limit_switch' reads an angle (its "
        "resolution), the joint a length",
    )
    linear_switch.update({"senses": {"joint": "swing", "position": "-0.1 m", "actuate_above": False}})
    _validate(controlled(geared_design(MASS, ARM, True, components=[linear_switch], **prismatic)))  # type: ignore[arg-type]
    fixed = controlled(geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("-1.5 rad", False)]))
    fixed["joints"][1] = {
        "name": "swing",
        "type": "fixed",
        "parent": "world",
        "child": "link",
        "placement": {"position": ["0 m", "0 m", "0 m"]},
    }
    _expect_refused(fixed, "limit switch 'switch' on fixed joint 'swing': a switch reads a prismatic or revolute joint")


@pytest.mark.req("DES-043")
def test_an_open_switch_position_takes_a_length_or_an_angle() -> None:
    def opened(dimension: str) -> dict[str, Any]:
        data = controlled(
            geared_design(MASS, ARM, True, geared=False, components=[rotary_switch("${switch_at}", False)])
        )
        data["status"] = "draft"
        data["open_parameters"] = [
            {"name": "switch_at", "dimension": dimension, "owed_by": "test", "note": "switch position"}
        ]
        return data

    registry = default_registry()
    for dimension in ("dimensionless", "[length]"):
        Design.model_validate(opened(dimension), context={"registry": registry})
    with pytest.raises(ValidationError, match=r"open parameter 'switch_at' has dimension \[mass\], expected"):
        Design.model_validate(opened("[mass]"), context={"registry": registry})


@pytest.mark.req("BLD-041")
def test_the_run_damping_line_names_the_gear_inertia() -> None:
    zeta = 0.1
    result = built(geared_design(MASS, ARM, True, gear={"damping_ratio": f"{zeta}"}))
    model = result.physics
    assert model is not None
    lines = run_damping_lines(model, model, None, stated_ratios(result, default_registry()))
    inertia = _link_inertia()
    damping = 2.0 * zeta * math.sqrt(STIFFNESS * inertia)
    print(lines)
    assert len(lines) == 1
    assert lines[0].startswith("transmission 'gear': damping ratio stated 0.1 on the driven subtree's build-time")
    assert f"realised at build time {zeta:.6g} (I = {inertia:.6g} kg m^2)" in lines[0]
    assert f"realised in this run {zeta:.6g} (I = {inertia:.6g} kg m^2" in lines[0]
    assert f"D = {damping:.6g} N m s/rad" in lines[0]
    undamped = built(geared_design(MASS, ARM, True))
    assert undamped.physics is not None
    assert (
        run_damping_lines(undamped.physics, undamped.physics, None, stated_ratios(undamped, default_registry())) == ()
    )


@pytest.mark.req("PHY-037")
@pytest.mark.req("BLD-041")
def test_the_gear_mode_line_states_omega_and_zeta_on_the_output_inertia() -> None:
    # With the shaft held the output is I theta'' + D theta' + k theta = 0: omega = sqrt(k / I), zeta = D / (2 sqrt(k
    # I)) (the stated 0.1 at build time) and the time constant 2 I / D, I = I_c + m c^2.
    zeta = 0.1
    model = model_of(geared_design(MASS, ARM, True, gear={"damping_ratio": f"{zeta}"}))
    report = prepare_model(model, None, 1e-3).report
    line = next(item for item in report if item.startswith("transmission 'gear': compliant"))
    inertia = _link_inertia()
    damping = 2.0 * zeta * math.sqrt(STIFFNESS * inertia)
    print(line)
    assert f"omega = sqrt(k / I) = {math.sqrt(STIFFNESS / inertia):.6g} rad/s" in line
    assert f"output inertia I = {inertia:.6g} kg m^2" in line
    assert f"zeta = D / (2 sqrt(k I)) = {zeta:.6g}" in line
    assert f"time constant 2 I / D = {2.0 * inertia / damping:.6g} s" in line
    undamped = prepare_model(model_of(geared_design(MASS, ARM, True)), None, 1e-3).report
    assert any("no damping (ruling 10)" in item and "omega = sqrt(k / I)" in item for item in undamped)
