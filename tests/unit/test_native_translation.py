"""Neutral model to the own engine's model document (PHY-018, PHY-019, PHY-020) and the adapter selection."""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Any

import pytest

from mechsim import _core as core
from mechsim.builder import structure
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.native.translate import (
    SUPPORTED_ELEMENTS,
    StartStateError,
    UnmappableElementError,
    element_kinds,
    mode_text,
    scheme_mode,
    translate,
)
from mechsim.physics.neutral import PhysicsModel, from_yaml

ROOT = Path(__file__).resolve().parents[2]
ORIGIN = ("0 m", "0 m", "0 m")
PENDULUM = (ROOT / "schemas/examples/physics_model.pendulum.yaml").read_text()


def pendulum_data() -> dict[str, Any]:
    data = from_yaml(PENDULUM).model_dump(mode="json")
    data["bodies"] = list(data["bodies"])
    return data


def model_of(data: dict[str, Any]) -> PhysicsModel:
    return PhysicsModel.model_validate(data)


def slider(name: str, parent: str = "world", axis: tuple[float, float, float] = (1.0, 0.0, 0.0)) -> dict[str, Any]:
    return {
        "name": name,
        "mass": "2 kg",
        "com": ("0 m", "0 m", "0 m"),
        "inertia": {"ixx": "0.01 kg*m**2", "iyy": "0.01 kg*m**2", "izz": "0.01 kg*m**2"},
        "material": "steel",
        "parent": parent,
        "joint": {"name": name + "_joint", "type": "prismatic", "position": ORIGIN, "axis": axis},
    }


def free_body(name: str) -> dict[str, Any]:
    body = slider(name)
    body["joint"] = {
        "name": name + "_joint",
        "type": "free",
        "position": ("0 m", "0 m", "-0.3 m"),
        "linear": [{"damping": f"{d} N*s/m"} for d in (1, 2, 3)],
        "angular": [{"damping": f"{d} N*m*s/rad"} for d in (4, 5, 6)],
    }
    return body


@pytest.mark.req("PHY-019")
def test_supported_elements_mirror_the_cpp_list() -> None:
    source = (ROOT / "core/physics/native/src/native_adapter.cpp").read_text()
    block = source.split("// ===== Supported elements")[1].split("// ===== End supported elements")[0]
    assert tuple(re.findall(r'"([a-z_.]+)"', block)) == SUPPORTED_ELEMENTS


@pytest.mark.req("PHY-001", "PHY-018", "PHY-020")
def test_pendulum_translates_in_neutral_order_with_the_engine_config() -> None:
    model = from_yaml(PENDULUM)
    translation = translate(model)
    doc = json.loads(translation.text)
    assert doc["format"] == "mechsim-native-1"
    assert doc["elements"] == list(element_kinds(model))
    assert doc["neutral_bodies"] == 1
    link = doc["bodies"][0]
    assert link["name"] == "link"
    assert link["parent"] == -1
    assert link["joint"]["type"] == "revolute"
    assert link["joint"]["damping"] == [pytest.approx(0.04520785330006282)]
    assert link["joint"]["friction"] == [0.0]
    assert link["joint"]["lower"] == [None]
    assert link["inertia"][4] == pytest.approx(0.020833333333333332)
    assert doc["gravity"] == [0.0, -9.81, 0.0]
    assert doc["config"]["iteration_cap"] == 50
    assert doc["config"]["drift_threshold_m"] == 1e-6
    assert doc["contact"] is None
    assert translation.report[0].startswith("native adapter: own engine, backward Euler")
    assert translate(model).text == translation.text


@pytest.mark.req("PHY-018")
def test_free_joint_dofs_are_in_engine_order_and_world_constraints_get_an_anchor() -> None:
    data = pendulum_data()
    data["bodies"].append(free_body("ball"))
    data["constraints"] = [
        {
            "type": "point",
            "name": "tie",
            "body_a": "ball",
            "body_b": "world",
            "anchor_a": ORIGIN,
            "anchor_b": ("0 m", "0 m", "-0.3 m"),
        }
    ]
    doc = translate(model_of(data)).document
    assert doc["bodies"][1]["joint"]["damping"] == [4.0, 5.0, 6.0, 1.0, 2.0, 3.0]
    assert doc["bodies"][1]["joint"]["friction"] == []
    assert doc["neutral_bodies"] == 2
    assert doc["bodies"][2]["name"] == "world.anchor"
    assert doc["constraints"][0]["body_b"] == 2
    assert doc["constraints"][0]["point_b"] == [0.0, 0.0, -0.3]


@pytest.mark.req("PHY-019")
def test_friction_on_a_ball_joint_and_an_unsupported_member_are_refused() -> None:
    data = pendulum_data()
    ball = free_body("ball")
    ball["joint"]["linear"] = [{"friction": "1 N"}, {}, {}]
    data["bodies"].append(ball)
    with pytest.raises(UnmappableElementError, match="ball_joint"):
        translate(model_of(data))
    data = pendulum_data()
    section = {
        "elastic_modulus": "2e11 Pa",
        "second_moment_of_area": "1e-8 m**4",
        "density": "7800 kg/m**3",
        "area": "1e-4 m**2",
        "length": "1 m",
    }
    data["lumped_members"] = [
        {"name": "beam", "parent": "link", "position": ORIGIN, "section": section, "root": "clamped", "end": "roller"}
    ]
    with pytest.raises(UnmappableElementError, match="beam"):
        translate(model_of(data))
    data["lumped_members"][0]["end"] = "free"
    doc = translate(model_of(data)).document
    assert doc["members"][0]["ends"] == "cantilever"
    assert doc["members"][0]["segments"] == 8


@pytest.mark.req("PHY-006", "PHY-018")
def test_transmission_mapping_and_its_report() -> None:
    data = pendulum_data()
    shaft = slider("motor")
    shaft["joint"] = {"name": "motor_joint", "type": "revolute", "position": ORIGIN, "axis": (0, 0, 1)}
    data["bodies"] += [shaft, slider("carriage")]
    data["transmissions"] = [
        {
            "type": "gear_pair",
            "name": "gear",
            "shaft_joint": "motor_joint",
            "driven_joint": "carriage_joint",
            "efficiency": 0.9,
            "ratio": -3.0,
            "stiffness": "1e4 N*m/rad",
            "backlash": "0.01 rad",
        }
    ]
    with pytest.raises(ValueError, match="must be revolute"):
        model_of(data)
    carriage = data["bodies"][2]
    carriage["joint"] = {"name": "carriage_joint", "type": "revolute", "position": ORIGIN, "axis": (0, 0, 1)}
    doc = translate(model_of(data)).document
    gear = doc["transmissions"][0]
    assert (gear["input_body"], gear["output_body"], gear["ratio"], gear["reverses"]) == (1, 2, 3.0, True)
    assert (gear["efficiency"], gear["back_efficiency"], gear["backlash"]) == (0.9, 0.9, 0.01)
    report = translate(model_of(data)).report
    assert any(line.startswith("transmission 'gear': compliant") for line in report)
    assert any(line.startswith("joint drive on 'motor_joint'") for line in report)


@pytest.mark.req("PHY-006")
def test_starts_and_payloads() -> None:
    data = pendulum_data()
    data["bodies"] += [slider("carrier"), free_body("load")]
    model = model_of(data)
    doc = translate(model, payloads={"load": "carrier"}, starts={"carrier_joint": 0.2, "pivot": 0.1}).document
    assert doc["payloads"] == [{"body": 2, "carrier": 1}]
    assert doc["starts"] == [{"body": 1, "value": 0.2}, {"body": 0, "value": 0.1}]
    with pytest.raises(StartStateError, match="free joint"):
        translate(model, starts={"load_joint": 0.1})
    with pytest.raises(StartStateError, match="no such joint"):
        translate(model, starts={"missing": 0.1})
    with pytest.raises(UnmappableElementError, match="not a free body"):
        translate(model, payloads={"carrier": "link"})
    with pytest.raises(UnmappableElementError, match="not another body"):
        translate(model, payloads={"load": "load"})
    prepared = prepare_model(model, {"pivot": 0.1}, 5e-5)
    assert prepared.version == "0.1.0"
    assert "5e-05 s" in prepared.report[0]


@pytest.mark.req("BLD-018")
def test_segment_defaults_by_support_condition() -> None:
    assert structure.default_segments("clamped", "clamped") == 16
    assert structure.calibration_min_segments("clamped", "clamped") == 16
    for root, end in (("clamped", "free"), ("pinned", "roller"), ("clamped", "roller")):
        assert structure.default_segments(root, end) == 8
        assert structure.calibration_min_segments(root, end) == 8


@pytest.mark.req("PHY-019")
@pytest.mark.parametrize("kind", ["spherical", "free"])
@pytest.mark.parametrize(
    ("field", "value", "refusal"),
    [("stiffness", 3.0, "stiffness on a"), ("lower", -0.5, "limits on a"), ("upper", 0.5, "limits on a")],
)
def test_stiffness_or_limits_on_a_ball_or_free_joint_are_refused(
    kind: str, field: str, value: float, refusal: str
) -> None:
    """The own engine's joint springs and limits act on revolute, prismatic and planar coordinates. The neutral model
    already refuses them on a ball or free joint; a model built without validation reaches the translation, which
    refuses it with the joint named instead of dropping the value (PHY-019, invariant 7)."""
    data = pendulum_data()
    body = free_body("ball")
    joint: dict[str, Any] = {"name": "ball_joint", "type": kind, "position": ("0 m", "0 m", "-0.3 m")}
    joint["angular"] = [{}, {}, {}]
    if kind == "free":
        joint["linear"] = [{}, {}, {}]
    body["joint"] = joint
    data["bodies"] = [body]
    data["signals"] = {}
    model = model_of(data)
    translate(model)
    bad = dict(joint)
    bad["angular"] = [{field: f"{value} rad"}, {}, {}]
    if field == "stiffness":
        bad["angular"] = [{field: f"{value} N*m/rad"}, {}, {}]
    with pytest.raises(ValueError, match=f"joint 'ball_joint' \\({kind}\\) takes no"):
        model_of({**data, "bodies": [{**body, "joint": bad}]})
    built = model.bodies[0]
    assert built.joint is not None
    dof = built.joint.angular[0].model_copy(update={field: value})
    unvalidated_joint = built.joint.model_copy(update={"angular": (dof, *built.joint.angular[1:])})
    unvalidated = model.model_copy(update={"bodies": (built.model_copy(update={"joint": unvalidated_joint}),)})
    with pytest.raises(UnmappableElementError, match=f"joint 'ball_joint'.*{refusal} {kind} joint"):
        translate(unvalidated)


@pytest.mark.req("PHY-031")
def test_the_drive_line_names_the_engine_scheme_decay_form() -> None:
    """Ruling 45: a driven DOF's line gives x = omega h from the engine's scheme decay (ruling 44), the amplitude kept
    per period and the frequency ratio, never the small-x pi omega h."""
    data = pendulum_data()
    data["bodies"] = [slider("cart")]
    data["signals"] = {"drive_joints": ["cart_joint"]}
    lines = [line for line in translate(model_of(data), step=1e-3).report if "joint drive" in line]
    assert len(lines) == 1
    assert "amplitude kept per period (1 + x^2)^(-pi / atan x), frequency ratio atan(x) / x" in lines[0]
    assert "scheme decay pi x" in lines[0]
    assert "unresolved above x = 0.2" in lines[0]


@pytest.mark.req("PHY-031")
@pytest.mark.parametrize(
    ("x", "kept", "ratio", "unresolved"), [(0.1, 0.730813, 0.996687, False), (1.3, 0.0335, 0.704, True)]
)
def test_mode_lines_publish_x_the_amplitude_kept_and_the_frequency_ratio(
    x: float, kept: float, ratio: float, unresolved: bool
) -> None:
    """Ruling 45: backward Euler on a mode with x = omega h keeps (1 + x^2)^(-pi / atan x) of its amplitude per period
    and runs at atan(x) / x of its frequency. x = 0.1: (1.01)^(-pi / 0.0996687) = exp(-31.5202 * 0.00995033) = 0.730813,
    ratio 0.996687; x = 1.3 (the gantry's flexible rail at 1 ms): (2.69)^(-pi / 0.915101) = exp(-3.43307 * 0.989541)
    = 0.0335, ratio 0.704 (frequency 30 percent low); above x = 0.2 the line says unresolved."""
    assert scheme_mode(x)[0] == pytest.approx(kept, rel=1e-3)
    assert scheme_mode(x)[1] == pytest.approx(ratio, rel=1e-3)
    assert scheme_mode(0.0) == (1.0, 1.0)
    text = mode_text(x)
    assert f"x = omega h = {x:.3g}" in text
    assert f"amplitude kept per period {kept:.3g}" in text
    assert f"frequency ratio {ratio:.3g}" in text
    assert ("unresolved at this step" in text) == unresolved


@pytest.mark.req("PHY-031")
def test_member_rope_and_belt_lines_carry_the_mode_form() -> None:
    """Every oscillatory-mode line (member first mode, rope swing, belt mode) carries mode_text of its own x."""
    rope_x = math.sqrt(9.81 / 1.0) * 1e-3
    data = pendulum_data()
    data["bodies"] = [*data["bodies"], free_body("load")]
    data["ropes"] = [
        {
            "name": "line",
            "from_body": "world",
            "from_point": ("0 m", "0 m", "0 m"),
            "to_body": "load",
            "to_point": ("0 m", "0 m", "0 m"),
            "segments": 4,
            "axial_stiffness": "1e5 N",
            "damping": "20 N*s",
            "mass_per_length": "0.01 kg/m",
            "rest_length": "1 m",
        }
    ]
    model = model_of(data)
    lines = [line for line in translate(model, step=1e-3).report if line.startswith("rope 'line': lumped")]
    assert len(lines) == 1
    assert mode_text(rope_x) in lines[0]
    assert "pi omega h" not in " ".join(translate(model, step=1e-3).report)


@pytest.mark.req("PHY-027", "PHY-019")
def test_friction_lines_publish_the_creep_bound_and_planar_limits_are_refused() -> None:
    """Ruling 38: every joint with friction gets a line with its creep law v_s L / F; ENG-013: limits on a planar
    joint are refused with the joint named (the engine's limits are single-DOF)."""
    data = pendulum_data()
    cart = slider("cart")
    cart["joint"]["linear"] = [{"friction": "2 N"}]
    data["bodies"] = [cart]
    data["signals"] = {}
    lines = [line for line in translate(model_of(data)).report if "Coulomb friction" in line]
    assert len(lines) == 1
    assert "creeps at v_s L / F = 5e-05 L" in lines[0]
    plate = slider("plate")
    plate["joint"] = {
        "name": "plate_joint",
        "type": "planar",
        "position": ("0 m", "0 m", "0 m"),
        "axis": (0, 0, 1),
        "linear": [{}, {}],
        "angular": [{}],
    }
    data["bodies"] = [plate]
    built = model_of(data)
    joint = built.bodies[0].joint
    assert joint is not None
    dofs = (*joint.linear, *joint.angular)
    assert len(dofs) == 3
    limited = joint.linear[0].model_copy(update={"lower": -0.1})
    unvalidated_joint = joint.model_copy(update={"linear": (limited, *joint.linear[1:])})
    unvalidated = built.model_copy(
        update={"bodies": (built.bodies[0].model_copy(update={"joint": unvalidated_joint}),)}
    )
    with pytest.raises(UnmappableElementError, match=r"joint 'plate_joint'.*limits on a planar joint"):
        translate(unvalidated)


@pytest.mark.req("PHY-035")
@pytest.mark.req("ENG-052")
def test_the_carried_evaluation_start_is_written_when_set_and_refused_when_negative() -> None:
    """The carried-load validity flag's evaluation start (ruling 74, member_loads.hpp Definition (d)): left out at
    its default 0 (documents of earlier runs unchanged), written in seconds when set, refused below 0 or not finite;
    the adapter loads a document carrying it."""
    from mechsim import _core as core

    model = model_of(pendulum_data())
    assert "carried_evaluation_start" not in translate(model, step=1e-3).document
    assert translate(model, step=1e-3, evaluation_start=8.0).document["carried_evaluation_start"] == 8.0
    with pytest.raises(UnmappableElementError, match="evaluation start -1"):
        translate(model, step=1e-3, evaluation_start=-1.0)
    with pytest.raises(UnmappableElementError, match="evaluation start nan"):
        translate(model, step=1e-3, evaluation_start=math.nan)
    prepared = prepare_model(model, None, 1e-3, None, 1, 8.0)
    physics = core.make_physics_adapter("native")
    physics.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    physics.step()
    assert physics.health().steps == 1


@pytest.mark.req("PHY-031")
def test_substeps_are_written_and_run_at_h_over_substeps() -> None:
    """A translation with substeps writes the key (left out at one), refuses fewer than one, and its report states the
    engine step h / substeps; the adapter then takes that many engine steps per call: under constant g, semi-implicit
    Euler over 2 n steps of h / 2 gives v = -g n h and q = -g (h / 2)^2 (2 n)(2 n + 1) / 2 (exact recurrence)."""
    from mechsim import _core as core

    data = pendulum_data()
    data["gravity"] = ("0 m/s**2", "0 m/s**2", "-9.81 m/s**2")
    data["bodies"] = [slider("drop", axis=(0.0, 0.0, 1.0))]
    data["signals"] = {}
    model = model_of(data)
    assert "substeps" not in translate(model, step=1e-3).document
    halved = translate(model, step=1e-3, substeps=2)
    assert halved.document["substeps"] == 2
    assert "at 0.0005 s" in halved.report[0]
    with pytest.raises(UnmappableElementError, match="substeps 0"):
        translate(model, step=1e-3, substeps=0)
    prepared = prepare_model(model, None, 1e-3, None, 2)
    physics = core.make_physics_adapter("native")
    physics.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    for _ in range(10):
        physics.step()
    assert physics.health().steps == 10
    assert physics.outputs().bodies[0].linear_velocity[2] == pytest.approx(-9.81 * 10 * 1e-3, rel=1e-12)
    assert physics.outputs().joint_positions[0] == pytest.approx(-9.81 * 0.5e-3**2 * 20 * 21 / 2, rel=1e-12)


def _rope(name: str, to_body: str, x: float, payload: bool) -> dict[str, Any]:
    return {
        "name": name,
        "from_body": "world",
        "from_point": (f"{x} m", "0 m", "0.7 m"),
        "to_body": to_body,
        "to_point": (f"{x} m", "0 m", "0 m"),
        "segments": 4,
        "axial_stiffness": "1e5 N",
        "damping": "200 N*s",
        "mass_per_length": "0.01 kg/m",
        "rest_length": "1 m",
        "payload": payload,
    }


def _named_payload_model() -> PhysicsModel:
    """A payload `load` hung on two ropes whose to end names it, and a counterweight `weight` on an unnamed rope."""
    data = pendulum_data()
    weight = free_body("weight")
    weight["joint"]["position"] = ("2 m", "0 m", "-0.3 m")
    data["bodies"] = [*data["bodies"], free_body("load"), weight]
    data["ropes"] = [
        _rope("left", "load", -0.2, True),
        _rope("right", "load", 0.2, True),
        _rope("counter", "weight", 2.0, False),
    ]
    return model_of(data)


@pytest.mark.req("DES-050", "PHY-006", "PHY-008")
def test_des_050() -> None:
    """The document lists the rope-hung payloads the neutral model names (`Rope.payload`), once each, never a body
    inferred from topology: the counterweight on the unnamed rope is no payload, its mass change and release are
    refused naming it, the named payload's mass change is taken, and its release frees both its ropes at once."""
    model = _named_payload_model()
    names = [body.name for body in model.bodies]
    doc = translate(model, step=1e-3).document
    assert doc["rope_payloads"] == [names.index("load")]
    unnamed = model_of(
        {
            **pendulum_data(),
            "bodies": [*pendulum_data()["bodies"], free_body("load")],
            "ropes": [_rope("line", "load", 0.0, False)],
        }
    )
    assert translate(unnamed, step=1e-3).document["rope_payloads"] == []

    prepared = prepare_model(model, None, 1e-3)
    adapter = core.NativeAdapter()
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    adapter.step()
    with pytest.raises(Exception, match="'weight'"):
        adapter.set_payload_mass(names.index("weight"), 5.0)
    with pytest.raises(Exception, match="'weight'"):
        adapter.release_load(names.index("weight"))
    adapter.set_payload_mass(names.index("load"), 2.0)
    adapter.step()
    adapter.release_load(names.index("load"))
    adapter.step()
    ropes = adapter.outputs().ropes
    assert [rope.slack for rope in ropes] == [True, True, False]
    with pytest.raises(Exception, match="release"):
        adapter.release_load(names.index("load"))


@pytest.mark.req("DES-050", "PHY-019")
def test_a_named_rope_payload_must_be_a_free_body_under_world_and_not_welded() -> None:
    model = _named_payload_model()
    with pytest.raises(UnmappableElementError, match="also welded"):
        translate(model, payloads={"load": "link"})
    data = pendulum_data()
    data["ropes"] = [_rope("line", "link", 0.0, True)]
    with pytest.raises(UnmappableElementError, match="not a free body under world"):
        translate(model_of(data))
    data = pendulum_data()
    data["bodies"] = [*data["bodies"], free_body("load")]
    rope = _rope("line", "load", 0.0, True)
    rope["from_body"], rope["to_body"] = "load", "world"
    with pytest.raises(ValueError, match="world end as the payload"):
        model_of({**data, "ropes": [rope]})
