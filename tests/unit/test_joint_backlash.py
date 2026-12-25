"""Joint backlash from the neutral model and the design file to the run (ENG-015, BLD-046, PHY-040; brief M7-B1). The
engine's own oracles are `core/engine/tests/test_joint_backlash.cpp`; the definition is `joint_backlash.hpp`."""

from __future__ import annotations

import io
import json
import math
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim import _core as core
from mechsim.builder import BuildError
from mechsim.cli import EXIT_PASS, default_services, main
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.native.translate import Scheme, driven_mode_lines, scheme_mode, translate
from mechsim.physics.neutral import PhysicsModel
from tests.reference.gear_support import G, brake, built, controlled, geared_design, model_of
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_native_translation import model_of as neutral_model
from tests.unit.test_native_translation import pendulum_data, slider

STEP = 1e-3
PLAY = 0.01
OWN_BAND = 0.004


def _driven_slider(backlash: float, **joint: Any) -> PhysicsModel:
    """A cart on a prismatic joint the signal layer may drive."""
    data = pendulum_data()
    data["bodies"] = [slider("cart")]
    data["bodies"][0]["joint"]["linear"] = [{"backlash": f"{backlash!r} m", **joint}]
    data["signals"] = {"drive_joints": ["cart_joint"]}
    return neutral_model(data)


def _with_play(data: dict[str, Any], joint: str, value: str) -> dict[str, Any]:
    entry = next(item for item in data["joints"] if item["name"] == joint)
    entry["angular"][0]["backlash"] = value
    return data


def _lines(report: tuple[str, ...] | list[str]) -> list[str]:
    return [line for line in report if "backlash" in line and "DOF" in line]


# ===== The adapter ======================================================


@pytest.mark.req("ENG-015")
@pytest.mark.req("PHY-034")
@pytest.mark.parametrize("integrator", ["backward_euler", "generalized_alpha"])
@pytest.mark.parametrize("load", [3.0, -3.0])
def test_an_adapter_drive_holds_its_joint_through_the_backlash(integrator: str, load: float) -> None:
    """A drive of rest r, K, D and a constant force F on the joint: at rest K (r - q -+ b / 2) + F = 0, so q = r +
    s (b / 2 + abs(F) / K), s the sign of F, and the drive's published force is -F, not K (r - q). Both schemes hold a
    static state exactly; the critical damper settles in (1 + omega t) e^(-omega t), omega = sqrt(K / m) >= 40 1/s,
    below 1e-30 after 2 s, so 1e-9 relative leaves round-off."""
    model = _driven_slider(PLAY)
    mass = float(model.bodies[0].mass)
    stiffness = 2000.0 * mass
    rest = 0.05
    prepared = prepare_model(model, {}, STEP, integrator=integrator)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    for _ in range(2000):
        inputs = core.PhysicsInputs()
        inputs.generalized_forces = [load]
        drive = core.JointDrive()
        drive.joint = 0
        drive.rest = rest
        drive.stiffness = stiffness
        drive.damping = 2.0 * math.sqrt(stiffness * mass)
        drive.enabled = True
        inputs.joint_drives = [drive]
        adapter.set_inputs(inputs)
        adapter.step()
    out = adapter.outputs()
    target = rest + math.copysign(0.5 * PLAY + abs(load) / stiffness, load)
    print(f"ENG-015 adapter ({integrator}, F {load:+}): q {out.joint_positions[0]!r} m, target {target!r} m")
    assert out.joint_positions[0] == pytest.approx(target, rel=1e-9)
    assert out.joint_drive_torques[0].torque == pytest.approx(-load, rel=1e-9)


@pytest.mark.req("ENG-015")
@pytest.mark.req("PHY-040")
@pytest.mark.parametrize("substeps", [1, 4])
@pytest.mark.parametrize("integrator", ["backward_euler", "generalized_alpha"])
def test_the_published_drive_force_is_the_one_the_body_received(integrator: str, substeps: int) -> None:
    """One free cart, its drive (damping ratio 3) with the rest 5 mm past the flank it starts on: every tick the
    published force is m dv / H, dv the published velocity's change over the tick H, substeps included, and never
    pulls. The tick that lets go, the flight and the tick that meets the far flank are all among them. The cart slides
    along one axis, so its speed is the sum of its velocity's components. Round-off: 1e-9 of the first push, K 5 mm."""
    model = _driven_slider(0.002)
    mass = float(model.bodies[0].mass)
    stiffness = 4000.0 * mass
    prepared = prepare_model(model, {}, STEP, substeps=substeps, integrator=integrator)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    rest = 0.006
    before = 0.0
    position = 0.0
    pushed = {1.0: 0, 0.0: 0, -1.0: 0}
    for _ in range(400):
        inputs = core.PhysicsInputs()
        drive = core.JointDrive()
        drive.joint = 0
        drive.rest = rest
        drive.stiffness = stiffness
        drive.damping = 6.0 * math.sqrt(stiffness * mass)
        drive.enabled = True
        inputs.joint_drives = [drive]
        adapter.set_inputs(inputs)
        adapter.step()
        out = adapter.outputs()
        speed = sum(out.bodies[0].linear_velocity)
        force = out.joint_drive_torques[0].torque
        assert force == pytest.approx(mass * (speed - before) / STEP, abs=1e-9 * stiffness * 0.005)
        assert force * (rest - position) >= -1e-12 * stiffness * 0.005**2
        side = 0.0
        if force != 0.0:
            side = math.copysign(1.0, force)
        pushed[side] += 1
        before = speed
        position = out.joint_positions[0]
    print(f"ENG-015 published force ({integrator}, {substeps} substeps): ticks pushing up, free, down {pushed}")
    assert all(count > 0 for count in pushed.values())


@pytest.mark.req("ENG-015")
@pytest.mark.req("PHY-040")
def test_the_document_states_a_backlash_only_where_there_is_one() -> None:
    """Invariant 6: a model without joint backlash writes the document it wrote before the field existed."""
    plain = json.loads(translate(_driven_slider(0.0), step=STEP).text)
    assert "backlash" not in plain["bodies"][0]["joint"]
    assert _lines(translate(_driven_slider(0.0), step=STEP).report) == []
    played = json.loads(translate(_driven_slider(PLAY), step=STEP).text)
    assert played["bodies"][0]["joint"].pop("backlash") == [PLAY]
    assert played == plain


@pytest.mark.req("PHY-040")
def test_the_report_says_what_a_backlash_acts_on() -> None:
    driven = _lines(translate(_driven_slider(PLAY), step=STEP).report)
    assert len(driven) == 1
    assert "joint 'cart_joint' DOF 0: backlash 0.01 m between the joint's drive and its body" in driven[0]
    assert "within 0.005 m of the drive's rest" in driven[0]
    assert_plain(driven[0])
    geared = model_of(
        _with_play(geared_design(0.5, 0.2, False, gear={"backlash": f"{OWN_BAND} rad"}), "swing", f"{PLAY} rad")
    )
    series = _lines(translate(geared, step=STEP).report)
    assert len(series) == 1
    assert "joint 'swing' DOF 0: backlash 0.01 rad in series with transmission 'gear'" in series[0]
    assert "one dead band of 0.014 rad" in series[0]
    assert_plain(series[0])
    assert f"as one gap of {math.degrees(0.014):.3g} degrees" in series[0].plain.printed()
    shaft = model_of(_with_play(geared_design(0.5, 0.2, False), "shaft_spin", f"{PLAY} rad"))
    lines = _lines(translate(shaft, step=STEP).report)
    assert len(lines) == 1
    assert "between the joint's drive and its body" in lines[0]
    assert "belongs on the transmission or the driven joint" in lines[0]
    assert_plain(lines[0])
    assert "between the motor and the motor's own shaft" in lines[0].plain.printed()


@pytest.mark.req("PHY-040")
def test_a_backlash_nothing_drives_is_accepted_with_a_line_and_has_no_effect() -> None:
    free = _with_play(geared_design(0.5, 0.2, False, geared=False), "swing", f"{PLAY} rad")
    model = model_of(free)
    lines = _lines(translate(model, step=STEP).report)
    assert len(lines) == 1
    assert "joint 'swing' DOF 0: backlash 0.01 rad has no effect: nothing drives or holds the joint" in lines[0]
    data = pendulum_data()
    data["bodies"] = [slider("cart")]
    data["signals"] = {}
    data["bodies"][0]["joint"]["type"] = "planar"
    data["bodies"][0]["joint"]["linear"] = [{"backlash": "1 mm"}, {}]
    data["bodies"][0]["joint"]["angular"] = [{"backlash": "0.02 rad"}]
    planar = _lines(translate(neutral_model(data), step=STEP).report)
    assert [line.split(":")[0] for line in planar] == ["joint 'cart_joint' DOF 0", "joint 'cart_joint' DOF 2"]
    assert all("has no effect" in line for line in planar)
    assert "0.001 m" in planar[0]
    assert "0.02 rad" in planar[1]
    for line in (*lines, *planar):
        assert_plain(line)


@pytest.mark.req("PHY-040")
def test_on_the_tier_a_drive_through_a_backlash_is_stated_first_order() -> None:
    """The flanks are unilateral rows on the second-order tier, backward Euler's along the row, so the driven mode's
    lines keep backward Euler's form there (ruling 45) and not the tier's amplification."""
    model = _driven_slider(PLAY)
    report = translate(model, step=STEP, integrator="generalized_alpha").report
    drive = [line for line in report if "joint drive on 'cart_joint'" in line]
    assert len(drive) == 1
    assert "unilateral rows on the second-order tier" in drive[0]
    assert "smooth force" not in drive[0]
    assert "unilateral row of the second-order tier" in _lines(report)[0]
    (line,) = _lines(translate(model, step=STEP).report)
    for stated in (_lines(report)[0], line):
        assert "Exact while a flank pushes" in stated
        assert f"up to about D |v| / K, which matters when that is not small against {PLAY:.6g} m" in stated
    tier = Scheme("generalized_alpha", 0.5)
    line = driven_mode_lines(model, [(0, math.pi * 0.1)], tier)[0]
    assert f"amplitude kept per period {scheme_mode(0.1)[0]:.3g}" in line
    assert "backward Euler" in line
    assert "second-order tier" in driven_mode_lines(_driven_slider(0.0), [(0, math.pi * 0.1)], tier)[0]


# ===== Refusals =========================================================


@pytest.mark.req("ENG-015")
@pytest.mark.req("PHY-040")
def test_the_second_order_tier_refuses_a_backlash_behind_a_transmission() -> None:
    model = model_of(_with_play(geared_design(0.5, 0.2, False), "swing", f"{PLAY} rad"))
    prepared = prepare_model(model, {}, STEP, integrator="generalized_alpha")
    adapter = core.make_physics_adapter("native")
    with pytest.raises(Exception, match=r"joint backlash of body 1: link \(in series with transmission 0"):
        adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))


@pytest.mark.req("ENG-015")
@pytest.mark.parametrize("kind", ["spherical", "free"])
def test_the_neutral_model_refuses_a_backlash_nothing_can_drive(kind: str) -> None:
    data = pendulum_data()
    joint = {**data["bodies"][0]["joint"], "type": kind, "angular": [{"backlash": "0.01 rad"}, {}, {}]}
    joint.pop("axis", None)
    joint["linear"] = []
    data["bodies"] = [{**data["bodies"][0], "joint": joint}]
    with pytest.raises(ValidationError, match=f"\\({kind}\\) takes no backlash: no drive and no transmission"):
        neutral_model(data)


@pytest.mark.req("ENG-015")
def test_the_neutral_model_refuses_a_backlash_with_two_holders() -> None:
    model = model_of(_with_play(geared_design(0.5, 0.2, False), "swing", f"{PLAY} rad"))
    data = json.loads(model.model_dump_json())
    data["signals"]["drive_joints"] = ["swing"]
    with pytest.raises(ValidationError) as caught:
        PhysicsModel.model_validate(data)
    assert "joint 'swing': a backlash with two holders, transmission 'gear' and a joint drive" in str(caught.value)
    assert "state the free play as the backlash of a transmission that drives the joint" in str(caught.value)
    data["signals"]["drive_joints"] = []
    second = {**data["transmissions"][0], "name": "gear_two"}
    data["transmissions"].append(second)
    with pytest.raises(ValidationError) as caught:
        PhysicsModel.model_validate(data)
    assert "two holders, transmission 'gear' and transmission 'gear_two'" in str(caught.value)
    data["bodies"][1]["joint"]["angular"][0]["backlash"] = "0 rad"
    PhysicsModel.model_validate(data)


@pytest.mark.req("ENG-015")
@pytest.mark.req("PHY-040")
def test_the_neutral_model_refuses_a_backlash_between_two_stages() -> None:
    """The gear's output joint is the next stage's shaft: that shaft's drive would be the second holder, and the engine
    would refuse it at the first tick that drives it. The model refuses it at load, and takes it without a backlash."""
    model = model_of(_with_play(geared_design(0.5, 0.2, False), "swing", f"{PLAY} rad"))
    data = json.loads(model.model_dump_json())
    load = json.loads(json.dumps(data["bodies"][1]))
    load["name"] = "load"
    load["parent"] = data["bodies"][1]["parent"]
    load["joint"]["name"] = "load_spin"
    load["joint"]["angular"][0]["backlash"] = "0 rad"
    data["bodies"].append(load)
    data["transmissions"].append(
        {**data["transmissions"][0], "name": "gear_two", "shaft_joint": "swing", "driven_joint": "load_spin"}
    )
    with pytest.raises(ValidationError) as caught:
        PhysicsModel.model_validate(data)
    assert (
        "joint 'swing': a backlash with two holders, transmission 'gear' and the drive of transmission 'gear_two', "
        "whose shaft it is"
    ) in str(caught.value)
    data["bodies"][1]["joint"]["angular"][0]["backlash"] = "0 rad"
    PhysicsModel.model_validate(data)


@pytest.mark.req("BLD-046")
def test_the_builder_refuses_a_brake_on_a_joint_with_backlash() -> None:
    data = _with_play(geared_design(0.5, 0.2, False, components=[brake(0.05)]), "shaft_spin", f"{PLAY} rad")
    with pytest.raises(BuildError) as caught:
        built(controlled(data))
    failures = [failure for failure in caught.value.failures if "backlash" in failure]
    assert len(failures) == 1
    assert "joint 'shaft_spin' DOF 0: backlash 0.01 on a joint brake 'brake' holds" in failures[0]
    held = _with_play(geared_design(0.5, 0.2, False, components=[brake(0.05)]), "swing", f"{PLAY} rad")
    assert built(controlled(held)).physics is not None


@pytest.mark.req("BLD-046")
def test_the_builder_refuses_a_backlash_on_a_spherical_joint() -> None:
    data = geared_design(0.5, 0.2, False, geared=False)
    swing = data["joints"][1]
    swing["type"] = "spherical"
    del swing["axis"]
    dof = {"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}
    swing["angular"] = [dict(dof), {**dof, "backlash": f"{PLAY} rad"}, dict(dof)]
    with pytest.raises(BuildError) as caught:
        built(data)
    assert any(
        "joint 'swing' DOF 1: backlash 0.01 on a spherical joint: no drive and no transmission" in failure
        for failure in caught.value.failures
    )


# ===== A design file through the CLI ====================================

MASS = 0.5
ARM = 0.2
STIFFNESS = 200.0


def _rest_angle(band: float) -> float:
    """The link horizontal at zero, its weight m g c cos(theta) turning it negative, the shaft on its lower stop at
    zero: k (-theta - band / 2) = m g c cos(theta), a contraction with slope m g c sin(theta) / k below 1e-4."""
    theta = 0.0
    for _ in range(50):
        theta = -(0.5 * band + MASS * G * ARM * math.cos(theta) / STIFFNESS)
    return theta


def _run_geared_link(tmp_path: Path, play: float, target: float, physics: dict[str, str] | None) -> tuple[int, str]:
    """`mechsim run` of the geared link from its design and case files: the exit code and everything printed."""
    gear = {"backlash": f"{OWN_BAND} rad", "stiffness": f"{STIFFNESS} N*m/rad", "damping_ratio": "0.5"}
    data = geared_design(MASS, ARM, False, gear=gear, shaft_limits=(0.0, 1.0))
    data["components"] = [item for item in data["components"] if item["type"] == "gear_pair"]
    del data["power"]
    folder = tmp_path / "designs" / "geared_link"
    folder.mkdir(parents=True)
    yaml = YAML()
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(_with_play(data, "swing", f"{play!r} rad"), stream)
    case: dict[str, Any] = {
        "id": "B1",
        "title": "A link resting on its gear through the free plays in series",
        "design": {"name": "geared_link", "version": "1.0.0"},
        "seed": 0,
        "initial_state": {"joints": []},
        "end": {"at": "1 s", "max_duration": "2 s"},
        "criteria": [
            {
                "name": "rest",
                "check": "value",
                "quantity": "joint:swing.position",
                "statistic": "final",
                "comparison": "within",
                "target": f"{target!r} rad",
                "limit": "1e-6 rad",
            }
        ],
    }
    if physics is not None:
        case["physics"] = physics
    path = tmp_path / "B1.yaml"
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(case, stream)
    out = io.StringIO()
    err = io.StringIO()
    argv = ["run", str(path), "--design", str(folder / "design.yaml"), "--out", str(tmp_path / "runs")]
    code = main(argv, default_services(), out, err)
    print(out.getvalue(), err.getvalue())
    return code, out.getvalue() + err.getvalue()


@pytest.mark.req("ENG-015")
@pytest.mark.req("BLD-046")
@pytest.mark.req("TST-035")
@pytest.mark.parametrize("play", [PLAY, 0.0])
def test_a_design_file_with_joint_backlash_runs_through_the_cli(tmp_path: Path, play: float) -> None:
    """A link on a joint with backlash b, geared (dead band b_t, k 200 N m/rad) to a shaft resting on its stop:
    `mechsim run` of the design file passes a criterion on the closed-form rest angle, the free plays in series. The
    limit 1e-6 rad is what the settling leaves: the gear's damping ratio 0.5 on omega = sqrt(k / I) = 95 1/s decays as
    e^(-47 t), below 1e-9 rad well before 1 s. With b forced to 0 the angle is b / 2 = 5e-3 rad away."""
    target = _rest_angle(OWN_BAND + play)
    assert abs(_rest_angle(OWN_BAND) - _rest_angle(OWN_BAND + PLAY)) > 4.9e-3
    code, printed = _run_geared_link(tmp_path, play, target, None)
    assert code == EXIT_PASS
    assert "Case B1: PASS" in printed


@pytest.mark.req("ENG-055")
@pytest.mark.req("PHY-040")
@pytest.mark.req("TST-051")
def test_a_case_on_the_second_order_tier_refuses_a_transmission_with_backlash(tmp_path: Path) -> None:
    """The same link without a joint backlash: the gear's own dead band ends the run at load, naming the transmission
    and the integrator to use, and nothing is recorded as passed."""
    code, printed = _run_geared_link(tmp_path, 0.0, 0.0, {"integrator": "generalized_alpha"})
    assert code != EXIT_PASS
    assert "backlash of transmission 0 (shaft body 0: " in printed
    assert "run this model with backward_euler" in printed
    assert "PASS" not in printed
