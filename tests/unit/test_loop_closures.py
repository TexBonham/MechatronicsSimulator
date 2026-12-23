"""Loop closures in a design file (DES-056, DES-057), their neutral constraint and the start pose check (BLD-004)."""

from __future__ import annotations

import copy
import math
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim.builder.build import build
from mechsim.builder.result import BuildError, BuildResult
from mechsim.design.schema import Design, design_materials, load_design, shipped_materials
from mechsim.library.registry import default_registry
from mechsim.physics.native.translate import StartStateError, closure_gaps, translate
from mechsim.physics.neutral import HingeConstraint, PhysicsModel, PointConstraint
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.runner import RunResult, run_case, run_suite
from mechsim.testing.schema import ROOT

FOUR_BAR = ROOT / "designs" / "four_bar" / "design.yaml"
CASES = ROOT / "test_cases" / "four_bar"
MATERIAL = "aluminium_6063_t5_extrusion"


def _yaml(path: Path) -> dict[str, Any]:
    data: dict[str, Any] = YAML(typ="safe", pure=True).load(path.read_text(encoding="utf-8"))
    return data


@pytest.fixture
def four_bar() -> dict[str, Any]:
    return _yaml(FOUR_BAR)


def _build(data: dict[str, Any], rigid_members: bool = False) -> BuildResult:
    design = Design.model_validate(data)
    return build(design, default_registry(), design_materials(design), rigid_members=rigid_members)


def _model(data: dict[str, Any]) -> PhysicsModel:
    model = _build(data).physics
    assert model is not None
    return model


def _refused(data: dict[str, Any]) -> str:
    with pytest.raises(ValidationError) as caught:
        Design.model_validate(data)
    return "\n".join(str(error["msg"]) for error in caught.value.errors())


def _bar(name: str, length: str = "0.1 m") -> dict[str, Any]:
    return {
        "name": name,
        "material": MATERIAL,
        "process": {"kind": "extrusion"},
        "geometry": {
            "kind": "primitives",
            "shapes": [{"shape": "box", "position": ["0.05 m", "0 m", "0 m"], "size": [length, "0.01 m", "0.01 m"]}],
        },
    }


def _joint(name: str, kind: str, parent: str, child: str, position: list[str], **fields: Any) -> dict[str, Any]:
    entry: dict[str, Any] = {"name": name, "type": kind, "parent": parent, "child": child}
    entry["placement"] = {"position": position, **fields}
    if kind in ("revolute", "prismatic"):
        entry["axis"] = [0.0, 0.0, 1.0]
    if kind in ("revolute",):
        entry["angular"] = [{"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}]
    if kind in ("spherical", "free"):
        entry["angular"] = [{"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}] * 3
    if kind in ("prismatic", "free"):
        count = 1
        if kind == "free":
            count = 3
        entry["linear"] = [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}] * count
    return entry


# ===== The format's refusals ============================================


@pytest.mark.req("DES-056")
@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"parent": "link"}, "closures[0].parent: unknown body 'link'"),
        ({"child": "link"}, "closures[0].child: unknown body 'link'"),
        ({"child": "world"}, "names the world as its child; name it as the parent"),
        ({"parent": "rocker"}, "closure 'rocker_pin' closes body 'rocker' on itself"),
        ({"axis": None}, "closure 'rocker_pin' of type hinge needs an axis"),
        ({"type": "point"}, "closure 'rocker_pin' of type point takes no axis"),
        ({"axis": [0.0, 0.0, 2.0]}, "closure 'rocker_pin' axis must be a unit vector"),
        ({"type": "prismatic"}, "closure 'rocker_pin': type 'prismatic' is not supported in version 1"),
        ({"type": "fixed"}, "closure 'rocker_pin': type 'fixed' is not supported in version 1"),
        ({"type": "revolute"}, "closure 'rocker_pin': type 'revolute': write a revolute closure as 'hinge'"),
        ({"type": "spherical"}, "closure 'rocker_pin': type 'spherical': write a spherical closure as 'point'"),
        ({"limits": {"lower": "0 rad", "upper": "1 rad"}}, "closure 'rocker_pin': limits not supported on a closing"),
        ({"friction": "0 N*m"}, "closure 'rocker_pin': friction not supported on a closing"),
        ({"backlash": "0 rad"}, "closure 'rocker_pin': backlash not supported on a closing"),
        ({"motor": "drive"}, "closure 'rocker_pin': motor not supported on a closing"),
        ({"angular": [], "bearings": []}, "closure 'rocker_pin': angular, bearings not supported on a closing"),
        ({"name": "world"}, "closures[0].name: 'world' is reserved"),
        ({"name": "crank"}, "closures[0].name: 'crank' is already a body name"),
        ({"name": "crank_pin"}, "closures[0].name: 'crank_pin' is already a joint name"),
        ({"position": ["0.25", "0 m", "0 m"]}, "0.25"),
        ({"position": ["${pin_x}", "0 m", "0 m"]}, "references undeclared open parameter ${pin_x}"),
    ],
)
def test_a_closure_is_refused_by_name(four_bar: dict[str, Any], change: dict[str, Any], message: str) -> None:
    for key, value in change.items():
        four_bar["closures"][0][key] = value
        if value is None:
            del four_bar["closures"][0][key]
    assert message in _refused(four_bar)


@pytest.mark.req("DES-056")
def test_two_closures_and_a_component_share_the_name_space(four_bar: dict[str, Any]) -> None:
    second = copy.deepcopy(four_bar)
    second["closures"].append(dict(second["closures"][0]))
    assert "duplicate closure name 'rocker_pin'" in _refused(second)
    belt = {"name": "rocker_pin", "type": "belt_pulley", "part": "gt2_20t_6mm_generic"}
    belt["mechanical"] = [{"mount": "pulley_bore", "joint": "crank_pivot"}, {"mount": "belt_clamp", "body": "rocker"}]
    four_bar["components"] = [belt]
    assert "closures[0].name: 'rocker_pin' is already a component name" in _refused(four_bar)


@pytest.mark.req("DES-056")
@pytest.mark.parametrize("kind", ["revolute", "prismatic", "spherical"])
def test_no_closure_between_bodies_a_joint_joins(four_bar: dict[str, Any], kind: str) -> None:
    """Joined directly (coupler and crank), and joined through a body fixed to one of them (a plate on the coupler)."""
    four_bar["joints"][1] = {**_joint("crank_pin", kind, "crank", "coupler", ["0.10 m", "0 m", "0 m"])}
    direct = copy.deepcopy(four_bar)
    direct["closures"][0]["child"] = "crank"
    assert (
        "closures[0]: closure 'rocker_pin' between 'coupler' and 'crank': joint 'crank_pin' already joins the two"
        in _refused(direct)
    )
    four_bar["bodies"].append(_bar("plate"))
    four_bar["joints"].append(_joint("plate_mount", "fixed", "coupler", "plate", ["0 m", "0.02 m", "0 m"]))
    four_bar["closures"][0].update({"parent": "plate", "child": "crank"})
    assert "joint 'crank_pin' already joins the two (or bodies fixed to them)" in _refused(four_bar)


@pytest.mark.req("DES-056")
def test_no_closure_between_bodies_fixed_to_each_other(four_bar: dict[str, Any]) -> None:
    """Two plates fixed on the coupler, and a bracket fixed to the ground closed to the world."""
    four_bar["bodies"] += [_bar("plate"), _bar("rib"), _bar("bracket")]
    four_bar["joints"] += [
        _joint("plate_mount", "fixed", "coupler", "plate", ["0 m", "0.02 m", "0 m"]),
        _joint("rib_mount", "fixed", "plate", "rib", ["0 m", "0.02 m", "0 m"]),
        _joint("bracket_mount", "fixed", "world", "bracket", ["0 m", "-0.5 m", "0 m"]),
    ]
    for parent, child in (("coupler", "rib"), ("rib", "plate"), ("world", "bracket")):
        data = copy.deepcopy(four_bar)
        data["closures"][0].update({"parent": parent, "child": child})
        assert f"between {parent!r} and {child!r}: the two are rigidly fixed to each other" in _refused(data)


FLEXIBLE = {
    "section": {"area": "1e-4 m**2", "second_moment": "8.333333333333334e-10 m**4", "length": "0.1 m"},
    "supports": ["clamped", "free"],
}


@pytest.mark.req("DES-056")
@pytest.mark.parametrize("flexible", ["coupler", "rocker", "crank"])
def test_no_flexible_body_in_the_loop(four_bar: dict[str, Any], flexible: str) -> None:
    """An end of the closure and a body between the ends alike: the closure acts on the member's rigid root frame, so
    its beam would miss the load."""
    for body in four_bar["bodies"]:
        if body["name"] == flexible:
            body["flexible"] = FLEXIBLE
    assert f"its loop runs through flexible body {flexible!r}, whose beam would miss the loop's load" in _refused(
        four_bar
    )


@pytest.mark.req("DES-056")
def test_a_flexible_body_outside_the_loop_is_accepted(four_bar: dict[str, Any]) -> None:
    """A beam on the ground beside the linkage: no load of the loop passes through it."""
    four_bar["bodies"].append({**_bar("beam"), "flexible": FLEXIBLE})
    four_bar["joints"].append(_joint("beam_mount", "fixed", "world", "beam", ["-0.5 m", "0 m", "0 m"]))
    assert len(_model(four_bar).constraints) == 1


@pytest.mark.req("DES-056")
def test_nothing_acts_on_or_reads_a_closing_joint(four_bar: dict[str, Any]) -> None:
    """A motor's or transmission's shaft, a sensor, a load cell's reaction, a brake and a carried joint."""
    four_bar["bodies"].append({**_bar("beam"), "flexible": {**FLEXIBLE, "carries": ["rocker_pin"]}})
    four_bar["joints"].append(_joint("beam_mount", "fixed", "world", "beam", ["-0.5 m", "0 m", "0 m"]))
    belt = {"name": "belt", "type": "belt_pulley", "part": "gt2_20t_6mm_generic"}
    belt["mechanical"] = [{"mount": "pulley_bore", "joint": "rocker_pin"}, {"mount": "belt_clamp", "body": "rocker"}]
    encoder = {"name": "encoder", "type": "incremental_encoder", "part": "encoder_600ppr_generic"}
    cell = {"name": "cell", "type": "load_cell", "part": "load_cell_5kg_generic"}
    brake = {"name": "brake", "type": "brake", "part": "brake_24v_generic"}
    four_bar["components"] = [
        belt,
        {**encoder, "senses": {"joint": "rocker_pin"}},
        {**cell, "senses": {"joint_reaction": "rocker_pin"}},
        {**brake, "acts_on": {"joint": "rocker_pin"}},
    ]
    text = _refused(four_bar)
    for path in (
        "bodies[3].flexible.carries[0]",
        "components[0].mechanical[0].joint",
        "components[1].senses.joint",
        "components[2].senses.joint_reaction",
        "components[3].acts_on.joint",
    ):
        assert f"{path}: 'rocker_pin' is a loop closure" in text


# ===== The neutral constraint ===========================================


@pytest.mark.req("BLD-004", "DES-056", "DES-057")
def test_a_loop_is_emitted_as_a_constraint(four_bar: dict[str, Any]) -> None:
    """The four-bar's hinge: the pin at 0.25 m along each link (the design's lengths), both axes z, the coupler body_a.
    With the point closure, the same anchors and no axis."""
    (hinge,) = _model(four_bar).constraints
    assert isinstance(hinge, HingeConstraint)
    assert (hinge.name, hinge.body_a, hinge.body_b) == ("rocker_pin", "coupler", "rocker")
    assert hinge.anchor_a == (0.25, 0.0, 0.0)
    assert hinge.anchor_b == pytest.approx((0.25, 0.0, 0.0), abs=1e-15)
    assert hinge.axis_a == (0.0, 0.0, 1.0)
    assert hinge.axis_b == pytest.approx((0.0, 0.0, 1.0), abs=1e-15)
    four_bar["closures"][0]["type"] = "point"
    del four_bar["closures"][0]["axis"]
    (point,) = _model(four_bar).constraints
    assert isinstance(point, PointConstraint)
    assert (point.anchor_a, point.anchor_b) == (hinge.anchor_a, hinge.anchor_b)


@pytest.mark.req("BLD-004")
def test_the_place_is_carried_into_a_turned_child(four_bar: dict[str, Any]) -> None:
    """World to a free body whose frame is at p = (1, 2, 3) m turned 90 deg about x: a world point (1.1, 2.2, 3.3) is
    (0.1, 0.2, 0.3) from p, and R^T (x, y, z) = (x, z, -y), so the anchor is (0.1, 0.3, -0.2) m; the world y axis is
    -z there. A free joint holds nothing, so a body on one takes a closure to its own parent."""
    root = math.sqrt(0.5)
    four_bar["bodies"].append(_bar("swing"))
    four_bar["joints"].append(
        _joint("swing_free", "free", "world", "swing", ["1 m", "2 m", "3 m"], orientation=[root, root, 0.0, 0.0])
    )
    four_bar["closures"].append(
        {
            "name": "swing_pin",
            "type": "hinge",
            "parent": "world",
            "child": "swing",
            "position": ["1.1 m", "2.2 m", "3.3 m"],
            "axis": [0.0, 1.0, 0.0],
        }
    )
    model = _model(four_bar)
    pin = model.constraints[1]
    assert isinstance(pin, HingeConstraint)
    assert pin.body_a == "world"
    assert pin.anchor_a == (1.1, 2.2, 3.3)
    assert pin.anchor_b == pytest.approx((0.1, 0.3, -0.2), abs=1e-15)
    assert pin.axis_b == pytest.approx((0.0, 0.0, -1.0), abs=1e-15)
    assert all(gap.distance < 1e-14 and gap.angle < 1e-14 for gap in closure_gaps(model, {}))


@pytest.mark.req("BLD-004")
def test_an_open_place_leaves_the_physics_pending(four_bar: dict[str, Any]) -> None:
    four_bar["open_parameters"] = [
        {"name": "pin_x", "dimension": "[length]", "owed_by": "test", "note": "where the pin sits"}
    ]
    four_bar["closures"][0]["position"][0] = "${pin_x}"
    result = _build(four_bar)
    assert result.physics is None
    assert result.pending == ("closures[0].position[0]",)


@pytest.mark.req("BLD-004", "DES-056")
def test_a_design_without_closures_builds_as_before(four_bar: dict[str, Any]) -> None:
    """No constraint, no line of the approximation report, and no new key in the design the build result carries."""
    del four_bar["closures"]
    four_bar["bodies"] = four_bar["bodies"][:2]
    four_bar["joints"] = four_bar["joints"][:2]
    result = _build(four_bar)
    assert result.physics is not None
    assert result.physics.constraints == ()
    assert '"closures"' not in result.to_json()
    assert not any("closure" in line for line in translate(result.physics).report)
    four_bar["closures"] = []
    assert _build(four_bar).to_json() == result.to_json()


@pytest.mark.req("BLD-004", "BLD-022")
def test_closed_bodies_may_touch_at_the_pin(four_bar: dict[str, Any]) -> None:
    """Coupler and rocker overlap at their pin, as jointed links do: no overlap failure, and with a contact model the
    pair is excluded and reported, so the pin is not pushed apart. Another overlapping pair still fails."""
    four_bar["environment"]["contact"] = {
        "default": {"stiffness": "1e5 N/m", "damping": "100 N*s/m", "friction": "0.3"},
    }
    translation = translate(_model(four_bar))
    contact = translation.document["contact"]
    assert [1, 2] in contact["exclusions"]
    assert any("joined by a loop closure are excluded: coupler-rocker" in line for line in translation.report)
    del four_bar["closures"]
    with pytest.raises(BuildError, match="overlapping bodies 'coupler' and 'rocker'"):
        _build(four_bar)


# ===== The start pose ===================================================


def _run(tmp_path: Path, design: dict[str, Any], case: dict[str, Any]) -> tuple[RunResult, CoreDriver]:
    yaml = YAML(typ="safe", pure=True)
    folder = tmp_path / "designs" / str(design["name"])
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(design, stream)
    path = tmp_path / f"{case['id']}.yaml"
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(case, stream)
    services = core_services(tmp_path / "designs")
    drivers: list[CoreDriver] = []
    make = services.driver

    def driver() -> Any:
        made: Any = make()
        drivers.append(made)
        return made

    result = run_case(path, replace(services, driver=driver))
    assert len(drivers) == 1, result.score
    return result, drivers[0]


@pytest.mark.req("BLD-004", "DES-056")
def test_a_start_pose_that_leaves_the_loop_open_ends_the_run(tmp_path: Path, four_bar: dict[str, Any]) -> None:
    """Only the crank turned, by t = -90 deg: the pin's end on the coupler turns about O by t from (0.1, 0.15) m to
    (0.15, -0.1) m, so the gap is |(0.05, -0.25)| = 0.254951 m. The run ends before its first step naming the closure
    and the gap; the engine alone would have closed it by moving every body in the first step's projection."""
    case = _yaml(CASES / "F2_start_pose.yaml")
    case["initial_state"]["joints"] = case["initial_state"]["joints"][:1]
    result, driver = _run(tmp_path, four_bar, case)
    assert result.score.status == "error", result.score
    assert result.score.end_time in (None, 0.0)
    message = str(result.score.error)
    assert "closure 'rocker_pin' between 'coupler' and 'rocker'" in message
    assert "0.254951 m apart (at most 1e-06 m)" in message
    with pytest.raises(Exception, match="recording"):
        driver.recording()


@pytest.mark.req("BLD-004")
def test_the_gap_limit_is_the_drift_threshold(four_bar: dict[str, Any]) -> None:
    """The rocker turned by t alone opens the pin by 2 c sin(t / 2): 0.25 t to first order. Just under the threshold
    (ENG-024) the run may start, just over it may not; the limit is read from the run configuration, so a changed
    threshold changes it."""
    model = _model(four_bar)
    limit = float(model.run.drift_threshold_linear)
    translate(model, starts={"rocker_pivot": 0.99 * limit / 0.25})
    with pytest.raises(StartStateError, match="closure 'rocker_pin'"):
        translate(model, starts={"rocker_pivot": 1.01 * limit / 0.25})
    wider = model.model_copy(update={"run": model.run.model_copy(update={"drift_threshold_linear": 10.0 * limit})})
    translate(wider, starts={"rocker_pivot": 1.01 * limit / 0.25})


@pytest.mark.req("BLD-004")
def test_a_hinge_with_its_axes_apart_is_refused(four_bar: dict[str, Any]) -> None:
    """An axis 0.1 rad off in a hand-written neutral model (the builder's own axes always agree) is refused with the
    angle, the points together."""
    model = _model(four_bar)
    (hinge,) = model.constraints
    tilted = hinge.model_copy(update={"axis_b": (math.sin(0.1), 0.0, math.cos(0.1))})
    with pytest.raises(StartStateError, match=r"its axes are 0\.1 rad apart \(at most 1e-06 rad\)"):
        translate(model.model_copy(update={"constraints": (tilted,)}))


@pytest.mark.req("BLD-004")
def test_a_prismatic_start_moves_the_gap(four_bar: dict[str, Any]) -> None:
    """The rocker's pivot on a slide along x, no friction: started 0.03 m along, the pin is open by 0.03 m."""
    four_bar["bodies"].append(_bar("slide"))
    guide = _joint("guide", "prismatic", "world", "slide", ["0.30 m", "0 m", "0 m"])
    guide["axis"] = [1.0, 0.0, 0.0]
    four_bar["joints"][2].update({"parent": "slide"})
    four_bar["joints"][2]["placement"]["position"] = ["0 m", "0 m", "0 m"]
    four_bar["joints"].append(guide)
    model = _model(four_bar)
    (gap,) = closure_gaps(model, {"guide": 0.03})
    assert gap.distance == pytest.approx(0.03, rel=1e-12)
    assert gap.angle == 0.0
    with pytest.raises(StartStateError, match=r"its points are 0\.03 m apart"):
        translate(model, starts={"guide": 0.03})


# ===== The closure's load ===============================================


@pytest.mark.req("BLD-004", "DES-056")
def test_mounts_and_the_closure_carry_the_loops_load(tmp_path: Path) -> None:
    """Two equal bars pinned to the ground at (-w, 0) and, through a bracket fixed to the ground, at (w, 0), closed by a
    hinge at the apex (0, h): a three-hinge arch, two free angles and two rows, so nothing moves.

    Bar weight W at mid-length. Moments on the left bar about its pivot: -W w / 2 - h F_x = 0 (F the closure's force on
    it; F_y = 0 by symmetry), so F_x = -W w / (2 h), the closure's recorded force on its parent. The right bar's pivot
    gives it (-W w / (2 h), W), so the ground gives the bracket (weight W_b, pivot e above its mount, its own centre
    above it too) F = (-W w / (2 h), W + W_b) and the moment e W w / (2 h) about z. The mount's reaction is so the
    joint reaction with the loop's load in it, and the fastener check (INT-010) reads it: |F| against its rating.
    Bound: the closure's rows are met within `velocity_tolerance` (1e-9 m/s), a force of at most about
    m 1e-9 / h_step = 1e-7 N on 0.1 kg at 1 ms; 1e-6 N allows the levers here (w / h = 4 / 3)."""
    w, h, e = 0.2, 0.15, 0.05
    length, half_sine, half_cosine = 0.25, math.sqrt(0.1), math.sqrt(0.9)
    bar = {"shape": "box", "position": ["0.125 m", "0 m", "0 m"], "size": ["0.25 m", "0.01 m", "0.01 m"]}
    block = {"shape": "box", "position": ["0 m", "0.025 m", "0 m"], "size": ["0.02 m", "0.05 m", "0.02 m"]}
    bodies = [{**_bar(name), "geometry": {"kind": "primitives", "shapes": [bar]}} for name in ("left", "right")]
    bodies.append({**_bar("bracket"), "geometry": {"kind": "primitives", "shapes": [block]}})
    design = {
        "name": "arch",
        "version": "0.1.0",
        "source_hash": "unset",
        "status": "draft",
        "environment": {
            "gravity": ["0 m/s**2", "-9.81 m/s**2", "0 m/s**2"],
            "ambient_temperature": "298.15 K",
        },
        "bodies": bodies,
        "joints": [
            _joint(
                "left_pin",
                "revolute",
                "world",
                "left",
                ["-0.2 m", "0 m", "0 m"],
                orientation=[half_cosine, 0.0, 0.0, half_sine],
            ),
            _joint("bracket_mount", "fixed", "world", "bracket", ["0.2 m", "-0.05 m", "0 m"]),
            _joint(
                "right_pin",
                "revolute",
                "bracket",
                "right",
                ["0 m", "0.05 m", "0 m"],
                orientation=[half_sine, 0.0, 0.0, half_cosine],
            ),
        ],
        "closures": [
            {
                "name": "apex",
                "type": "hinge",
                "parent": "left",
                "child": "right",
                "position": ["0.25 m", "0 m", "0 m"],
                "axis": [0.0, 0.0, 1.0],
            }
        ],
    }
    case = {
        "id": "T1",
        "title": "Three-hinge arch at rest",
        "design": {"name": "arch", "version": "0.1.0"},
        "seed": 0,
        "initial_state": {"joints": []},
        "end": {"at": "0.05 s", "max_duration": "1 s"},
        "criteria": [
            {
                "name": "still",
                "check": "value",
                "quantity": "joint:left_pin.position",
                "statistic": "peak_absolute",
                "comparison": "at_most",
                "limit": "1e-9 rad",
            }
        ],
    }
    folder = tmp_path / "designs" / "arch"
    folder.mkdir(parents=True)
    rated = "schema_version: 1\nchecks:\n  - check: fastener\n    parameters:\n      ratings: {bracket_mount: 100 N}\n"
    (folder / "integrity.yaml").write_text(rated, encoding="utf-8", newline="\n")
    result, driver = _run(tmp_path, design, case)
    assert result.score.status == "pass", result.score
    density = shipped_materials()[MATERIAL].density.typ
    weight = density * length * 1e-4 * 9.81
    bracket = density * 0.02 * 0.05 * 0.02 * 9.81
    thrust = weight * w / (2.0 * h)
    series = driver.recording().recording.series
    closure = np.asarray(series["physics/constraints/force"].values)
    force = np.asarray(series["physics/joints/reaction_force"].values).reshape(len(closure), -1, 3)
    moment = np.asarray(series["physics/joints/reaction_moment"].values).reshape(len(closure), -1, 3)
    print(f"\nclosure {closure[-1]}, derived {(-thrust, 0.0)}; mount {force[-1, 1]}, {moment[-1, 1]}")
    assert closure[:, :3] == pytest.approx(np.tile([-thrust, 0.0, 0.0], (len(closure), 1)), abs=1e-6)
    assert force[:, 1] == pytest.approx(np.tile([-thrust, weight + bracket, 0.0], (len(closure), 1)), abs=1e-6)
    assert moment[:, 1, 2] == pytest.approx(np.full(len(closure), e * thrust), abs=1e-6)
    assert result.metadata is not None
    table: Any = result.metadata.integrity
    checks = [row for check in table.checks if check.check == "fastener" for row in check.rows]
    (mount,) = [row for row in checks if row.subject == "bracket_mount"]
    assert mount.value == pytest.approx(math.hypot(thrust, weight + bracket), abs=1e-6)


@pytest.mark.req("BLD-004")
def test_the_report_names_each_closure(four_bar: dict[str, Any]) -> None:
    lines = [line for line in translate(_model(four_bar)).report if "closure 'rocker_pin' (hinge)" in line]
    assert len(lines) == 1
    assert "no integrity check reads or rates the closure itself" in lines[0]
    assert "physics/constraints/force" in lines[0]


# ===== The example ======================================================


@pytest.mark.req("DES-057")
def test_the_example_suite_passes() -> None:
    """The shipped design with the shipped library: a draft with nothing open, three bodies and one hinge, and its two
    cases pass as a suite."""
    design = load_design(FOUR_BAR)
    assert design.status == "draft"
    assert design.open_parameters == []
    suite = run_suite(CASES, core_services())
    assert suite.errors == ()
    statuses = {run.score.case_id: run.score.status for run in suite.runs}
    assert statuses == {"F1": "pass", "F2": "pass"}
