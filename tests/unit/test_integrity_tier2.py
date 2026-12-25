"""Tier 2 buckling collapse (INT-029) and fastener break (INT-030): the `integrity.yaml` entries, the limits table the
party reads, the build of a breakable fastening (BLD-031) and the run's approximation lines. The party's request rule
and its oracles run in C++ (`core/integrity/tests/test_integrity_tier2.cpp`, tolerances in `docs/spec/int.md`)."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim import _core as core
from mechsim.builder.breakable import breakable_fastenings, held_composite, weld_gains
from mechsim.builder.result import BuildError
from mechsim.integrity.config import IntegrityConfig, parse_config
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.tier1 import (
    YIELD_RULE,
    Tier1Service,
    break_lines,
    breaking_load,
    limits_table,
    requests_enabled,
)
from mechsim.library.registry import default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import PhysicsModel
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_integrity_tier1 import build_of, cantilever_model, views

BLOCK_MASS = 2.0


def config(*entries: dict[str, Any]) -> IntegrityConfig:
    return parse_config({"schema_version": 1, "checks": list(entries)}, "test")


def bolted_model() -> PhysicsModel:
    """The fixed cantilever bench of the tier 1 tests plus a 2 kg block bolted to its link on the fixed joint
    `block_mount` (0.3 m along the link frame x, turned 90 deg about z), held by the fastener set `block_bolts`."""
    data = cantilever_model().model_dump(mode="json")
    link = data["bodies"][0]
    half = math.sqrt(0.5)
    block = {
        "name": "block",
        "mass": f"{BLOCK_MASS} kg",
        "com": ["0 m", "0 m", "0 m"],
        "inertia": link["inertia"],
        "material": link["material"],
        "parent": "link",
        "joint": {
            "name": "block_mount",
            "type": "fixed",
            "position": ["0.3 m", "0 m", "0 m"],
            "orientation": [half, 0.0, 0.0, half],
        },
        "shapes": [],
    }
    data["bodies"] = [*data["bodies"], block]
    data["fastenings"] = [
        {"name": "block_mount", "kind": "mount", "body_a": "link", "body_b": "block", "joint": "block_mount"},
        {"name": "block_bolts", "kind": "fastener", "body_a": "link", "body_b": "block", "joint": "block_mount"},
    ]
    return PhysicsModel.model_validate(data)


def native_with(model: PhysicsModel, payloads: dict[str, str]) -> dict[str, Any]:
    """The prepared document with each weld's build gains written into its payload entry, as the driver does."""
    document: dict[str, Any] = json.loads(prepare_model(model, None, 1e-3, payloads).model_json)
    names = [str(body.name) for body in model.bodies]
    for entry in document["payloads"]:
        entry["weld"] = weld_gains(model, names[int(entry["body"])], payloads)
    return document


# ===== Configuration ====================================================


@pytest.mark.req("INT-029", "INT-030")
def test_the_tier_2_entries_parse_and_are_no_post_run_checks() -> None:
    none = config()
    assert none.buckling_collapse() is None
    assert none.fastener_break() == {}
    assert not requests_enabled(none)
    on = config(
        {"check": "buckling_collapse", "residual_stiffness_fraction": 0.2},
        {"check": "fastener_break", "fastenings": {"a": {"breaking_load": "1.5 kN"}}},
    )
    assert on.buckling_collapse() == 0.2
    assert on.fastener_break()["a"].breaking_load == 1500.0
    assert requests_enabled(on)
    assert {check.name for check, _, _ in on.entries()} == {"strength", "deflection"}
    assert requests_enabled(config({"check": "buckling_collapse", "residual_stiffness_fraction": 0.5}))
    assert requests_enabled(config({"check": "fastener_break", "fastenings": {"a": {"breaking_load": "1 N"}}}))


@pytest.mark.req("INT-029", "INT-030")
@pytest.mark.parametrize(
    "entry",
    [
        {"check": "buckling_collapse"},
        {"check": "buckling_collapse", "residual_stiffness_fraction": 0.0},
        {"check": "buckling_collapse", "residual_stiffness_fraction": 1.0},
        {"check": "buckling_collapse", "residual_stiffness_fraction": 0.5, "tier": 1},
        {"check": "fastener_break", "fastenings": {}},
        {"check": "fastener_break", "fastenings": {"a": {}}},
        {"check": "fastener_break", "fastenings": {"a": {"breaking_load": "0 N"}}},
        {"check": "fastener_break", "fastenings": {"a": {"grade": "8.8", "size": "M5"}}},
        {
            "check": "fastener_break",
            "fastenings": {"a": {"breaking_load": "1 kN", "grade": "8.8", "size": "M5", "count": 2}},
        },
        {"check": "fastener_break", "fastenings": {"a": {"grade": "8.8", "size": "M5", "count": 0}}},
    ],
)
def test_a_malformed_tier_2_entry_is_refused(entry: dict[str, Any]) -> None:
    with pytest.raises(IntegrityError):
        config(entry)


@pytest.mark.req("INT-030")
def test_a_graded_breaking_load_is_the_catalog_ultimate_load_times_the_count() -> None:
    entries = config(
        {
            "check": "fastener_break",
            "fastenings": {"a": {"grade": "8.8", "size": "M5", "count": 4}, "b": {"breaking_load": "250 N"}},
        }
    ).fastener_break()
    ultimate = default_registry().fastener_grade("8.8", "M5").values["ultimate_load"]
    assert isinstance(ultimate, float)
    assert breaking_load("a", entries["a"]) == 4 * ultimate
    assert breaking_load("b", entries["b"]) == 250.0
    unknown = config(
        {"check": "fastener_break", "fastenings": {"c": {"grade": "8.8", "size": "M99", "count": 1}}}
    ).fastener_break()
    with pytest.raises(IntegrityError):
        breaking_load("c", unknown["c"])


# ===== Build of a breakable fastening (BLD-031) =========================


@pytest.mark.req("INT-030", "BLD-031")
def test_a_breakable_fastening_holds_its_body_free_under_world_at_its_pose() -> None:
    model = bolted_model()
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    assert welds == {"block": "link"}
    block = next(body for body in broken.bodies if body.name == "block")
    assert block.parent == "world"
    assert block.joint is not None
    assert block.joint.type == "free"
    assert block.joint.name == "block_mount"
    # The link sits at the world origin turned -90 deg about z (pendulum example), so the block's origin at 0.3 m
    # along the link's x is (0, -0.3, 0), and its frame (+90 deg in the link's) is the world's.
    assert block.joint.position == pytest.approx((0.0, -0.3, 0.0), abs=1e-15)
    assert block.joint.orientation == pytest.approx((1.0, 0.0, 0.0, 0.0), abs=1e-15)
    others = [body for body in broken.bodies if body.name != "block"]
    assert others == [body for body in model.bodies if body.name != "block"]
    assert broken.fastenings == model.fastenings
    assert breakable_fastenings(model, []) == (model, {})


@pytest.mark.req("INT-030", "BLD-031")
def test_a_fastening_that_cannot_be_built_breakable_is_a_build_error() -> None:
    model = bolted_model()
    with pytest.raises(BuildError, match="no fastening 'nothing'"):
        breakable_fastenings(model, ["nothing"])
    data = model.model_dump(mode="json")
    data["fastenings"].append(
        {"name": "link_bolts", "kind": "fastener", "body_a": "world", "body_b": "link", "joint": "pivot"}
    )
    on_world = PhysicsModel.model_validate(data)
    with pytest.raises(BuildError, match="held on the world"):
        breakable_fastenings(on_world, ["link_bolts"])
    revolute = cantilever_model("revolute").model_dump(mode="json")
    revolute["fastenings"] = [
        {"name": "link_bolts", "kind": "fastener", "body_a": "world", "body_b": "link", "joint": "pivot"}
    ]
    with pytest.raises(BuildError, match="revolute joint 'pivot'"):
        breakable_fastenings(PhysicsModel.model_validate(revolute), ["link_bolts"])


def with_child(
    model: PhysicsModel, name: str, parent: str, mass: float, offset: tuple[float, float, float]
) -> dict[str, Any]:
    data = model.model_dump(mode="json")
    block = next(body for body in data["bodies"] if body["name"] == "block")
    child = dict(block)
    child["name"] = name
    child["mass"] = f"{mass} kg"
    child["parent"] = parent
    child["joint"] = {
        "name": f"{name}_mount",
        "type": "fixed",
        "position": [f"{value} m" for value in offset],
        "orientation": [1.0, 0.0, 0.0, 0.0],
    }
    data["bodies"] = [*data["bodies"], child]
    return data


@pytest.mark.req("INT-030", "BLD-031")
def test_the_weld_is_sized_for_the_composite_the_fastening_holds() -> None:
    # Closed form: the block (2 kg, inertia I0 about its com, world-aligned frame at the reference configuration)
    # holds a 7 kg child of the same I0 whose com sits d = (0.2, 0.1, 0) from the block's com in the block frame.
    # M = 9 kg; I about the block's com (the weld point) = 2 I0 + 7 (|d|^2 E - d d^T) by the parallel axis theorem.
    # Gains: k = M w^2, c = 2 M w, K = I w^2, C = 2 I w, w = 2 pi 1000 rad/s.
    model = PhysicsModel.model_validate(with_child(bolted_model(), "load", "block", 7.0, (0.2, 0.1, 0.0)))
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    block = next(body for body in model.bodies if body.name == "block")
    i = block.inertia
    own = np.array([[i.ixx, i.ixy, i.ixz], [i.ixy, i.iyy, i.iyz], [i.ixz, i.iyz, i.izz]], dtype=np.float64)
    d = np.array([0.2, 0.1, 0.0])
    expected = 2.0 * own + 7.0 * (float(d @ d) * np.eye(3) - np.outer(d, d))
    mass, inertia, names = held_composite(broken, "block", welds)
    assert mass == pytest.approx(9.0, rel=1e-15)
    assert inertia == pytest.approx(expected, rel=1e-12, abs=1e-15)
    assert names == ("block", "load")
    w = 2.0 * math.pi * 1000.0
    gains = weld_gains(broken, "block", welds)
    assert gains["frequency"] == 1000.0
    assert gains["mass"] == pytest.approx(9.0, rel=1e-15)
    assert gains["stiffness"] == pytest.approx(9.0 * w * w, rel=1e-15)
    assert gains["damping"] == pytest.approx(18.0 * w, rel=1e-15)
    assert np.array(gains["rotational_stiffness"]).reshape(3, 3) == pytest.approx(w * w * expected, rel=1e-12)
    assert np.array(gains["rotational_damping"]).reshape(3, 3) == pytest.approx(2.0 * w * expected, rel=1e-12)
    # A body welded (a payload, or another breakable fastening's held body) to a body of the composite is in it; the
    # weld's carrier side is not.
    payload = PhysicsModel.model_validate(with_child(broken, "crate", "world", 3.0, (5.0, 0.0, 0.0)))
    loaded, _, named = held_composite(payload, "block", {**welds, "crate": "load"})
    assert loaded == pytest.approx(12.0, rel=1e-15)
    assert named == ("block", "crate", "load")
    assert held_composite(payload, "block", {**welds, "crate": "link"})[0] == pytest.approx(9.0, rel=1e-15)


@pytest.mark.req("INT-030", "BLD-031")
def test_a_payload_whose_mass_changes_sizes_the_weld_at_its_heaviest() -> None:
    # The 3 kg crate welded to the block, a fault taking it to 5 kg: the weld holds the 2 kg block and the crate at
    # its heaviest, M = 7 kg; its rotational tensor scales the crate's inertia by 5 / 3 as the engine's mass change.
    model = PhysicsModel.model_validate(with_child(bolted_model(), "crate", "world", 3.0, (0.0, -1.0, 0.0)))
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    carried = {**welds, "crate": "block"}
    assert weld_gains(broken, "block", carried)["mass"] == pytest.approx(5.0, rel=1e-15)
    assert weld_gains(broken, "block", carried, {"crate": 5.0})["mass"] == pytest.approx(7.0, rel=1e-15)
    block = next(body for body in model.bodies if body.name == "block")
    i = block.inertia
    own = np.array([[i.ixx, i.ixy, i.ixz], [i.ixy, i.iyy, i.iyz], [i.ixz, i.iyz, i.izz]], dtype=np.float64)
    # The crate (frame world-aligned like the block's) sits 1 m below the block's com along world y.
    d = np.array([0.0, -1.0, 0.0]) - np.array([0.0, -0.3, 0.0])
    expected = own + (5.0 / 3.0) * own + 5.0 * (float(d @ d) * np.eye(3) - np.outer(d, d))
    _, inertia, _ = held_composite(broken, "block", carried, {"crate": 5.0})
    assert inertia == pytest.approx(expected, rel=1e-12, abs=1e-15)
    assert weld_gains(broken, "block", {**welds, "crate": "link"}, {"crate": 5.0})["mass"] == pytest.approx(2.0)


def arm_on_post(damping: float = 0.0) -> PhysicsModel:
    """The tier 1 bench's link (1 kg) carrying its clamped aluminium arm, bolted on `arm_mount` to a post fixed to
    the world instead of to the world itself (the post takes the link's -90 deg turn, the link none on the post, so
    the arm lies along world x from the link origin and the link's com hangs 0.25 m below it)."""
    data = cantilever_model().model_dump(mode="json")
    link = data["bodies"][0]
    post = dict(link)
    post["name"] = "post"
    post["joint"] = {**link["joint"], "name": "post_fixed"}
    link["parent"] = "post"
    link["joint"] = {**link["joint"], "name": "arm_mount", "orientation": [1.0, 0.0, 0.0, 0.0]}
    data["bodies"] = [post, link]
    data["lumped_members"][0]["node_damping"] = f"{damping} N*m*s/rad"
    data["fastenings"] = [
        {"name": "arm_bolts", "kind": "fastener", "body_a": "post", "body_b": "link", "joint": "arm_mount"}
    ]
    return PhysicsModel.model_validate(data)


def arm_figures(model: PhysicsModel) -> tuple[float, np.ndarray, np.ndarray]:
    """Hand figures of the link and its arm about the link's com, in world: M, I, and the composite com's offset.
    The arm as the engine builds it: clamped root, so its massed span is [l / 2, L] (the stub is the parent's), a
    uniform bar m = rho A (L - l / 2) with m s^2 / 12 transverse and 2 rho I s axial (the segments' own terms), its
    centroid at (L + l / 2) / 2 along world x (the arm lies along world x from the link origin)."""
    link = next(body for body in model.bodies if body.name == "link")
    member = model.lumped_members[0]
    length, step = 0.8, 0.8 / 8
    span = length - 0.5 * step
    rho, area, second = 2700.0, 1e-4, float(member.section.second_moment_of_area)
    arm = rho * area * span
    turn = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    i = link.inertia
    own = turn @ np.array([[i.ixx, i.ixy, i.ixz], [i.ixy, i.iyy, i.iyz], [i.ixz, i.iyz, i.izz]]) @ turn.T
    com = turn @ np.array([float(v) for v in link.com])
    centroid = np.array([0.5 * (length + 0.5 * step), 0.0, 0.0])
    d = centroid - com
    bar = np.diag([2.0 * rho * second * span, arm * span**2 / 12.0, arm * span**2 / 12.0])
    tensor = own + bar + arm * (float(d @ d) * np.eye(3) - np.outer(d, d))
    mass = float(link.mass) + arm
    return mass, tensor, arm * d / mass


@pytest.mark.req("INT-030", "BLD-031")
def test_the_composite_holds_a_member_rooted_in_the_held_subtree() -> None:
    # Review figure: the 1 kg link alone gave M = 1.0 and missed the arm's inertia; with the arm M = 1.0 + rho A (L -
    # l / 2) = 1.2025 kg (the 1.216 kg of rho A L counts the clamped stub, which the engine gives no mass).
    model = arm_on_post()
    broken, welds = breakable_fastenings(model, ["arm_bolts"])
    mass, tensor, _ = arm_figures(model)
    composite, inertia, names = held_composite(broken, "link", welds)
    turn = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    print(
        f"link and arm: M {composite:.12g} kg (hand {mass:.12g}), I_zz {inertia[2, 2]:.12g} (hand {tensor[2, 2]:.12g})"
    )
    assert composite == pytest.approx(mass, rel=1e-12)
    assert inertia == pytest.approx(turn.T @ tensor @ turn, rel=1e-12, abs=1e-15)
    assert names == ("arm", "link")


@pytest.mark.req("INT-030", "BLD-031", "ENG-035")
def test_a_member_carried_by_a_breakable_fastening_sags_by_the_weld_static_figure() -> None:
    # Statics of the weld (K x = F): the weld point (the link's com) sags g / w^2 (k = M w^2 against the composite's
    # weight M g, the composite exact for the straight chain), and the moment M g d_x turns the link by theta = M g
    # d_x / (I_zz w^2), so every point at horizontal distance x from the weld point drops g / w^2 + theta x more
    # than on the rigid joint; the member's own elastic sag is the same in both runs (linear, theta ~ 1e-7). Node
    # damping c = 2 k / omega_1 damps the arm's first mode critically (omega_1 = (1.875 / L)^2 sqrt(E I / (rho A)));
    # after 3 s the slowest decay leaves below 1e-15 m of the transient, so the drops agree to 1e-12 m.
    flexural = 6.9e10 * 2e-9
    omega = (1.875 / 0.8) ** 2 * math.sqrt(flexural / (2700.0 * 1e-4))
    damping = 2.0 * (flexural / 0.1) / omega
    model = arm_on_post(damping)
    mass, tensor, offset = arm_figures(model)
    w = 2.0 * math.pi * 1000.0
    theta = mass * 9.81 * offset[0] / (tensor[2, 2] * w * w)
    tips = []
    for breakable in (False, True):
        payloads: dict[str, str] = {}
        built = model
        if breakable:
            built, payloads = breakable_fastenings(model, ["arm_bolts"])
        document = json.loads(prepare_model(built, None, 1e-3, payloads).model_json)
        for entry in document["payloads"]:
            entry["weld"] = weld_gains(built, "link", payloads, None, "arm_bolts")
        adapter = core.make_physics_adapter("native")
        adapter.load(core.PreparedModel(json.dumps(document), "", "1.0.0"), core.Rate(1000, 1))
        for _ in range(3000):
            adapter.step()
        bodies = adapter.outputs().bodies
        tips.append((np.asarray(bodies[1].position), np.asarray(bodies[2 + 7].position)))
    weld = tips[1][0] - tips[0][0]
    tip = tips[1][1] - tips[0][1]
    link = next(body for body in model.bodies if body.name == "link")
    point = np.array([0.0, -float(link.com[0]), 0.0])
    sag = 9.81 / (w * w)
    expected = sag + theta * (tips[0][1][0] - point[0])
    print(f"link origin drop {-weld[1]:.6e} m (derived {sag:.6e}), last node {-tip[1]:.6e} m (derived {expected:.6e})")
    assert -weld[1] == pytest.approx(sag, abs=1e-12)
    assert -tip[1] == pytest.approx(expected, abs=1e-12)


# ===== Limits table and lines ===========================================


@pytest.mark.req("INT-029")
def test_the_collapse_fraction_reaches_the_table_only_when_listed() -> None:
    model = cantilever_model()
    native = json.loads(prepare_model(model, None, 1e-3).model_json)
    off = limits_table(build_of(model), model, config({"check": "buckling"}), views(), native)
    assert "buckling_collapse" not in off["checks"]
    on = limits_table(
        build_of(model),
        model,
        config({"check": "buckling"}, {"check": "buckling_collapse", "residual_stiffness_fraction": 0.3}),
        views(),
        native,
    )
    assert on["checks"]["buckling_collapse"] == 0.3
    assert {key: value for key, value in on["checks"].items() if key != "buckling_collapse"} == off["checks"]


@pytest.mark.req("INT-030")
def test_a_breakable_fastening_reads_its_weld_and_carries_its_breaking_load() -> None:
    model = bolted_model()
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    native = native_with(broken, welds)
    entry = {"check": "fastener_break", "fastenings": {"block_bolts": {"breaking_load": "100 N"}}}
    table = limits_table(build_of(broken), broken, config(entry), views(), native)
    assert table["checks"]["fastener"] is False
    # Body 1 is the block (neutral order); its joint is the second; it is welded to the link (body 0).
    assert table["fastenings"] == [
        {"name": "block_bolts", "joint": 1, "load_limit": None, "member": None, "weld": 1, "breaking_load": 100.0}
    ]
    rated = config(
        entry, {"check": "fastener", "parameters": {"ratings": {"block_mount": "60 N", "block_bolts": "90 N"}}}
    )
    both = limits_table(build_of(broken), broken, rated, views(), native)
    # The mount holds the same welded body: it reads the weld too, and is not breakable itself.
    assert both["fastenings"] == [
        {"name": "block_mount", "joint": 1, "load_limit": 60.0, "member": None, "weld": 1},
        {"name": "block_bolts", "joint": 1, "load_limit": 90.0, "member": None, "weld": 1, "breaking_load": 100.0},
    ]


@pytest.mark.req("INT-030", "LIB-007")
def test_a_breakable_fastening_of_a_users_grade_takes_its_load_from_the_runs_catalog(tmp_path: Path) -> None:
    """Two bolts of a class the shipped table does not have, 9 kN each."""
    values = {"proof_load": "8 kN", "ultimate_load": "9 kN", "stress_area": "14.2 mm^2", "pitch": "0.8 mm"}
    part = {"name": "iso898_9_9_m5", "type": "fastener_grade", "tier": "rated", "source": "test", "values": values}
    (tmp_path / "mine.yaml").write_text(json.dumps({"types": [], "parts": [part]}), encoding="utf-8")
    model = bolted_model()
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    native = native_with(broken, welds)
    bolts = {"block_bolts": {"grade": "9.9", "size": "M5", "count": 2}}
    listed = config({"check": "fastener_break", "fastenings": bolts})
    table = limits_table(build_of(broken), broken, listed, views(), native, load_registry(CATALOG_DIR, tmp_path))
    assert table["fastenings"][0]["breaking_load"] == 18000.0
    with pytest.raises(IntegrityError, match=r"no fastener grade '9\.9' in size 'M5'"):
        limits_table(build_of(broken), broken, listed, views(), native)


@pytest.mark.req("INT-030")
def test_a_listed_fastening_that_is_not_welded_or_not_in_the_model_is_an_error() -> None:
    model = bolted_model()
    native = native_with(model, {})
    listed = config({"check": "fastener_break", "fastenings": {"block_bolts": {"breaking_load": "100 N"}}})
    with pytest.raises(IntegrityError, match="not built breakable"):
        limits_table(build_of(model), model, listed, views(), native)
    unknown = config({"check": "fastener_break", "fastenings": {"bolt": {"breaking_load": "100 N"}}})
    with pytest.raises(IntegrityError, match="no fastening 'bolt'"):
        limits_table(build_of(model), model, unknown, views(), native)


@pytest.mark.req("INT-030")
def test_the_approximation_line_states_the_weld_compliance_and_its_static_deflection() -> None:
    # The block holds nothing else, so the composite is the block: M = 2 kg, k = M w^2 with w = 2 pi 1000 rad/s:
    # 7.896e7 N/m; under the 100 N breaking load 1.27e-6 m, under the design load (no design rule: the composite's
    # weight 2 kg * 9.81 m/s^2 = 19.62 N) 2.48e-7 m = g / w^2.
    model = bolted_model()
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    native = native_with(broken, welds)
    listed = config({"check": "fastener_break", "fastenings": {"block_bolts": {"breaking_load": "100 N"}}})
    table = limits_table(build_of(broken), broken, listed, views(), native)
    w = 2.0 * math.pi * 1000.0
    stiffness = BLOCK_MASS * w**2
    (line,) = break_lines(broken, listed, table, None, native)
    assert line.startswith(
        "integrity tier 2 fastener break (INT-030): fastening 'block_bolts' built breakable: 'block' welded to 'link' "
        "in place of the rigid joint 'block_mount' by an implicit 6-DOF spring-damper at the held body's centre of mass"
    )
    assert f"composite M = 2 kg, w = 2 pi 1000 Hz: k = M w^2 = {stiffness:.6g} N/m" in line
    assert f"g / w^2 = {9.81 / w**2:.4g} m whatever M" in line
    assert f"under the design load 19.62 N: {19.62 / stiffness:.3g} m" in line
    assert f"under the breaking load 100 N: {100.0 / stiffness:.3g} m" in line
    assert "the composite is taken at the reference configuration" in line
    assert "w h = 6.28 at 1 ms" in line
    assert_plain(line)
    (designed,) = break_lines(broken, listed, table, 50.0, native)
    assert_plain(designed)
    assert designed.plain.printed() == (
        "Fastening 'block_bolts': so that the joint can break, a very stiff spring stands in for a rigid one: under "
        f"50 N that gives by {1e3 * 50.0 / stiffness:.2g} mm, and above 100 N the joint lets go. Nothing to do."
    )
    assert f"under the design load 50 N: {50.0 / stiffness:.3g} m" in designed
    bare = json.loads(prepare_model(broken, None, 1e-3, welds).model_json)
    with pytest.raises(IntegrityError, match="states no weld gains for 'block'"):
        break_lines(broken, listed, table, None, bare)


@pytest.mark.req("INT-029", "INT-030")
def test_the_setup_publishes_requests_and_names_each_rule() -> None:
    model = cantilever_model()
    native = json.loads(prepare_model(model, None, 1e-3).model_json)
    collapse = config({"check": "buckling_collapse", "residual_stiffness_fraction": 0.25})
    setup = Tier1Service(config=collapse)(build_of(model), model, native)
    assert setup is not None
    assert setup.publishes_requests
    assert any(line.startswith("integrity tier 2 buckling collapse (INT-029)") for line in setup.approximations)
    assert "r k = 0.25 k" in setup.approximations[0]
    assert_plain(setup.approximations[0])
    assert "keeps 25 % of its stiffness" in setup.approximations[0].plain.printed()
    assert_plain(YIELD_RULE)
    assert Tier1Service(config=config())(build_of(model), model, native) is None


@pytest.mark.req("INT-029")
def test_int_029() -> None:
    """A tier 2 buckling failure shall collapse the member's stiffness for the rest of the run: listed, the party's
    table carries r and the run names the rule; the request and its oracles are the C++ party's."""
    model = cantilever_model()
    native = json.loads(prepare_model(model, None, 1e-3).model_json)
    listed = config({"check": "buckling_collapse", "residual_stiffness_fraction": 0.5})
    setup = Tier1Service(config=listed)(build_of(model), model, native)
    assert setup is not None
    assert json.loads(setup.limits)["checks"]["buckling_collapse"] == 0.5


@pytest.mark.req("INT-030")
def test_int_030() -> None:
    """A tier 2 fastener break shall release that fastening's weld for the rest of the run: the listed fastening
    is built as a releasable weld, the table names it, the run states its compliance."""
    model = bolted_model()
    broken, welds = breakable_fastenings(model, ["block_bolts"])
    native = native_with(broken, welds)
    assert [(entry["body"], entry["carrier"]) for entry in native["payloads"]] == [(1, 0)]
    listed = config({"check": "fastener_break", "fastenings": {"block_bolts": {"breaking_load": "100 N"}}})
    setup = Tier1Service(config=listed)(build_of(broken), broken, native)
    assert setup is not None
    assert setup.publishes_requests
    assert json.loads(setup.limits)["fastenings"][0]["breaking_load"] == 100.0
    assert len(setup.approximations) == 1


@pytest.mark.req("INT-030", "BLD-031")
@pytest.mark.parametrize("listed", [(), (("block", "link"),), (("link", "block"),)])
def test_the_held_pair_stays_out_of_contact_once_listed(listed: tuple[tuple[str, str], ...]) -> None:
    # A fixed joint kept the pair out of contact (translate.py); the free body keeps that exclusion, once.
    data = bolted_model().model_dump(mode="json")
    data["contacts"] = {
        "default": {"stiffness": "1e5 N/m", "damping": "10 N*s/m", "friction": 0.5},
        "exclusions": [list(pair) for pair in listed],
    }
    broken, _ = breakable_fastenings(PhysicsModel.model_validate(data), ["block_bolts"])
    assert broken.contacts is not None
    pairs = [frozenset(pair) for pair in broken.contacts.exclusions]
    assert pairs == [frozenset(("block", "link"))]
