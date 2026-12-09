"""The clearance design rule (INT-016, brief M4-B3): least distance between two bodies' shapes over their joint
ranges."""

from __future__ import annotations

import math
import types
from collections.abc import Sequence
from typing import Any

import pytest

from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.clearance import (
    GJK_TOLERANCE,
    Clearance,
    ClearanceParameters,
    WorldShape,
    separation,
)
from mechsim.integrity.rules.plugin import RuleInputs, RuleRow
from mechsim.integrity.rules.service import rules_for_build
from mechsim.physics.neutral import Body
from mechsim.testing.core_driver import core_builder
from mechsim.testing.runner import prepare
from mechsim.testing.schema import ROOT

G3 = ROOT / "test_cases" / "gantry" / "G3.yaml"
MATERIAL = "aluminium_6063_t5_extrusion"


def _v(values: Sequence[float], unit: str = "m") -> list[str]:
    return [f"{float(value)!r} {unit}" for value in values]


def _sphere(radius: float, at: Sequence[float] = (0.0, 0.0, 0.0)) -> dict[str, Any]:
    return {"shape": "sphere", "radius": f"{radius!r} m", "position": _v(at), "material": MATERIAL}


def _box(size: Sequence[float], at: Sequence[float] = (0.0, 0.0, 0.0)) -> dict[str, Any]:
    return {"shape": "box", "size": _v(size), "position": _v(at), "material": MATERIAL}


def _joint(
    name: str,
    kind: str,
    position: Sequence[float] = (0.0, 0.0, 0.0),
    axis: Sequence[float] = (1.0, 0.0, 0.0),
    limits: tuple[float, float] | None = None,
) -> dict[str, Any]:
    entry: dict[str, Any] = {"name": name, "type": kind, "position": _v(position)}
    if kind in ("prismatic", "revolute"):
        entry["axis"] = list(axis)
    dof: dict[str, Any] = {}
    if kind == "prismatic":
        if limits is not None:
            dof = {"lower": f"{limits[0]!r} m", "upper": f"{limits[1]!r} m"}
        entry["linear"] = [dof]
    if kind == "revolute":
        if limits is not None:
            dof = {"lower": f"{limits[0]!r} rad", "upper": f"{limits[1]!r} rad"}
        entry["angular"] = [dof]
    return entry


def _body(name: str, joint: dict[str, Any], shapes: Sequence[dict[str, Any]], parent: str = "world") -> Body:
    return Body.model_validate(
        {
            "name": name,
            "mass": "1.0 kg",
            "com": _v((0.0, 0.0, 0.0)),
            "inertia": {"ixx": "1e-3 kg*m**2", "iyy": "1e-3 kg*m**2", "izz": "1e-3 kg*m**2"},
            "material": MATERIAL,
            "parent": parent,
            "joint": joint,
            "shapes": list(shapes),
        }
    )


def _inputs(bodies: Sequence[Body]) -> RuleInputs:
    return RuleInputs((0.0, 0.0, -9.81), tuple(bodies), (), None)


def _rows(bodies: Sequence[Body], **parameters: Any) -> dict[str, RuleRow]:
    rows = Clearance().evaluate(_inputs(bodies), ClearanceParameters.model_validate(parameters))
    return {row.subject: row for row in rows}


# ===== Oracle 1: one prismatic joint ====================================
# A fixed unit box with its face at x = 0.5 m and a unit box on a slide along -x whose face starts g = 0.25 m away:
# the gap is g - q, linear in the travel q, so the least over [0, t] is g - t at q = t. Dyadic values keep g - t exact;
# the cores are polytopes, where GJK stops with the support point on the closest face and its lower bound equals the
# distance to rounding, hence 1e-12. Past contact (t > g) the boxes overlap: no depth from the cores, value 0, overlap.
# The same with spheres of radius 0.25 m (cores are points): centre distance 1.5 - q less 0.5, negative past contact,
# the penetration depth, exact while the centres stay apart.


def _slide(travel: float, shape: str = "box") -> list[Body]:
    if shape == "box":
        fixed = _box((1.0, 1.0, 1.0))
        moving = _box((1.0, 1.0, 1.0))
        start = 1.25
    else:
        fixed = _sphere(0.25)
        moving = _sphere(0.25)
        start = 1.5
    return [
        _body("wall", _joint("wall_mount", "fixed"), [fixed]),
        _body("block", _joint("slide", "prismatic", (start, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, travel)), [moving]),
    ]


@pytest.mark.req("INT-016")
def test_a_prismatic_approach_reads_the_gap_at_the_limit_exactly() -> None:
    row = _rows(_slide(0.125), min_clearance="0.2 m")["wall/block"]
    print(f"slide: closed form 0.125 m, measured {row.value!r} m")
    assert abs(row.value - 0.125) <= 1e-12
    assert row.flagged
    detail = dict(row.detail)
    assert abs(detail["slide"] - 0.125) <= 1e-12
    assert detail["between_samples_bound"] == 0.0
    assert "overlap" not in detail
    interior = _rows(_slide(0.125), samples_per_prismatic_joint=3)["wall/block"]
    assert abs(interior.value - 0.125) <= 1e-12
    assert not interior.flagged


@pytest.mark.req("INT-016")
def test_travel_past_contact_is_an_overlap_or_a_negative_depth() -> None:
    boxes = _rows(_slide(0.5))["wall/block"]
    assert boxes.value == 0.0
    assert boxes.flagged
    assert dict(boxes.detail)["overlap"] == 1.0
    assert "overlap" in boxes.note
    spheres = _rows(_slide(1.25, "sphere"))["wall/block"]
    print(f"spheres past contact: closed form -0.25 m, measured {spheres.value!r} m")
    assert abs(spheres.value - -0.25) <= 1e-12
    assert spheres.flagged
    assert "overlap" not in dict(spheres.detail)


@pytest.mark.req("INT-016")
def test_a_minimum_between_prismatic_samples_is_found_not_sampled() -> None:
    # A sphere (0.25 m) slides along x over [-1, 1] m at y = 1 m past a fixed sphere (0.25 m) at x = 0.3 m: the samples
    # are -1, 0 and 1, the least centre distance 1 m at q = 0.3 m between them, so the clearance is 1 - 0.5 = 0.5 m.
    # The swept cell's minimum is a point-to-segment distance (polytope cores): exact to rounding.
    bodies = [
        _body("post", _joint("post_mount", "fixed"), [_sphere(0.25, (0.3, 0.0, 0.0))]),
        _body("ball", _joint("slide", "prismatic", (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (-1.0, 1.0)), [_sphere(0.25)]),
    ]
    row = _rows(bodies)["post/ball"]
    print(f"mid-range slide: closed form 0.5 m, measured {row.value!r} m")
    assert abs(row.value - 0.5) <= 1e-12
    assert abs(dict(row.detail)["slide"] - 0.3) <= 1e-9


# ===== Oracles 2 and 3: revolute joints =================================
# Arm: spheres of radius 0.1 m at +-R = 1 m on an arm turning about z at the origin over [0, 1] rad, a fixed sphere of
# 0.2 m at P = 2 m in the direction 0.5 rad. The circle of radius R passes the point at least P - R away, at angle
# 0.5 rad, so the true least clearance is P - R - 0.1 - 0.2 = 0.7 m. 0.5 rad is on neither grid (2 samples: 0, 1;
# 4 samples: 0, 1/3, 2/3, 1). The bound is r_max delta / 2 with r_max = R + 0.1 (the far side of the sphere) and
# delta / 2 = 1 / (n - 1) / 2: the value lies in [true - bound, true]; the denser grid's bound is a third, so tighter.
#
# Box: a x b = 0.3 x 0.4 m turning about its centre (z) beside a wall face at x = D = 1 m. The farthest corner reaches
# a/2 cos t + b/2 sin t, at most sqrt(a^2 + b^2) / 2 = 0.25 m at t = atan(b / a) = 0.9273 rad, so the true least
# clearance is 0.75 m. Limits [0.5, 1.5] rad hold that angle strictly inside; grids of 2 (0.5, 1.5) and 5 (0.5, 0.75,
# 1, 1.25, 1.5) miss it. r_max = 0.25 m (the corners' distance from the axis), delta / 2 = 1 / (n - 1) / 2.


def _arm(samples: int) -> RuleRow:
    bodies = [
        _body("post", _joint("post_mount", "fixed"), [_sphere(0.2, (2.0 * math.cos(0.5), 2.0 * math.sin(0.5), 0.0))]),
        _body(
            "arm",
            _joint("turn", "revolute", axis=(0.0, 0.0, 1.0), limits=(0.0, 1.0)),
            [_sphere(0.1, (1.0, 0.0, 0.0)), _sphere(0.1, (-1.0, 0.0, 0.0))],
        ),
    ]
    return _rows(bodies, samples_per_rotary_joint=samples)["post/arm"]


@pytest.mark.req("INT-016")
def test_an_arm_passing_a_sphere_is_never_read_high_and_tightens_with_samples() -> None:
    true = 0.7
    values: list[float] = []
    for samples in (2, 4):
        row = _arm(samples)
        bound = 1.1 * (1.0 / (samples - 1) / 2.0)
        detail = dict(row.detail)
        print(f"arm, {samples} samples: true {true!r} m, value {row.value!r} m, bound {bound!r} m")
        assert abs(detail["between_samples_bound"] - bound) <= 1e-15
        assert row.value <= true
        assert row.value >= true - bound
        values.append(row.value)
    assert values[1] > values[0]


@pytest.mark.req("INT-016")
def test_a_box_turning_beside_a_wall_reads_at_or_below_its_true_minimum() -> None:
    a = 0.3
    b = 0.4
    true = 1.0 - math.sqrt(a * a + b * b) / 2.0
    assert not any(abs(angle - math.atan(b / a)) < 0.05 for angle in (0.5, 0.75, 1.0, 1.25, 1.5))
    for samples in (2, 5):
        bodies = [
            _body("wall", _joint("wall_mount", "fixed"), [_box((1.0, 4.0, 1.0), (1.5, 0.0, 0.0))]),
            _body("plate", _joint("turn", "revolute", axis=(0.0, 0.0, 1.0), limits=(0.5, 1.5)), [_box((a, b, 0.1))]),
        ]
        row = _rows(bodies, samples_per_rotary_joint=samples)["wall/plate"]
        bound = 0.25 * (1.0 / (samples - 1) / 2.0)
        print(f"box, {samples} samples: true {true!r} m, value {row.value!r} m, bound {bound!r} m")
        assert abs(dict(row.detail)["between_samples_bound"] - bound) <= 1e-15
        assert row.value <= true
        assert row.value >= true - bound


# ===== Oracle 4: a prismatic joint below a revolute one ==================
# An arm turns about z over [-0.5, 0.5] rad (5 samples, 0 among them); a slider runs along the arm's x over [0, 1] m
# with a 0.1 m sphere at R0 = 0.2 m; a fixed 0.2 m sphere at X = 3 m on x. True least clearance at angle 0 and travel
# 1: X - (R0 + 1) - 0.3 = 1.5 m. At the sample 0 the swept cell [0, 1] reads it exactly; the bound there is
# (r at the cell's start, R0 + 0.1, plus the travel below the joint, 1) times delta / 2 = 0.125: 1.3 x 0.125.
# Configurations: prismatic samples (0, 1, plus 1 interior: 3) times revolute samples (5) = 15.


def _arm_slider() -> list[Body]:
    return [
        _body("post", _joint("post_mount", "fixed"), [_sphere(0.2, (3.0, 0.0, 0.0))]),
        _body("arm", _joint("turn", "revolute", axis=(0.0, 0.0, 1.0), limits=(-0.5, 0.5)), []),
        _body("slider", _joint("slide", "prismatic", limits=(0.0, 1.0)), [_sphere(0.1, (0.2, 0.0, 0.0))], "arm"),
    ]


@pytest.mark.req("INT-016")
def test_a_path_of_a_prismatic_and_a_revolute_joint_samples_their_product_under_the_cap() -> None:
    row = _rows(_arm_slider(), samples_per_rotary_joint=5, samples_per_prismatic_joint=1, max_configurations=15)[
        "post/slider"
    ]
    expected = 1.5 - 1.3 * 0.125
    print(f"arm and slider: closed form {expected!r} m, measured {row.value!r} m")
    assert abs(row.value - expected) <= 1e-12
    detail = dict(row.detail)
    assert detail["turn"] == 0.0
    assert abs(detail["slide"] - 1.0) <= 1e-12
    with pytest.raises(
        IntegrityError, match="15 sampled configurations for post/slider, more than max_configurations 14"
    ):
        _rows(_arm_slider(), samples_per_rotary_joint=5, samples_per_prismatic_joint=1, max_configurations=14)


# ===== Oracle 5: exclusions and refusals ================================


def _family() -> list[Body]:
    return [
        _body("base", _joint("base_mount", "fixed"), [_box((1.0, 1.0, 1.0))]),
        _body(
            "child", _joint("slide", "prismatic", (2.0, 0.0, 0.0), limits=(0.0, 0.5)), [_box((1.0, 1.0, 1.0))], "base"
        ),
        _body("other", _joint("other_mount", "fixed", (0.0, 3.0, 0.0)), [_box((1.0, 1.0, 1.0))]),
        _body("bare", _joint("bare_mount", "fixed", (0.0, -3.0, 0.0)), []),
    ]


@pytest.mark.req("INT-016")
def test_jointed_ignored_and_shapeless_pairs_are_not_judged_unless_listed() -> None:
    rows = _rows(_family())
    assert sorted(rows) == ["base/other", "child/other"]
    listed = _rows(_family(), include_jointed=[["child", "base"]])
    assert sorted(listed) == ["base/child", "base/other", "child/other"]
    assert abs(listed["base/child"].value - 1.0) <= 1e-12
    ignored = _rows(_family(), ignore=[["other", "base"]])
    assert sorted(ignored) == ["child/other"]


@pytest.mark.req("INT-016")
def test_a_mesh_shape_is_an_error_naming_the_body() -> None:
    mesh = _family()[0].model_copy(update={"shapes": (types.SimpleNamespace(shape="mesh"),)})
    with pytest.raises(IntegrityError, match="body 'base' has a mesh shape, outside the v1 contact scope"):
        Clearance().evaluate(_inputs([mesh, *_family()[1:]]), ClearanceParameters())


@pytest.mark.req("INT-016")
def test_parameter_and_path_errors_name_what_is_wrong() -> None:
    with pytest.raises(IntegrityError, match="ignore names 'nowhere'"):
        _rows(_family(), ignore=[["nowhere", "base"]])
    with pytest.raises(IntegrityError, match="include_jointed lists 'base' and 'other', which no joint joins"):
        _rows(_family(), include_jointed=[["base", "other"]])
    with pytest.raises(IntegrityError, match="pairs 'base' with itself"):
        _rows(_family(), ignore=[["base", "base"]])
    swinging = [
        _body("frame", _joint("frame_mount", "fixed"), [_box((1.0, 1.0, 1.0))]),
        _body("hook", _joint("swing", "spherical", (0.0, 0.0, -2.0)), [_box((0.1, 0.1, 0.1))]),
    ]
    with pytest.raises(IntegrityError, match="joint 'swing' \\(spherical\\) on the path between 'frame' and 'hook'"):
        _rows(swinging)
    assert _rows(swinging, ignore=[["hook", "frame"]]) == {}
    open_slide = [
        _body("frame", _joint("frame_mount", "fixed"), [_box((1.0, 1.0, 1.0))]),
        _body("cart", _joint("slide", "prismatic", (2.0, 0.0, 0.0)), [_box((1.0, 1.0, 1.0))]),
    ]
    with pytest.raises(IntegrityError, match=r"prismatic joint 'slide' on the path .* not limited on both sides"):
        _rows(open_slide)


@pytest.mark.req("INT-016")
def test_an_unlimited_revolute_joint_is_sampled_over_the_whole_turn() -> None:
    # A 0.1 m sphere at R = 1 m on a continuous arm, a fixed 0.2 m sphere at 2 m in direction 0.5 rad: true 0.7 m.
    # Grid 2 pi / n, the turn to the nearest sample pi / n: bound 1.1 pi / n.
    bodies = [
        _body("post", _joint("post_mount", "fixed"), [_sphere(0.2, (2.0 * math.cos(0.5), 2.0 * math.sin(0.5), 0.0))]),
        _body("arm", _joint("spin", "revolute", axis=(0.0, 0.0, 1.0)), [_sphere(0.1, (1.0, 0.0, 0.0))]),
    ]
    row = _rows(bodies, samples_per_rotary_joint=8)["post/arm"]
    bound = 1.1 * math.pi / 8
    assert abs(dict(row.detail)["between_samples_bound"] - bound) <= 1e-15
    assert 0.7 - bound <= row.value <= 0.7


# ===== The distance query ================================================
# Closed forms for the shipped kinds, each from the geometry: two unit boxes 0.5 m apart face to face; a sphere of
# 0.25 m 1 m above a box's top face; a cylinder (radius 0.1 m, length 0.4 m, along z) beside a sphere on its side
# 0.5 m from the axis: 0.5 - 0.1 - 0.05; a capsule's cap under a sphere; a hull tetrahedron's vertex under a box.
# The cylinder is curved: GJK stops within GJK_TOLERANCE and returns its lower bound, so the value is at most the
# closed form and within the tolerance of it.


def _placed(kind: str, centre: Sequence[float], **fields: Any) -> WorldShape:
    axes = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    return WorldShape("body", kind, (centre[0], centre[1], centre[2]), axes, **fields)


@pytest.mark.req("INT-016")
def test_the_distance_query_meets_closed_forms_for_every_shipped_kind() -> None:
    unit = (0.5, 0.5, 0.5)
    box_box = separation(_placed("box", (0.0, 0.0, 0.0), half=unit), _placed("box", (1.5, 0.0, 0.0), half=unit))
    assert abs(box_box.distance - 0.5) <= 1e-12
    sphere_box = separation(
        _placed("sphere", (0.2, 0.1, 1.75), radius=0.25), _placed("box", (0.0, 0.0, 0.0), half=unit)
    )
    assert abs(sphere_box.distance - 1.0) <= 1e-12
    cylinder = _placed("cylinder", (0.0, 0.0, 0.0), radius=0.1, half_length=0.2)
    side = separation(cylinder, _placed("sphere", (0.3, 0.4, 0.05), radius=0.05))
    print(f"cylinder-sphere: closed form 0.35 m, measured {side.distance!r} m")
    assert 0.35 - GJK_TOLERANCE <= side.distance <= 0.35 + 1e-15
    capsule = separation(
        _placed("capsule", (0.0, 0.0, 0.0), radius=0.1, half_length=0.3), _placed("sphere", (0.0, 0.0, 1.0), radius=0.1)
    )
    assert abs(capsule.distance - 0.5) <= 1e-12
    tetra = ((0.0, 0.0, -1.0), (1.0, 0.0, -2.0), (0.0, 1.0, -2.0), (0.0, 0.0, -3.0))
    hull = separation(
        _placed("convex_hull", (0.0, 0.0, -2.0), vertices=tetra), _placed("box", (0.0, 0.0, 0.0), half=unit)
    )
    assert abs(hull.distance - 0.5) <= 1e-12
    inside = separation(_placed("box", (0.0, 0.0, 0.0), half=unit), _placed("box", (0.25, 0.0, 0.0), half=unit))
    assert inside.overlap
    assert inside.distance == 0.0


# ===== Oracle 6: the gantry =============================================


@pytest.mark.req("INT-016")
def test_the_gantry_clearances() -> None:
    built = core_builder(prepare(G3).design)
    report = rules_for_build(built, ROOT / "designs")
    assert report is not None
    rows = sorted(
        (result for result in report.results if result.rule == "clearance"), key=lambda result: result.row.value
    )
    for result in rows[:5]:
        print(f"gantry clearance {result.row.subject}: {result.row.value!r} m {dict(result.row.detail)}")
    subjects = {result.row.subject for result in rows}
    assert not any("hook" in subject for subject in subjects)
    assert "frame/rail_x" not in subjects
    assert len(rows) == 21
    for result in rows:
        assert not result.row.flagged
        assert result.row.value > 0.0
