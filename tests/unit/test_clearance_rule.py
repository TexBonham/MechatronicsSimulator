"""The clearance design rule (INT-016, brief M4-B3): least distance between two bodies' shapes over their joint
ranges."""

from __future__ import annotations

import json
import math
import random
import types
from collections.abc import Sequence
from typing import Any

import numpy as np
import pytest

from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.clearance import (
    GJK_GAP_LIMIT,
    GJK_RELATIVE_TOLERANCE,
    GJK_TOLERANCE,
    Clearance,
    ClearanceParameters,
    WorldShape,
    _stalled,
    pair_size,
    separation,
)
from mechsim.integrity.rules.plugin import NOT_JUDGED, RuleInputs, RuleRow
from mechsim.integrity.rules.service import RuleResult, RulesReport, rules_for_build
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
    orientation: Sequence[float] | None = None,
) -> dict[str, Any]:
    entry: dict[str, Any] = {"name": name, "type": kind, "position": _v(position)}
    if orientation is not None:
        entry["orientation"] = [float(value) for value in orientation]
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


def _inputs(bodies: Sequence[Body], exclusions: Sequence[tuple[str, str]] = (), world_shapes: int = 0) -> RuleInputs:
    return RuleInputs((0.0, 0.0, -9.81), tuple(bodies), (), None, frozenset(), tuple(exclusions), world_shapes)


def _all_rows(
    bodies: Sequence[Body], exclusions: Sequence[tuple[str, str]] = (), world_shapes: int = 0, **parameters: Any
) -> tuple[RuleRow, ...]:
    return Clearance().evaluate(
        _inputs(bodies, exclusions, world_shapes), ClearanceParameters.model_validate(parameters)
    )


def _rows(bodies: Sequence[Body], **parameters: Any) -> dict[str, RuleRow]:
    return {row.subject: row for row in _all_rows(bodies, **parameters) if row.quantity == "clearance"}


def _not_judged(bodies: Sequence[Body], **parameters: Any) -> list[str]:
    out: list[str] = []
    for row in _all_rows(bodies, **parameters):
        if row.quantity == NOT_JUDGED:
            assert not row.flagged
            out.append(row.note)
    return out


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
    assert _not_judged(_family(), ignore=[["other", "base"]]) == [
        "clearance: base/other not judged: ignored by the design",
        "clearance: pairs joined directly by a joint not judged: 1",
        "clearance: world shapes not judged: 0",
    ]
    assert _not_judged(_family(), include_jointed=[["child", "base"]])[0] == (
        "clearance: pairs joined directly by a joint not judged: 0"
    )


@pytest.mark.req("INT-016")
def test_a_contact_exclusion_is_an_intended_contact_and_not_judged() -> None:
    # The design's contact model excludes base/other (contacts.exclusions): an intended contact, left out with a line;
    # an exclusion of a jointed pair listed under include_jointed is judged all the same (the rule's own list wins).
    rows = _rows(_family(), exclusions=[("other", "base")])
    assert sorted(rows) == ["child/other"]
    assert _not_judged(_family(), exclusions=[("other", "base")])[0] == (
        "clearance: base/other not judged: a contact exclusion of the design (contacts.exclusions), an intended contact"
    )
    listed = _rows(_family(), exclusions=[("base", "child")], include_jointed=[["child", "base"]])
    assert sorted(listed) == ["base/child", "base/other", "child/other"]
    lines = _not_judged(_family(), exclusions=[("base", "child")])
    assert lines == [
        "clearance: base/child not judged: a contact exclusion of the design (contacts.exclusions), "
        "an intended contact",
        "clearance: pairs joined directly by a joint not judged: 0",
        "clearance: world shapes not judged: 0",
    ]


@pytest.mark.req("INT-016")
def test_world_shapes_are_not_judged_and_counted() -> None:
    lines = _not_judged(_family(), world_shapes=2)
    assert lines[-1] == "clearance: world shapes not judged: 2"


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
    assert (
        _not_judged(swinging, ignore=[["hook", "frame"]])[0]
        == "clearance: frame/hook not judged: ignored by the design"
    )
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


# ===== The cylinder's support, near contact ==============================
# A cylinder's support in a direction d is the cap centre (by the sign of d . z) plus r times d's in-plane part
# normalised; with no in-plane part every point of the cap's disc is a support and the centre is the stable choice.
# The in-plane part is read from d . x and d . y, the shape's own axes, and taken as zero below 1e-14 abs(d): the
# rounding residue of an axial d is a few ulp (about 1e-15 abs(d)), and dropping a true in-plane part below the
# threshold lowers the support value by at most 1e-14 r, under the rounding of the poses themselves. After the fix
# the cylinder reads like the other kinds: GJK returns its lower bound, at most the closed form (to rounding: a few
# ulp of the coordinates' scale, the pair's size plus the distance, 1e-15 m per metre) and within the stop
# tolerance 1e-10 m + 1e-12 s below it, s the pair's size (`pair_size`).

ROUNDING = 1e-15


def _random_rotation(rng: random.Random) -> np.ndarray:
    q = np.array([rng.gauss(0.0, 1.0) for _ in range(4)])
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _shape(kind: str, rotation: np.ndarray, centre: np.ndarray, **fields: Any) -> WorldShape:
    axes = tuple((float(rotation[0, i]), float(rotation[1, i]), float(rotation[2, i])) for i in range(3))
    placed = (float(centre[0]), float(centre[1]), float(centre[2]))
    return WorldShape("body", kind, placed, (axes[0], axes[1], axes[2]), **fields)


def _within(found: float, closed: float, a: WorldShape, b: WorldShape) -> bool:
    size = pair_size(a, b)
    return closed - GJK_TOLERANCE - GJK_RELATIVE_TOLERANCE * size <= found <= closed + ROUNDING * (size + abs(closed))


@pytest.mark.req("INT-016")
def test_a_rotated_cylinder_cap_on_reads_the_closed_form() -> None:
    # Cylinder r 0.3 m, length 0.4 m, at the origin in 200 seeded orientations R. Over its cap (local z = 0.2 m), all
    # in the cylinder's frame: a sphere of 0.05 m at (0.1, 0.05, 0.7): 0.5 - 0.05 = 0.45 m; a box of half 0.25 m
    # aligned with the cylinder at (0.05, -0.1, 0.75), its face at z = 0.5 over the cap: 0.3 m; a second cylinder
    # (r 0.2 m, half length 0.2 m) on a parallel axis at (0.1, 0, 0.65), its cap at z = 0.45: 0.25 m.
    rng = random.Random(5)
    worst = 0.0
    for _ in range(200):
        rotation = _random_rotation(rng)
        cylinder = _shape("cylinder", rotation, np.zeros(3), radius=0.3, half_length=0.2)
        cases = (
            (_shape("sphere", rotation, rotation @ np.array([0.1, 0.05, 0.7]), radius=0.05), 0.45),
            (_shape("box", rotation, rotation @ np.array([0.05, -0.1, 0.75]), half=(0.25, 0.25, 0.25)), 0.3),
            (_shape("cylinder", rotation, rotation @ np.array([0.1, 0.0, 0.65]), radius=0.2, half_length=0.2), 0.25),
        )
        for other, closed in cases:
            found = separation(cylinder, other).distance
            worst = max(worst, abs(found - closed))
            assert _within(found, closed, cylinder, other), (found, closed)
    print(f"cylinder cap-on, 200 orientations x 3 kinds: worst error {worst!r} m")


@pytest.mark.req("INT-016")
def test_a_tilted_cylinder_rim_on_a_face_reads_the_closed_form() -> None:
    # Cylinder (r 0.3 m, half length 0.2 m) at height 1 m tilted by t about x over a box whose top face is z = 0: its
    # lowest point is the rim, 0.2 cos t + 0.3 sin t below the centre, so the distance is 1 - 0.2 cos t - 0.3 sin t.
    floor = _shape("box", np.eye(3), np.array([0.0, 0.0, -0.5]), half=(5.0, 5.0, 0.5))
    for tilt in (0.1, 0.6, 1.0, 1.4):
        c, s_ = math.cos(tilt), math.sin(tilt)
        rotation = np.array([[1.0, 0.0, 0.0], [0.0, c, -s_], [0.0, s_, c]])
        cylinder = _shape("cylinder", rotation, np.array([0.0, 0.0, 1.0]), radius=0.3, half_length=0.2)
        closed = 1.0 - 0.2 * c - 0.3 * s_
        found = separation(cylinder, floor).distance
        print(f"rim on a face, tilt {tilt}: closed form {closed!r} m, measured {found!r} m")
        assert _within(found, closed, cylinder, floor)


@pytest.mark.req("INT-016")
def test_two_tilted_cylinders_rim_to_rim() -> None:
    # Cylinder A (r 0.3 m, half length 0.2 m, axis z) at the origin; B is A reflected through M = c + (d / 2) n, c
    # A's rim corner (0.3, 0, 0.2) and n = (1, 0, 1) / sqrt 2 in its edge's normal cone, then turned by phi about n
    # through M (B's nearest corner M + (d / 2) n lies on that line and its normal cone still holds -n): the closest
    # points are the two corners, distance d. The whole pair then turns by a seeded random rotation. Brute force over
    # N samples of each rim circle: never below the true distance, above it by at most pi r_A / N + pi r_B / N (a
    # rim point is within an arc pi r / N of a sample and distance is 1-Lipschitz in each point).
    rng = random.Random(11)
    d = 0.05
    n = np.array([1.0, 0.0, 1.0]) / math.sqrt(2.0)
    corner = np.array([0.3, 0.0, 0.2])
    middle = corner + 0.5 * d * n
    samples = 720
    for phi in (0.0, 0.4, 1.1, 2.5):
        k = np.array([[0.0, -n[2], n[1]], [n[2], 0.0, -n[0]], [-n[1], n[0], 0.0]])
        turn = np.eye(3) + math.sin(phi) * k + (1.0 - math.cos(phi)) * (k @ k)
        world = _random_rotation(rng)
        a_rotation = world
        b_rotation = world @ turn
        b_centre = world @ (middle + turn @ middle)
        a = _shape("cylinder", a_rotation, np.zeros(3), radius=0.3, half_length=0.2)
        b = _shape("cylinder", b_rotation, b_centre, radius=0.3, half_length=0.2)
        angles = np.linspace(0.0, 2.0 * math.pi, samples, endpoint=False)
        circle = np.stack([0.3 * np.cos(angles), 0.3 * np.sin(angles), np.zeros(samples)], axis=1)
        cap = np.array([0.0, 0.0, 0.2])
        rims = np.concatenate([circle + cap, circle - cap])
        rims_a = rims @ a_rotation.T
        rims_b = rims @ b_rotation.T + b_centre
        brute = float(np.min(np.linalg.norm(rims_a[:, None, :] - rims_b[None, :, :], axis=2)))
        sampling = 2.0 * math.pi * 0.3 / samples
        found = separation(a, b).distance
        print(f"rim to rim, phi {phi}: closed form {d} m, brute force {brute!r} m, measured {found!r} m")
        assert found <= brute + ROUNDING * (pair_size(a, b) + brute)
        assert found >= brute - sampling
        assert _within(found, d, a, b)


def _boxes(size: float, gap: float) -> tuple[WorldShape, WorldShape]:
    half = (size / 2.0, size / 2.0, size / 2.0)
    first = _placed("box", (0.0, 0.0, 0.0), half=half)
    second = _placed("box", (size + gap, 0.2 * size, 0.1 * size), half=half)
    return first, second


@pytest.mark.req("INT-016")
def test_near_contact_returns_the_lower_bound_and_its_gap() -> None:
    # Two boxes of edge s face to face, gap g, the second offset sideways by (0.2 s, 0.1 s): closed form g. The stop
    # tolerance 1e-10 m + 1e-12 s cannot be met this close (the direction of v carries rounding of about 1e-16 s / g),
    # so the loop ends when abs(v) stops falling and returns its lower bound with the bounds' gap, an error only above
    # 1e-6 s. The lower bound is below the distance and abs(v) above it, so the value is within the gap below.
    for size, gap in ((1.0, 1e-7), (10.0, 1e-5)):
        a, b = _boxes(size, gap)
        found = separation(a, b)
        print(f"boxes {size} m, gap {gap} m: measured {found.distance!r} m, bounds' gap {found.gap!r} m")
        assert not found.overlap
        assert 0.0 < found.gap <= GJK_GAP_LIMIT * size
        scale = ROUNDING * (pair_size(a, b) + gap)
        assert gap - found.gap - scale <= found.distance <= gap + scale


@pytest.mark.req("INT-016")
def test_a_sweep_through_contact_is_monotone_and_never_high() -> None:
    # Gaps from 1 m down to 1e-12 m, contact and penetration, for edges of 1 m, 10 m and 0.05 m. The value never
    # exceeds max(g, 0), is within max(tolerance, gap) below it, does not rise as g falls, and `overlap` is set for
    # every g <= 0 and for no g above 1e-6 s (below it a stall that proves no separation reads as overlap).
    gaps = [10.0**-k for k in range(13)] + [0.0, -1e-12, -1e-9, -1e-6, -1e-3, -0.25]
    for size in (1.0, 10.0, 0.05):
        previous = math.inf
        tolerance = GJK_TOLERANCE + GJK_RELATIVE_TOLERANCE * pair_size(*_boxes(size, 0.0))
        for gap in gaps:
            if gap <= -size:
                continue
            found = separation(*_boxes(size, gap))
            closed = max(gap, 0.0)
            scale = ROUNDING * (2.0 * size + closed)
            assert found.distance <= closed + scale
            assert found.distance >= closed - max(tolerance, found.gap) - scale
            assert found.distance <= previous
            previous = found.distance
            if gap <= 0.0:
                assert found.overlap
            if gap > GJK_GAP_LIMIT * pair_size(*_boxes(size, gap)):
                assert not found.overlap


@pytest.mark.req("INT-016")
def test_the_rule_reports_the_bounds_gap_near_contact() -> None:
    bodies = [
        _body("left", _joint("left_mount", "fixed"), [_box((1.0, 1.0, 1.0))]),
        _body("right", _joint("right_mount", "fixed", (1.0 + 1e-7, 0.2, 0.1)), [_box((1.0, 1.0, 1.0))]),
    ]
    detail = dict(_rows(bodies)["left/right"].detail)
    assert 0.0 < detail["distance_bound_gap"] <= GJK_GAP_LIMIT * 1.5


# ===== A stall with no proven separation ==================================
# A stall whose lower bound is at or below zero proves no separation: it reads as `overlap` when abs(v), an upper bound
# on the distance, is within 1e-6 s, else an error. The cost: an open gap below about 1e-6 s that the query cannot
# resolve reads as overlap, never the other way, so the value is never read high.


def _rotated_pair(kind: str, size: float, gap: float, rotation: np.ndarray) -> tuple[WorldShape, WorldShape]:
    offset = np.array([size + gap, 0.2 * size, 0.1 * size])
    if kind == "box":
        half = (size / 2.0, size / 2.0, size / 2.0)
        return _shape("box", rotation, np.zeros(3), half=half), _shape("box", rotation, rotation @ offset, half=half)
    offset = np.array([size + gap, 0.0, 0.1 * size])
    first = _shape("cylinder", rotation, np.zeros(3), radius=size / 2.0, half_length=size / 2.0)
    return first, _shape("cylinder", rotation, rotation @ offset, radius=size / 2.0, half_length=size / 2.0)


@pytest.mark.req("INT-016")
def test_near_contact_stalls_never_error_and_never_miss_a_penetration() -> None:
    # The reviewer's sweep: edges 0.05, 1 and 10 m, 12 orientations each (the first axis-aligned, the rest seeded),
    # boxes face to face and cylinders side by side, gaps 3e-9 m to -1e-6 m: 792 queries.
    rng = np.random.default_rng(3)
    count = 0
    for size in (0.05, 1.0, 10.0):
        for trial in range(12):
            rotation = np.eye(3)
            if trial > 0:
                q = rng.normal(size=4)
                w, x, y, z = q / np.linalg.norm(q)
                rotation = np.array(
                    [
                        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
                    ]
                )
            for kind in ("box", "cylinder"):
                for gap in (3e-9, 1e-9, 5e-10, 2e-10, 1e-10, 0.0, -1e-10, -1e-9, -1e-8, -1e-7, -1e-6):
                    a, b = _rotated_pair(kind, size, gap, rotation)
                    found = separation(a, b)
                    count += 1
                    closed = max(gap, 0.0)
                    tolerance = GJK_TOLERANCE + GJK_RELATIVE_TOLERANCE * pair_size(a, b)
                    assert found.distance <= closed + ROUNDING * (pair_size(a, b) + closed)
                    if gap < -tolerance:
                        assert found.overlap
                    if found.overlap:
                        assert gap <= GJK_GAP_LIMIT * pair_size(a, b)
    assert count == 792


@pytest.mark.req("INT-016")
def test_the_named_stalls_read_as_overlap() -> None:
    # 1 m boxes 2e-10 m apart and 10 m boxes 1e-9 m apart (open gaps below 1e-6 s the query cannot resolve), and
    # 10 m cylinders side by side penetrating by 1e-9 m: all read 0 with `overlap`.
    for kind, size, gap in (("box", 1.0, 2e-10), ("box", 10.0, 1e-9), ("cylinder", 10.0, -1e-9)):
        found = separation(*_rotated_pair(kind, size, gap, np.eye(3)))
        assert found.overlap
        assert found.distance == 0.0


@pytest.mark.req("INT-016")
def test_the_stall_guard_errors_only_beyond_the_gap_limit() -> None:
    # No input found reaches the error (the sweep above, 3000 seeded random hull pairs with slivers and offsets to
    # 1e7 m): the branch stays as a guard, exercised here directly with a pair of size 1 m.
    a, b = _placed("box", (0.0, 0.0, 0.0), half=(0.5, 0.5, 0.5)), _placed("box", (2.0, 0.0, 0.0), half=(0.5, 0.5, 0.5))
    assert _stalled(a, b, -1e-9, 1e-6, 1.0, ()).overlap
    with pytest.raises(IntegrityError, match="no separation is proven"):
        _stalled(a, b, 0.0, 2e-6, 1.0, ())
    open_gap = _stalled(a, b, 0.5, 0.5 + 5e-7, 1.0, ())
    assert not open_gap.overlap
    assert open_gap.distance == 0.5
    with pytest.raises(IntegrityError, match="the bounds stay"):
        _stalled(a, b, 0.5, 0.5 + 2e-6, 1.0, ())


@pytest.mark.req("INT-016")
def test_a_not_judged_row_prints_its_note_and_writes_nulls() -> None:
    rows = _all_rows(_family(), ignore=[["other", "base"]])
    report = RulesReport(tuple(RuleResult("clearance", "INT-016", "fail", row) for row in rows))
    lines = report.lines()
    assert "clearance: base/other not judged: ignored by the design" in lines
    assert "clearance: pairs joined directly by a joint not judged: 1" in lines
    assert "clearance: world shapes not judged: 0" in lines
    assert not any("nan" in line for line in lines)
    assert report.failures() == ()
    text = json.dumps(report.to_json(), allow_nan=False)
    for entry in json.loads(text):
        if entry["quantity"] == NOT_JUDGED:
            assert entry["value"] is None
            assert entry["limit"] is None
        else:
            assert isinstance(entry["value"], float)


# ===== A flag from the between-samples bound alone =======================
# Shoulder (revolute about z over [0.2, 1.4] rad), a slide along the arm 0.5 m out (0 to 0.4 m) and a wrist (revolute
# about z over [-1, 1] rad) carry a 0.05 m sphere 0.3 m beyond the wrist; a 0.1 m cart sphere slides (-0.5 to 0.5 m)
# on a line at 1.6 m from the shoulder in the direction 0.8 rad, along that line's tangent. Closed form: the reach is
# at most 0.5 + 0.4 + 0.3 = 1.2 m, met along 0.8 rad (shoulder 0.8, wrist 0) with the cart at -0.2 m, so the least
# distance is 1.6 - 1.2 - 0.05 - 0.1 = 0.25 m. Bound: the shoulder's r_max is at most 1.25 m plus the slide's cell
# travel 0.4 m, its turn 1.2 / (n - 1) / 2; the wrist's r_max 0.35 m, its turn 2 / (n - 1) / 2.


def _three_joints() -> list[Body]:
    u = (math.cos(0.8 + math.pi / 2.0), math.sin(0.8 + math.pi / 2.0), 0.0)
    start = (1.6 * math.cos(0.8) + 0.2 * u[0], 1.6 * math.sin(0.8) + 0.2 * u[1], 0.0)
    return [
        _body("upper", _joint("shoulder", "revolute", axis=(0.0, 0.0, 1.0), limits=(0.2, 1.4)), []),
        _body("fore", _joint("extend", "prismatic", (0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.4)), [], "upper"),
        _body(
            "hand",
            _joint("wrist", "revolute", axis=(0.0, 0.0, 1.0), limits=(-1.0, 1.0)),
            [_sphere(0.05, (0.3, 0.0, 0.0))],
            "fore",
        ),
        _body(
            "cart",
            _joint(
                "cart_slide",
                "prismatic",
                start,
                (0.0, 1.0, 0.0),
                (-0.5, 0.5),
                orientation=(math.cos(0.4), 0.0, 0.0, math.sin(0.4)),
            ),
            [_sphere(0.1)],
        ),
    ]


@pytest.mark.req("INT-016")
def test_a_flag_from_the_bound_alone_says_sample_finer() -> None:
    for samples in (9, 33):
        bound = 1.65 * 1.2 / (samples - 1) / 2.0 + 0.35 * 2.0 / (samples - 1) / 2.0
        row = _rows(_three_joints(), samples_per_rotary_joint=samples, max_configurations=100000)["hand/cart"]
        print(f"three joints, {samples} samples: closed form 0.25 m, measured {row.value!r} m, bound {bound!r} m")
        assert 0.25 - bound - 1e-12 <= row.value <= 0.25 + 1e-12
    coarse = _rows(_three_joints(), samples_per_rotary_joint=9, min_clearance="0.2 m")["hand/cart"]
    assert coarse.flagged
    assert dict(coarse.detail)["sampled_distance"] >= 0.2
    assert "flagged by the between-samples bound alone" in coarse.note
    assert "samples_per_rotary_joint" in coarse.note
    fine = _rows(_three_joints(), samples_per_rotary_joint=33, max_configurations=100000, min_clearance="0.2 m")[
        "hand/cart"
    ]
    assert not fine.flagged
    tight = _rows(_three_joints(), samples_per_rotary_joint=4, min_clearance="0.3 m")["hand/cart"]
    assert tight.flagged
    assert dict(tight.detail)["sampled_distance"] < 0.3
    assert "between-samples bound alone" not in tight.note


# ===== Oracle 6: the gantry =============================================


@pytest.mark.req("INT-016")
def test_the_gantry_clearances() -> None:
    built = core_builder(prepare(G3).design)
    report = rules_for_build(built, ROOT / "designs")
    assert report is not None
    rows = sorted(
        (result for result in report.results if result.rule == "clearance" and result.row.quantity == "clearance"),
        key=lambda result: result.row.value,
    )
    skipped = [result for result in report.results if result.rule == "clearance" and result.row.quantity == NOT_JUDGED]
    hook_lines = [line for line in report.lines() if "not judged: ignored by the design" in line]
    assert "clearance: frame/hook not judged: ignored by the design" in report.lines()
    assert len(hook_lines) == 7
    assert all("hook" in line for line in hook_lines)
    assert any("pairs joined directly by a joint not judged:" in line for line in report.lines())
    assert any("world shapes not judged: 1" in line for line in report.lines())
    assert not any(result.row.flagged for result in skipped)
    for result in rows[:5]:
        print(f"gantry clearance {result.row.subject}: {result.row.value!r} m {dict(result.row.detail)}")
    subjects = {result.row.subject for result in rows}
    assert not any("hook" in subject for subject in subjects)
    assert "frame/rail_x" not in subjects
    assert len(rows) == 21
    for result in rows:
        assert not result.row.flagged
        assert result.row.value > 0.0
