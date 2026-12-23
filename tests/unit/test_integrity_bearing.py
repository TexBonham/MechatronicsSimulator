"""Bearing life check rules (INT-013), the bearing and fastener grade catalog data (LIB-038, LIB-039), the joints'
bearing declarations (DES-054) and the fastener check's grade ratings (INT-010)."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from ruamel.yaml import YAML

from mechsim.design.schema import DesignError, load_design
from mechsim.integrity.checks.bearing import (
    AXIAL_FLAG,
    LIFE_FLAG,
    NOT_EVALUATED,
    STATIC_FLAG,
    STATIC_NOT_EVALUATED,
    Bearing,
    BearingParameters,
    _pseudo_inverse,
    equivalent_load,
    equivalent_loads,
    shares,
    static_loads,
)
from mechsim.integrity.checks.fastener import Fastener, FastenerGrade, FastenerParameters, rating
from mechsim.integrity.config import parse_config
from mechsim.integrity.inputs import JOINT_POSITIONS, REACTION_FORCE, REACTION_MOMENT, bearing_sets
from mechsim.integrity.plugin import BearingPart, BearingSet, CheckResult, IntegrityError, JointLoads, RunInputs
from mechsim.library.registry import RegistryError, default_registry, fastener_grade_name
from mechsim.library.schema import CatalogPart, ComponentType, PartEntry
from mechsim.testing.schema import ROOT

PART = BearingPart("part", 1000.0, 600.0)
GANTRY = ROOT / "designs" / "gantry" / "design.yaml"


def single(
    force: np.ndarray,
    coordinate: np.ndarray,
    part: BearingPart = PART,
    joint_type: str = "revolute",
    moment: np.ndarray | None = None,
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0),
    turns: float = 1.0,
) -> BearingSet:
    rows = coordinate.shape[0]
    if moment is None:
        moment = np.zeros((rows, 3))
    return BearingSet(
        joint="j",
        joint_type=joint_type,  # type: ignore[arg-type]
        axis=(0.0, 0.0, 1.0),
        names=("b",),
        parts=(part,),
        positions=np.zeros((1, 3)),
        axes=np.array([axis]),
        turns=(turns,),
        force=force,
        moment=moment,
        coordinate=coordinate,
    )


def run(bearings: BearingSet, parameters: BearingParameters | None = None, factor: float = 1.0) -> CheckResult:
    rows = bearings.coordinate.shape[0]
    inputs = RunInputs(
        times=np.arange(rows) * 0.01,
        members=(),
        materials={},
        temperature=298.15,
        load_factor=factor,
        bearings=(bearings,),
    )
    if parameters is None:
        parameters = BearingParameters()
    return Bearing().evaluate(inputs, parameters, 1)


def row(result: CheckResult, quantity: str) -> Any:
    (found,) = [item for item in result.rows if item.quantity == quantity]
    return found


def radial(load: float, rows: int) -> np.ndarray:
    force = np.zeros((rows, 3))
    force[:, 0] = load
    return force


# ===== Check rules ==========================================================


@pytest.mark.req("INT-013")
def test_a_bearing_that_never_moves_has_no_life_row_value_and_a_note() -> None:
    result = run(single(radial(100.0, 4), np.zeros(4)))
    life = row(result, "bearing_life")
    assert math.isnan(life.value)
    assert life.flags == (NOT_EVALUATED,)
    assert any("does not move" in note for note in result.notes)
    static = row(result, "bearing_static_load")
    assert static.value == 100.0
    assert static.margin.min == pytest.approx(6.0, rel=1e-15)


@pytest.mark.req("INT-013")
def test_an_unloaded_moving_bearing_has_an_unbounded_life_and_static_safety() -> None:
    result = run(single(np.zeros((3, 3)), np.array([0.0, 1.0, 2.0])))
    assert row(result, "bearing_life").value == math.inf
    assert row(result, "bearing_static_load").margin.min == math.inf


@pytest.mark.req("INT-013")
def test_equivalent_load_is_none_without_motion_and_ignores_load_in_unmoved_samples() -> None:
    assert equivalent_load(np.array([5.0, 7.0]), np.zeros(2), 3.0) is None
    # Sample 0 (no revolutions) carries 1e6 N and does not count.
    value = equivalent_load(np.array([1.0e6, 2.0, 2.0]), np.array([0.0, 1.0, 1.0]), 3.0)
    assert value == pytest.approx(2.0, rel=1e-15)


@pytest.mark.req("INT-013")
def test_minimum_repetitions_and_static_safety_flag_their_rows() -> None:
    # P = 500 N, C = 1000 N: L10 = 8e6 revolutions over 1 revolution of travel; s0 = 600 / 500 = 1.2.
    bearings = single(radial(500.0, 2), np.array([0.0, 2.0 * math.pi]))
    plain = run(bearings)
    assert row(plain, "bearing_life").flags == ()
    assert row(plain, "bearing_life").limit is None
    flagged = run(bearings, BearingParameters(minimum_repetitions=9.0e6, minimum_static_safety=1.5))
    life = row(flagged, "bearing_life")
    assert life.flags == (LIFE_FLAG,)
    assert life.limit == pytest.approx(9.0e6, rel=1e-15)
    assert row(flagged, "bearing_static_load").flags == (STATIC_FLAG,)
    passing = run(bearings, BearingParameters(minimum_repetitions=8.0e6, minimum_static_safety=1.2))
    assert row(passing, "bearing_life").flags == ()
    assert row(passing, "bearing_static_load").flags == ()


@pytest.mark.req("INT-013", "INT-019")
def test_the_design_load_factor_scales_every_bearing_load() -> None:
    bearings = single(radial(100.0, 2), np.array([0.0, 2.0 * math.pi]))
    result = run(bearings, factor=1.15)
    assert dict(row(result, "bearing_life").detail)["equivalent_load"] == pytest.approx(115.0, rel=1e-15)
    assert row(result, "bearing_static_load").value == pytest.approx(115.0, rel=1e-15)


@pytest.mark.req("INT-013")
def test_axial_share_counts_with_the_part_y_factor_and_x_equal_to_one() -> None:
    # Force (3, 0, 4) on a bearing about z: radial 3, axial 4; Y = 0.5 gives P = 3 + 2 = 5; Y = 0 gives 3.
    force = np.tile([3.0, 0.0, 4.0], (2, 1))
    coordinate = np.array([0.0, 1.0])
    with_y = run(single(force, coordinate, BearingPart("y", 1000.0, 600.0, axial_factor=0.5)))
    assert row(with_y, "bearing_static_load").value == pytest.approx(5.0, rel=1e-15)
    without = run(single(force, coordinate))
    assert row(without, "bearing_static_load").value == pytest.approx(3.0, rel=1e-15)


@pytest.mark.req("INT-013")
def test_revolutions_follow_the_joint_coordinate_and_the_declared_ratio() -> None:
    # Revolute: |delta angle| / (2 pi) times turns_per_joint_turn, back-and-forth travel counted both ways.
    coordinate = np.array([0.0, 2.0 * math.pi, 0.0])
    result = run(single(radial(10.0, 3), coordinate, turns=2.5))
    assert dict(row(result, "bearing_life").detail)["run_motion"] == pytest.approx(5.0, rel=1e-15)


@pytest.mark.req("INT-013")
def test_a_prismatic_rolling_bearing_turns_by_travel_over_pi_d_and_a_guide_is_rated_in_distance() -> None:
    travel = np.array([0.0, 0.3, 0.1])
    wheel = BearingPart("wheel", 1000.0, 600.0, rolling_diameter=0.02)
    rolled = run(single(radial(10.0, 3), travel, wheel, "prismatic", axis=(0.0, 1.0, 0.0)))
    assert dict(row(rolled, "bearing_life").detail)["run_motion"] == pytest.approx(0.5 / (math.pi * 0.02), rel=1e-14)
    guide = BearingPart("guide", 1000.0, 600.0, rating_distance=50_000.0)
    rated = run(single(radial(500.0, 3), travel, guide, "prismatic", axis=(0.0, 1.0, 0.0)))
    life = row(rated, "bearing_life")
    # L = (C / P)^3 x 50 km = 8 x 50 km = 400 km over 0.5 m of travel: 8e5 repetitions.
    assert life.value == pytest.approx(400_000.0, rel=1e-14)
    assert dict(life.detail)["repetitions"] == pytest.approx(8.0e5, rel=1e-14)


@pytest.mark.req("INT-013")
def test_one_bearing_takes_the_whole_force_and_its_unshared_moment_is_noted() -> None:
    moment = np.tile([0.0, 2.0, 0.0], (2, 1))
    wheel = BearingPart("wheel", 1000.0, 600.0, rolling_diameter=0.02)
    bearings = single(
        np.tile([0.0, 7.0, 0.0], (2, 1)), np.array([0.0, 1.0]), wheel, joint_type="prismatic", moment=moment
    )
    forces, residual = shares(bearings)
    assert forces[0][0] == pytest.approx([0.0, 7.0, 0.0], abs=1e-12)
    assert residual[0, 3:] == pytest.approx([0.0, 2.0, 0.0], abs=1e-12)
    result = run(bearings)
    assert any("not shared" in note for note in result.notes)


def _reference_shares(bearings: BearingSet) -> tuple[np.ndarray, np.ndarray, int]:
    """The rule of the check's header solved on its full 6 x 6 plate stiffness with LAPACK's pseudo-inverse: every
    bearing's force, the unshared load, and the stiffness's rank."""
    axis = np.array(bearings.axis)
    centroid = bearings.positions.mean(axis=0)
    free = np.outer(axis, axis)
    projection = np.eye(3)
    force, moment = bearings.force, bearings.moment
    if bearings.joint_type == "prismatic":
        projection = np.eye(3) - free
        force = force @ projection
    else:
        moment = moment - moment @ free
    load = np.hstack((force, moment - np.cross(centroid, force)))
    maps = [np.hstack((np.eye(3), -np.cross(np.eye(3), point))) for point in bearings.positions - centroid]
    stiffness = sum(one.T @ projection @ one for one in maps)
    solution = load @ np.linalg.pinv(stiffness, rcond=1e-12, hermitian=True).T
    rank = int(np.linalg.matrix_rank(stiffness, tol=1e-9, hermitian=True))
    return np.array([solution @ (projection @ one).T for one in maps]), load - solution @ stiffness.T, rank


X, Y, Z = (np.array(row) for row in np.eye(3))
LAYOUTS = {
    "one bearing": ([0.7 * X + 0.2 * Y], 3, 2),
    "along the axis": ([-0.5 * Z, 0.3 * Z, 0.8 * Z], 5, 4),
    "on a line across the axis": ([-0.6 * X, 0.4 * X, X], 5, 3),
    "on a slanted line": ([-0.5 * (X + Z), 0.5 * (X + Z)], 5, 4),
    "in a plane across the axis": ([X, Y, -X, -0.5 * Y], 6, 3),
    "in a plane along the axis": ([X, Z, -X, -0.5 * Z], 6, 5),
    "spread": ([X, Y, Z, -X - Y], 6, 5),
}


@pytest.mark.req("INT-013", "INV-023")
@pytest.mark.parametrize("joint_type", ["revolute", "prismatic"])
@pytest.mark.parametrize("name", sorted(LAYOUTS))
def test_every_layout_shares_its_load_as_the_minimum_norm_plate_solution(name: str, joint_type: str) -> None:
    """Every rank a layout can have, each in the axis frame and turned off it, against LAPACK's pseudo-inverse of the
    full plate stiffness, the check's solve before brief M6-D2 (the oracle here; its rounding follows the CPU, so the
    check does not use it). The ranks counted by hand: the plate's translations (three, two on a prismatic joint) plus
    the turns that move some bearing in a resisted direction (e_j x p_i off the free axis). The bearings lie 0.3 m to
    1.5 m apart, so every eigenvalue that carries is above 0.1 and at most n + sum p^2 < 10: a pseudo-inverse
    solution's relative error is under a few hundred eps, 1e-12 leaves a decade over that, on loads of at most 100."""
    points, revolute_rank, prismatic_rank = LAYOUTS[name]
    generator = np.random.default_rng(7)
    turned = np.linalg.qr(generator.standard_normal((3, 3)))[0]
    for frame in (np.eye(3), turned):
        axis = frame @ Z
        positions = np.array([frame @ point for point in points]) + np.array([0.1, -0.2, 0.3])
        count = len(points)
        bearings = BearingSet(
            joint="j",
            joint_type=joint_type,  # type: ignore[arg-type]
            axis=(float(axis[0]), float(axis[1]), float(axis[2])),
            names=tuple(f"b{index}" for index in range(count)),
            parts=(PART,) * count,
            positions=positions,
            axes=np.tile(axis, (count, 1)),
            turns=(1.0,) * count,
            force=generator.uniform(-100.0, 100.0, (5, 3)),
            moment=generator.uniform(-100.0, 100.0, (5, 3)),
            coordinate=np.zeros(5),
        )
        expected, unshared, rank = _reference_shares(bearings)
        assert rank == {"revolute": revolute_rank, "prismatic": prismatic_rank}[joint_type]
        forces, residual = shares(bearings)
        worst = max(float(np.max(np.abs(np.array(forces) - expected))), float(np.max(np.abs(residual - unshared))))
        print(f"INT-013 {name}, {joint_type}: rank {rank}, largest difference {worst!r} N or N m, bound 1e-10")
        assert worst <= 1e-12 * 100.0


@pytest.mark.req("INT-013")
def test_a_layout_with_no_eigenvalues_is_an_error() -> None:
    with pytest.raises(IntegrityError, match="no eigenvalues"):
        _pseudo_inverse([[1.0, math.nan, 0.0], [math.nan, 1.0, 0.0], [0.0, 0.0, 1.0]], 1.0)


@pytest.mark.req("INT-013")
def test_the_pseudo_inverse_drops_an_eigenvalue_at_the_rank_tolerance_and_keeps_one_above_it() -> None:
    kept = _pseudo_inverse([[4.0, 0.0, 0.0], [0.0, 8e-12, 0.0], [0.0, 0.0, 2e-12]], 4.0)
    assert kept == [[0.25, 0.0, 0.0], [0.0, 1.0 / 8e-12, 0.0], [0.0, 0.0, 0.0]]


@pytest.mark.req("INT-013")
def test_a_prismatic_joint_shares_no_force_along_its_travel_axis() -> None:
    bearings = single(np.tile([1.0, 2.0, 9.0], (1, 1)), np.zeros(1), joint_type="prismatic")
    forces, _ = shares(bearings)
    assert forces[0][0] == pytest.approx([1.0, 2.0, 0.0], abs=1e-12)


@pytest.mark.req("INT-013")
def test_a_revolute_joint_leaves_the_moment_about_its_axis_to_the_drive() -> None:
    # Two bearings on the shaft at z = +-s: a moment M about x is a radial couple +-M / (2 s) along y; the torque
    # about z (the axis) is free and shares nothing.
    s = 0.02
    bearings = BearingSet(
        joint="shaft",
        joint_type="revolute",
        axis=(0.0, 0.0, 1.0),
        names=("lower", "upper"),
        parts=(PART, PART),
        positions=np.array([[0.0, 0.0, -s], [0.0, 0.0, s]]),
        axes=np.tile([0.0, 0.0, 1.0], (2, 1)),
        turns=(1.0, 1.0),
        force=np.zeros((1, 3)),
        moment=np.array([[3.0, 0.0, 50.0]]),
        coordinate=np.zeros(1),
    )
    forces, residual = shares(bearings)
    # Collinear bearings along u at s_i: share M_perp s_i / sum s_j^2 normal to M and u (the brief's rule).
    assert forces[0][0] == pytest.approx([0.0, 3.0 / (2.0 * s), 0.0], abs=1e-9)
    assert forces[1][0] == pytest.approx([0.0, -3.0 / (2.0 * s), 0.0], abs=1e-9)
    assert float(np.max(np.abs(residual))) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.req("INT-013")
def test_the_moment_is_taken_about_the_bearings_centroid() -> None:
    # One bearing at (0, 0, 1) under a force (0, 5, 0) applied about the child origin with no moment: about the
    # bearing, M_c = M_o - c x F = -(0, 0, 1) x (0, 5, 0) = (5, 0, 0); it is not a share, it is noted.
    bearings = BearingSet(
        joint="j",
        joint_type="prismatic",
        axis=(1.0, 0.0, 0.0),
        names=("b",),
        parts=(PART,),
        positions=np.array([[0.0, 0.0, 1.0]]),
        axes=np.array([[0.0, 0.0, 1.0]]),
        turns=(1.0,),
        force=np.array([[0.0, 5.0, 0.0]]),
        moment=np.zeros((1, 3)),
        coordinate=np.zeros(1),
    )
    forces, residual = shares(bearings)
    assert forces[0][0] == pytest.approx([0.0, 5.0, 0.0], abs=1e-12)
    assert residual[0, 3:] == pytest.approx([5.0, 0.0, 0.0], abs=1e-12)


@pytest.mark.req("INT-013")
def test_a_prismatic_joint_drops_its_axial_force_at_the_joint_origin_before_moving_to_the_centroid() -> None:
    # Prismatic joint along x, bearings at (+-0.05, 0.2, 0): centroid c = (0, 0.2, 0). A purely axial reaction
    # F = (100, 0, 0) at the joint origin with no moment is travel: removed at the origin it leaves no force and no
    # moment, so every bearing carries 0. Moving it to c first would make M_c = -c x F = (0, 0, 20) N m, shared as
    # +-20 / (2 x 0.05) = +-200 N along y: the drive force wrongly loading the bearings.
    bearings = BearingSet(
        joint="slide",
        joint_type="prismatic",
        axis=(1.0, 0.0, 0.0),
        names=("left", "right"),
        parts=(PART, PART),
        positions=np.array([[-0.05, 0.2, 0.0], [0.05, 0.2, 0.0]]),
        axes=np.tile([0.0, 0.0, 1.0], (2, 1)),
        turns=(1.0, 1.0),
        force=np.array([[100.0, 0.0, 0.0]]),
        moment=np.zeros((1, 3)),
        coordinate=np.zeros(1),
    )
    forces, residual = shares(bearings)
    for share in forces:
        assert share[0] == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)
    assert residual[0] == pytest.approx(np.zeros(6), abs=1e-12)


@pytest.mark.req("INT-013")
def test_a_revolute_joint_drops_its_axial_moment_at_the_joint_origin_and_shares_the_rest_by_statics() -> None:
    # Revolute joint about z, bearings at (0.1, 0, 0) and (0.3, 0, 0), F_y = 10 N at the origin, no moment. Statics of
    # the two supports: f_1 + f_2 = 10 and the moment about z at the origin 0.1 f_1 + 0.3 f_2 = 0, so f_2 = -5 N and
    # f_1 = 15 N. The free moment about z is removed at the origin (here 0); about the centroid c = (0.2, 0, 0) the
    # load has M_c = -c x F = (0, 0, -2) N m, which the off-axis bearings must carry. Dropping the axial component of
    # M_c instead would give 5 and 5.
    bearings = BearingSet(
        joint="turntable",
        joint_type="revolute",
        axis=(0.0, 0.0, 1.0),
        names=("inner", "outer"),
        parts=(PART, PART),
        positions=np.array([[0.1, 0.0, 0.0], [0.3, 0.0, 0.0]]),
        axes=np.tile([0.0, 0.0, 1.0], (2, 1)),
        turns=(1.0, 1.0),
        force=np.array([[0.0, 10.0, 0.0]]),
        moment=np.zeros((1, 3)),
        coordinate=np.zeros(1),
    )
    forces, residual = shares(bearings)
    assert forces[0][0] == pytest.approx([0.0, 15.0, 0.0], abs=1e-12)
    assert forces[1][0] == pytest.approx([0.0, -5.0, 0.0], abs=1e-12)
    assert residual[0] == pytest.approx(np.zeros(6), abs=1e-12)


SCHAEFFLER = "schaeffler_625_2z"


def _catalog_part(name: str) -> BearingPart:
    found = default_registry().part(name)
    table = tuple((point.ratio, point.e, point.x, point.y) for point in found.load_factor_table or ())
    return BearingPart.from_values(name, found.values, table)


def _loads(part: BearingPart, radial_load: float, axial_load: float) -> float:
    (value,) = equivalent_loads(np.array([[radial_load, 0.0, axial_load]]), np.array([0.0, 0.0, 1.0]), part)
    return float(value)


@pytest.mark.req("INT-013", "LIB-038")
def test_the_factor_table_gives_the_iso_281_equivalent_load_of_the_shipped_ball_bearing() -> None:
    # Schaeffler 625-2Z: C0r = 671 N, f0 = 12.4; table (CN) rows f0 Fa / C0r -> (e, X, Y): 0.9 -> (0.28, 0.56, 1.58),
    # 1.6 -> (0.32, 0.56, 1.4). P = Fr at Fa / Fr <= e, else X Fr + Y Fa.
    part = _catalog_part(SCHAEFFLER)
    # F_a = 0: P = F_r, as without a table.
    assert _loads(part, 80.0, 0.0) == 80.0
    # Tabulated row 0.9: F_a = 0.9 x 671 / 12.4 = 48.70 N. With F_r = 200 N, F_a / F_r = 0.2435 <= 0.28: P = F_r.
    tabulated = 0.9 * 671.0 / 12.4
    assert _loads(part, 200.0, tabulated) == 200.0
    # With F_r = 100 N, F_a / F_r = 0.487 > 0.28: P = 0.56 x 100 + 1.58 x 48.70 = 132.95 N (the row's own numbers).
    assert _loads(part, 100.0, tabulated) == pytest.approx(0.56 * 100.0 + 1.58 * tabulated, rel=1e-15)
    # Interpolated, f0 Fa / C0r = 1.25 (half way between 0.9 and 1.6): e = 0.30, X = 0.56, Y = 1.58 - 0.18 / 2 = 1.49;
    # F_a = 1.25 x 671 / 12.4 = 67.64 N, F_r = 100 N: F_a / F_r = 0.676 > 0.30, P = 56 + 1.49 x 67.64 = 156.785 N.
    between = 1.25 * 671.0 / 12.4
    assert _loads(part, 100.0, between) == pytest.approx(56.0 + 1.49 * between, rel=1e-14)
    assert 56.0 + 1.49 * between == pytest.approx(156.785, rel=1e-5)


@pytest.mark.req("INT-013")
def test_the_factor_table_is_judged_at_e_inclusive_held_at_its_end_rows_and_counts_a_pure_axial_load() -> None:
    # A made-up table with exact binary numbers: f0 = 1, C0 = 100, so f0 Fa / C0 = Fa / 100. Rows 0.25 -> (e 0.5, X
    # 0.5, Y 1) and 2 -> (e 0.25, X 0.25, Y 2).
    part = BearingPart(
        "made_up", 1000.0, 100.0, static_factor=1.0, load_factors=((0.25, 0.5, 0.5, 1.0), (2.0, 0.25, 0.25, 2.0))
    )
    # Fa = 4 N: ratio 0.04, below the first row: held at (0.5, 0.5, 1). Fa / Fr = 0.5 at Fr = 8: at e, P = Fr.
    assert _loads(part, 8.0, 4.0) == 8.0
    # Fr = 7: above e: P = 0.5 x 7 + 1 x 4 = 7.5.
    assert _loads(part, 7.0, 4.0) == 7.5
    # Fa = 400 N: ratio 4, above the last row: held at (0.25, 0.25, 2): Fr = 100: Fa / Fr = 4 > 0.25:
    # P = 25 + 800 = 825.
    assert _loads(part, 100.0, 400.0) == 825.0
    # Pure axial (Fr = 0, Fa = 4): above any e, P = Y Fa = 4. No load: 0.
    assert _loads(part, 0.0, 4.0) == 4.0
    assert _loads(part, 0.0, 0.0) == 0.0


def _static(part: BearingPart, radial_load: float, axial_load: float) -> float:
    (value,) = static_loads(np.array([[radial_load, 0.0, axial_load]]), np.array([0.0, 0.0, 1.0]), part)
    return float(value)


@pytest.mark.req("INT-013", "LIB-038")
def test_the_static_equivalent_load_is_the_larger_of_fr_and_x0_fr_plus_y0_fa() -> None:
    # ISO 76 for a radial ball bearing, Schaeffler TPI 165 page 8: P0 = max(Fr, 0.6 Fr + 0.5 Fa) (0.6 Fr + 0.5 Fa
    # exceeds Fr exactly when Fa > 0.8 Fr).
    part = _catalog_part(SCHAEFFLER)
    assert (part.static_radial_factor, part.static_axial_factor) == (0.6, 0.5)
    # Fa = 0: P0 = Fr.
    assert _static(part, 50.0, 0.0) == 50.0
    # Fr = 100, Fa = 40: 0.6 x 100 + 0.5 x 40 = 80 < 100, so P0 = Fr = 100.
    assert _static(part, 100.0, 40.0) == 100.0
    # Fr = 18, Fa = 85: 0.6 x 18 + 0.5 x 85 = 10.8 + 42.5 = 53.3 > 18, so P0 = 53.3.
    assert _static(part, 18.0, 85.0) == pytest.approx(53.3, rel=1e-15)
    # A part without X0, Y0: P0 = Fr + Y Fa with its scalar Y (here 0.5: 3 + 2 = 5; Y 0: 3).
    assert _static(BearingPart("y", 1000.0, 600.0, axial_factor=0.5), 3.0, 4.0) == 5.0
    assert _static(PART, 3.0, 4.0) == 3.0


@pytest.mark.req("INT-013")
def test_the_static_row_judges_c0_against_the_static_equivalent_load() -> None:
    # Fr = 18 N, Fa = 85 N on the 625-2Z: P0 = 53.3 N, s0 = 671 / 53.3; the dynamic table counts the axial share
    # too, so neither row is flagged as not counting it.
    force = np.tile([18.0, 0.0, 85.0], (2, 1))
    result = run(single(force, np.array([0.0, 1.0]), _catalog_part(SCHAEFFLER)))
    static = row(result, "bearing_static_load")
    assert static.value == pytest.approx(53.3, rel=1e-15)
    assert static.margin.min == pytest.approx(671.0 / 53.3, rel=1e-15)
    assert AXIAL_FLAG not in static.flags
    # Static factors without a dynamic table: only the life row does not count the axial share.
    statics_only = BearingPart("s", 1000.0, 600.0, static_radial_factor=0.6, static_axial_factor=0.5)
    split = run(single(force, np.array([0.0, 1.0]), statics_only))
    assert AXIAL_FLAG in row(split, "bearing_life").flags
    assert AXIAL_FLAG not in row(split, "bearing_static_load").flags
    assert any("not counted in the life" in note for note in split.notes)
    assert not any("not counted in the static safety" in note for note in split.notes)


@pytest.mark.req("INT-013")
def test_an_axial_share_a_part_does_not_count_is_flagged_with_its_peak_and_a_note() -> None:
    # Radial 3 N, axial 4 N then 2 N on a part with no table and Y = 0: P = Fr = 3 N, the axial share is not counted;
    # both rows carry the flag and the peak axial share 4 N.
    force = np.array([[3.0, 0.0, 4.0], [3.0, 0.0, 2.0]])
    result = run(single(force, np.array([0.0, 1.0])))
    for quantity in ("bearing_life", "bearing_static_load"):
        found = row(result, quantity)
        assert AXIAL_FLAG in found.flags
        assert dict(found.detail)["peak_axial_load"] == 4.0
    assert any("axial load is not counted" in note and "not conservative" in note for note in result.notes)
    # With a scalar Y, with a table, or without an axial share: no flag.
    counted = run(single(force, np.array([0.0, 1.0]), BearingPart("y", 1000.0, 600.0, axial_factor=0.5)))
    assert AXIAL_FLAG not in row(counted, "bearing_life").flags
    tabled = run(single(force, np.array([0.0, 1.0]), _catalog_part(SCHAEFFLER)))
    assert AXIAL_FLAG not in row(tabled, "bearing_life").flags
    plain = run(single(radial(3.0, 2), np.array([0.0, 1.0])))
    assert row(plain, "bearing_life").flags == ()
    assert row(plain, "bearing_static_load").flags == ()
    assert result.notes != plain.notes


@pytest.mark.req("INT-013")
def test_the_default_static_safety_is_one_for_ball_and_one_and_a_half_for_roller_parts() -> None:
    # Coolen Bearings' guideline s0 (continuous motion, high certainty, some deformation): ball 1, roller 1.5.
    # P = 500 N on C0 = 600 N: s0 = 1.2, above the ball default and below the roller's.
    coordinate = np.array([0.0, 1.0])
    ball = row(run(single(radial(500.0, 2), coordinate)), "bearing_static_load")
    assert ball.flags == ()
    assert dict(ball.detail)["minimum_static_safety"] == 1.0
    roller = row(
        run(single(radial(500.0, 2), coordinate, BearingPart("r", 1000.0, 600.0, roller=True))), "bearing_static_load"
    )
    assert roller.flags == (STATIC_FLAG,)
    assert dict(roller.detail)["minimum_static_safety"] == 1.5
    given = run(
        single(radial(500.0, 2), coordinate, BearingPart("r", 1000.0, 600.0, roller=True)),
        BearingParameters(minimum_static_safety=1.2),
    )
    assert row(given, "bearing_static_load").flags == ()


@pytest.mark.req("INT-013")
def test_a_run_without_samples_has_not_evaluated_rows_and_notes() -> None:
    result = run(single(np.zeros((0, 3)), np.zeros(0)))
    life = row(result, "bearing_life")
    static = row(result, "bearing_static_load")
    assert math.isnan(life.value)
    assert life.flags == (NOT_EVALUATED,)
    assert math.isnan(static.value)
    assert static.flags == (STATIC_NOT_EVALUATED,)
    assert any("static load not evaluated" in note for note in result.notes)


@pytest.mark.req("INT-013", "TST-044")
def test_a_window_cuts_the_bearing_series() -> None:
    bearings = single(radial(10.0, 4), np.array([0.0, 1.0, 2.0, 3.0]))
    inputs = RunInputs(times=np.array([0.0, 0.1, 0.2, 0.3]), members=(), materials={}, temperature=0.0)
    inputs = RunInputs(times=inputs.times, members=(), materials={}, temperature=0.0, bearings=(bearings,)).windowed(
        0.15
    )
    (cut,) = inputs.bearings
    assert cut.coordinate.tolist() == [2.0, 3.0]
    assert cut.force.shape == (2, 3)
    assert cut.moment.shape == (2, 3)


# ===== Errors (invariant 7) =================================================


@pytest.mark.req("INT-013")
def test_a_non_finite_load_is_an_error_naming_the_bearing() -> None:
    force = radial(10.0, 2)
    force[1, 0] = math.nan
    with pytest.raises(IntegrityError, match="bearing 'b' on joint 'j': non-finite load"):
        run(single(force, np.array([0.0, 1.0])))


@pytest.mark.req("INT-013")
def test_a_non_finite_coordinate_is_an_error() -> None:
    with pytest.raises(IntegrityError, match="non-finite coordinate"):
        run(single(radial(1.0, 2), np.array([0.0, math.inf])))


@pytest.mark.req("INT-013")
def test_a_prismatic_rolling_bearing_without_a_rolling_diameter_is_an_error() -> None:
    with pytest.raises(IntegrityError, match="bearing 'b' on prismatic joint 'j': part 'part' gives no rolling"):
        run(single(radial(1.0, 2), np.array([0.0, 1.0]), joint_type="prismatic", axis=(0.0, 1.0, 0.0)))


@pytest.mark.req("INT-013")
def test_a_part_rated_in_distance_on_a_revolute_joint_is_an_error_naming_it() -> None:
    guide = BearingPart("guide", 1000.0, 600.0, rating_distance=50_000.0)
    with pytest.raises(IntegrityError, match="bearing 'b' on revolute joint 'j': part 'guide' is rated in distance"):
        run(single(radial(1.0, 2), np.array([0.0, 1.0]), guide))


@pytest.mark.req("INT-013", "LIB-038")
def test_a_factor_table_without_a_static_factor_is_an_error() -> None:
    values = {"dynamic_load_rating": 500.0, "static_load_rating": 400.0}
    with pytest.raises(IntegrityError, match="bearing part 'odd': a factor table needs a positive static_factor"):
        BearingPart.from_values("odd", values, ((0.3, 0.22, 0.56, 2.0), (6.0, 0.43, 0.56, 1.0)))


@pytest.mark.req("INT-013")
@pytest.mark.parametrize(
    ("values", "missing"),
    [
        ({"static_load_rating": 500.0}, "dynamic_load_rating"),
        ({"dynamic_load_rating": 500.0}, "static_load_rating"),
        ({"dynamic_load_rating": 0.0, "static_load_rating": 500.0}, "dynamic_load_rating"),
        ({"dynamic_load_rating": 500.0, "static_load_rating": math.nan}, "static_load_rating"),
    ],
)
def test_a_part_without_c_or_c0_is_an_error_naming_it(values: dict[str, float], missing: str) -> None:
    with pytest.raises(IntegrityError, match=f"bearing part 'odd': no {missing}"):
        BearingPart.from_values("odd", values)


def _build(joints: list[Any], model_joints: list[str], series: dict[str, Any]) -> tuple[Any, dict[str, Any]]:
    bodies = [SimpleNamespace(name=f"{name}_child", joint=SimpleNamespace(name=name)) for name in model_joints]
    build = SimpleNamespace(physics=SimpleNamespace(bodies=bodies), design=SimpleNamespace(joints=joints))
    return build, series


def _joint(name: str, part: str = "schaeffler_625_2z") -> Any:
    bearing = SimpleNamespace(name="b1", part=part, position=[0.0, 0.0, 0.0], axis=None, turns_per_joint_turn=None)
    return SimpleNamespace(name=name, type="revolute", child=f"{name}_child", axis=[0.0, 0.0, 1.0], bearings=[bearing])


def _series(rows: int, joints: tuple[str, ...]) -> dict[str, Any]:
    count = len(joints)
    return {
        REACTION_FORCE: SimpleNamespace(values=np.zeros((rows, count, 3))),
        REACTION_MOMENT: SimpleNamespace(values=np.zeros((rows, count, 3))),
        "physics/bodies/orientation": SimpleNamespace(values=np.tile([1.0, 0.0, 0.0, 0.0], (rows, count, 1))),
        JOINT_POSITIONS: SimpleNamespace(values=np.zeros((rows, count)), names=joints),
    }


@pytest.mark.req("INT-013")
def test_a_bearing_on_a_joint_with_no_recorded_reaction_is_an_error_naming_it() -> None:
    build, series = _build([_joint("shaft")], ["other"], _series(2, ("other",)))
    with pytest.raises(IntegrityError, match=r"bearings \['b1'\] on joint 'shaft': the joint has no recorded reaction"):
        bearing_sets(build, series, 2)
    build, series = _build([_joint("shaft")], ["shaft"], {})
    with pytest.raises(IntegrityError, match="the joint has no recorded reaction"):
        bearing_sets(build, series, 2)


@pytest.mark.req("INT-013")
def test_a_bearing_joint_without_a_recorded_coordinate_or_a_bearing_part_is_an_error() -> None:
    series = _series(2, ("shaft",))
    series[JOINT_POSITIONS] = SimpleNamespace(values=np.zeros((2, 1)), names=("elsewhere",))
    build, _ = _build([_joint("shaft")], ["shaft"], series)
    with pytest.raises(IntegrityError, match="no coordinate of the joint"):
        bearing_sets(build, series, 2)
    build, series = _build([_joint("shaft", "iso898_8_8_m5")], ["shaft"], _series(2, ("shaft",)))
    with pytest.raises(IntegrityError, match="bearing part 'iso898_8_8_m5': no dynamic_load_rating"):
        bearing_sets(build, series, 2)
    build, series = _build([_joint("shaft", "no_such_part")], ["shaft"], _series(2, ("shaft",)))
    with pytest.raises(IntegrityError, match="bearing 'b1'"):
        bearing_sets(build, series, 2)


@pytest.mark.req("INT-013")
def test_the_reaction_is_turned_into_the_child_frame() -> None:
    # Child turned 90 degrees about z (q = (cos 45, 0, 0, sin 45)): a world force along y is the child's x.
    series = _series(1, ("shaft",))
    series[REACTION_FORCE] = SimpleNamespace(values=np.array([[[0.0, 4.0, 0.0]]]))
    half = math.sqrt(0.5)
    series["physics/bodies/orientation"] = SimpleNamespace(values=np.array([[[half, 0.0, 0.0, half]]]))
    build, _ = _build([_joint("shaft")], ["shaft"], series)
    (found,) = bearing_sets(build, series, 1)
    assert found.force[0] == pytest.approx([4.0, 0.0, 0.0], abs=1e-12)
    assert found.parts[0].dynamic_rating == 1735.0


@pytest.mark.req("INT-013", "DES-054")
def test_a_rolling_bearing_on_a_prismatic_joint_without_an_axis_is_an_error_and_a_guide_takes_the_joint_axis() -> None:
    joint = _joint("slide")
    joint.type = "prismatic"
    build, series = _build([joint], ["slide"], _series(2, ("slide",)))
    with pytest.raises(IntegrityError, match="bearing 'b1' on prismatic joint 'slide': a rolling bearing must declare"):
        bearing_sets(build, series, 2)
    guide = _joint("slide", "hiwin_mgn12h")
    guide.type = "prismatic"
    build, series = _build([guide], ["slide"], _series(2, ("slide",)))
    (found,) = bearing_sets(build, series, 2)
    assert found.axes[0].tolist() == [0.0, 0.0, 1.0]
    (revolute,) = bearing_sets(*_build([_joint("shaft")], ["shaft"], _series(2, ("shaft",))), 2)
    assert revolute.axes[0].tolist() == [0.0, 0.0, 1.0]
    assert revolute.parts[0].static_factor == 12.4
    assert len(revolute.parts[0].load_factors) == 6


# ===== Configuration and catalog ============================================


@pytest.mark.req("INT-013", "INT-002")
def test_the_bearing_entry_parses_with_its_parameters_and_defaults() -> None:
    config = parse_config(
        {"schema_version": 1, "checks": [{"check": "bearing", "parameters": {"minimum_repetitions": 1000.0}}]}, "t"
    )
    ((_, _, _), (_, _, _), (check, tier, parameters)) = config.entries()
    assert check.name == "bearing"
    assert tier == 1
    assert isinstance(parameters, BearingParameters)
    assert parameters.minimum_static_safety is None
    assert parameters.minimum_repetitions == 1000.0
    with pytest.raises(IntegrityError, match="minimum_static_safety"):
        parse_config(
            {"schema_version": 1, "checks": [{"check": "bearing", "parameters": {"minimum_static_safety": 0}}]}, "t"
        )


@pytest.mark.req("LIB-038")
def test_the_shipped_bearing_parts_carry_their_datasheet_ratings_and_sources() -> None:
    registry = default_registry()
    expected = {
        "ooznest_vslot_wheel_625_2rs": (1472.36, 542.68, 0.0),
        "schaeffler_625_2z": (1735.0, 671.0, 0.0),
        "hiwin_mgn12h": (3720.0, 5880.0, 50_000.0),
    }
    for name, (dynamic, static, distance) in expected.items():
        part = registry.part(name)
        assert part.type == "bearing"
        assert part.values["dynamic_load_rating"] == pytest.approx(dynamic, rel=1e-12)
        assert part.values["static_load_rating"] == pytest.approx(static, rel=1e-12)
        assert part.values["rating_distance"] == pytest.approx(distance, rel=1e-12)
        assert part.source is not None
        assert "https://" in part.source
    assert registry.part("ooznest_vslot_wheel_625_2rs").values["rolling_diameter"] == pytest.approx(0.02175)
    assert "rolling_diameter" in registry.part("ooznest_vslot_wheel_625_2rs").placeholders
    # Schaeffler TPI 165, page 7, "Factors e, X and Y", clearance CN; f0 12.4 from the 625-2Z datasheet (borrowed,
    # flagged placeholder, for the Ooznest bearing of the same size).
    schaeffler = [(0.3, 0.22, 0.56, 2.0), (0.5, 0.24, 0.56, 1.8), (0.9, 0.28, 0.56, 1.58), (1.6, 0.32, 0.56, 1.4)]
    schaeffler += [(3.0, 0.36, 0.56, 1.2), (6.0, 0.43, 0.56, 1.0)]
    for name in ("ooznest_vslot_wheel_625_2rs", SCHAEFFLER):
        part = registry.part(name)
        assert part.values["static_factor"] == 12.4
        assert [(row.ratio, row.e, row.x, row.y) for row in part.load_factor_table or ()] == schaeffler
        assert part.source is not None
        assert "https://docs.rs-online.com/fb28/A700000015028021.pdf" in part.source
        assert part.values["static_radial_factor"] == 0.6
        assert part.values["static_axial_factor"] == 0.5
    assert "static_factor" in registry.part("ooznest_vslot_wheel_625_2rs").placeholders
    assert registry.part("hiwin_mgn12h").load_factor_table is None


@pytest.mark.req("LIB-038")
def test_a_factor_table_belongs_to_a_bearing_part_with_f0_and_increasing_rows() -> None:
    registry = default_registry()
    bearing = registry.component_type("bearing")
    entry = {
        "name": "t",
        "type": "bearing",
        "tier": "rated",
        "values": {"dynamic_load_rating": "1 kN", "static_load_rating": "1 kN", "static_factor": "12"},
        "load_factor_table": [
            {"ratio": 0.3, "e": 0.22, "x": 0.56, "y": 2.0},
            {"ratio": 6, "e": 0.43, "x": 0.56, "y": 1},
        ],
    }
    assert CatalogPart.resolve(entry, bearing).load_factor_table is not None
    without = {**entry, "values": {"dynamic_load_rating": "1 kN", "static_load_rating": "1 kN"}}
    with pytest.raises(ValueError, match="needs a positive static_factor"):
        CatalogPart.resolve(without, bearing)
    backwards = {**entry, "load_factor_table": list(reversed(entry["load_factor_table"]))}
    with pytest.raises(ValueError, match="strictly increasing"):
        PartEntry.model_validate(backwards)
    grade = registry.component_type(registry.part("iso898_8_8_m5").type)
    assert isinstance(grade, ComponentType)
    other = {
        "name": "g",
        "type": grade.name,
        "tier": registry.part("iso898_8_8_m5").tier,
        "values": _grade_values(),
        "load_factor_table": entry["load_factor_table"],
    }
    with pytest.raises(ValueError, match="takes no load_factor_table"):
        CatalogPart.resolve(other, grade)


def _grade_values() -> dict[str, str]:
    return {"proof_load": "8230 N", "ultimate_load": "11350 N", "stress_area": "14.2 mm**2", "pitch": "0.8 mm"}


@pytest.mark.req("LIB-039")
@pytest.mark.parametrize(
    ("grade", "size", "proof", "ultimate"),
    [
        ("8.8", "M5", 8230.0, 11350.0),
        ("4.6", "M3", 1130.0, 2010.0),
        ("12.9", "M10", 56300.0, 70800.0),
        ("10.9", "M3.5", 5630.0, 7050.0),
    ],
)
def test_the_fastener_grade_table_reads_iso_898_1_proof_and_ultimate_loads(
    grade: str, size: str, proof: float, ultimate: float
) -> None:
    part = default_registry().fastener_grade(grade, size)
    assert part.values["proof_load"] == proof
    assert part.values["ultimate_load"] == ultimate


@pytest.mark.req("LIB-039")
def test_the_fastener_grade_table_covers_nine_classes_in_eight_sizes_and_refuses_others() -> None:
    names = [name for name in default_registry().part_names() if name.startswith("iso898_")]
    assert len(names) == 72
    assert fastener_grade_name("8.8", "M3.5") == "iso898_8_8_m3_5"
    with pytest.raises(RegistryError, match=r"no fastener grade '7\.7' in size 'M5'"):
        default_registry().fastener_grade("7.7", "M5")
    with pytest.raises(RegistryError, match="in size 'M12'"):
        default_registry().fastener_grade("8.8", "M12")


# ===== Fastener grades (INT-010) ============================================


@pytest.mark.req("INT-010", "LIB-039")
def test_a_graded_fastening_is_rated_at_its_proof_load_and_an_explicit_rating_wins() -> None:
    grades = {"bolted": FastenerGrade(grade="8.8", size="M5"), "both": FastenerGrade(grade="8.8", size="M6")}
    assert rating("bolted", "fastener", {}, grades) == 8230.0
    assert rating("both", "mount", {"both": 5000.0}, grades) == 5000.0
    assert rating("free", "mount", {}, grades) is None
    parameters = FastenerParameters.model_validate(
        {
            "ratings": {"both": "5 kN"},
            "grades": {"bolted": {"grade": "8.8", "size": "M5"}, "both": {"grade": "8.8", "size": "M6"}},
        }
    )
    assert parameters.ratings == {"both": 5000.0, "bolted": 8230.0}


@pytest.mark.req("INT-010", "LIB-039")
def test_an_unknown_grade_or_size_is_a_configuration_error() -> None:
    with pytest.raises(IntegrityError, match=r"grades\.bolted: no fastener grade '8\.8' in size 'M64'"):
        parse_config(
            {
                "schema_version": 1,
                "checks": [
                    {"check": "fastener", "parameters": {"grades": {"bolted": {"grade": "8.8", "size": "M64"}}}}
                ],
            },
            "t",
        )
    with pytest.raises(IntegrityError, match="grade"):
        parse_config(
            {
                "schema_version": 1,
                "checks": [
                    {"check": "fastener", "parameters": {"grades": {"bolted": {"grade": "eight", "size": "M5"}}}}
                ],
            },
            "t",
        )


@pytest.mark.req("INT-010", "LIB-039")
def test_the_fastener_check_judges_a_graded_fastening_against_its_proof_load() -> None:
    force = np.array([[0.0, 0.0, 4115.0]])
    joint = JointLoads("bolted", "fastener", "j", force, np.zeros((1, 3)))
    inputs = RunInputs(times=np.zeros(1), members=(), materials={}, temperature=0.0, joints=(joint,))
    parameters = FastenerParameters.model_validate({"grades": {"bolted": {"grade": "8.8", "size": "M5"}}})
    (only,) = Fastener().evaluate(inputs, parameters, 1).rows
    assert only.limit == 8230.0
    assert only.margin is not None
    assert only.margin.min == pytest.approx(2.0, rel=1e-15)


# ===== Design declarations (DES-054) ========================================


def _gantry() -> Any:
    yaml = YAML(typ="rt")
    return yaml.load(GANTRY.read_text(encoding="utf-8"))


def _write(tmp_path: Path, data: Any) -> Path:
    path = tmp_path / "design.yaml"
    yaml = YAML(typ="rt")
    with path.open("w", encoding="utf-8") as handle:
        yaml.dump(data, handle)
    return path


def _joint_named(data: Any, name: str) -> Any:
    return next(joint for joint in data["joints"] if joint["name"] == name)


@pytest.mark.req("DES-054")
def test_the_gantry_declares_eight_wheel_bearings_on_each_prismatic_axis() -> None:
    design = load_design(GANTRY)
    counts = {joint.name: len(joint.bearings) for joint in design.joints if len(joint.bearings) > 0}
    assert counts == {"x_axis": 8, "y_axis": 8, "lift_axis": 8}
    for joint in design.joints:
        for bearing in joint.bearings:
            assert bearing.part == "ooznest_vslot_wheel_625_2rs"


@pytest.mark.req("DES-054")
def test_bearings_on_a_joint_type_without_one_free_direction_are_refused(tmp_path: Path) -> None:
    data = _gantry()
    _joint_named(data, "hook_swing")["bearings"] = [
        {"name": "odd", "part": "schaeffler_625_2z", "position": ["0 m", "0 m", "0 m"]}
    ]
    with pytest.raises(DesignError, match="takes no bearings"):
        load_design(_write(tmp_path, data))


@pytest.mark.req("DES-054")
def test_turns_per_joint_turn_is_for_a_revolute_joint_only(tmp_path: Path) -> None:
    data = _gantry()
    _joint_named(data, "x_axis")["bearings"][0]["turns_per_joint_turn"] = "2"
    with pytest.raises(DesignError, match="turns_per_joint_turn is for a revolute joint"):
        load_design(_write(tmp_path, data))


@pytest.mark.req("DES-054", "LIB-038")
@pytest.mark.parametrize(
    ("part", "message"),
    [("no_such_part", "unknown catalog part 'no_such_part'"), ("iso898_8_8_m5", "not a bearing part")],
)
def test_a_bearing_names_a_catalog_bearing_part(tmp_path: Path, part: str, message: str) -> None:
    data = _gantry()
    _joint_named(data, "x_axis")["bearings"][0]["part"] = part
    with pytest.raises(DesignError, match=message):
        load_design(_write(tmp_path, data))


@pytest.mark.req("DES-054")
def test_a_rolling_bearing_on_a_prismatic_joint_must_declare_its_axis(tmp_path: Path) -> None:
    data = _gantry()
    del _joint_named(data, "x_axis")["bearings"][0]["axis"]
    with pytest.raises(DesignError, match="rolling bearing 'x_wheel_1a' on prismatic joint 'x_axis' must declare"):
        load_design(_write(tmp_path, data))


@pytest.mark.req("DES-054")
def test_the_gantry_wheels_turn_about_the_child_x_axis_normal_to_travel() -> None:
    # The wheels' axles are child x (each wheel's two bearings sit 2.5 mm either side of its mid-plane along x); every
    # axis is normal to its joint's travel axis, so a wheel's axial share is the load along the axle.
    design = load_design(GANTRY)
    for joint in design.joints:
        for bearing in joint.bearings:
            assert bearing.axis == [1.0, 0.0, 0.0]
            assert abs(sum(a * b for a, b in zip(bearing.axis, joint.axis, strict=True))) == 0.0


@pytest.mark.req("DES-054")
def test_bearing_names_are_unique_and_axes_unit_vectors(tmp_path: Path) -> None:
    data = _gantry()
    _joint_named(data, "y_axis")["bearings"][0]["name"] = "x_wheel_1a"
    with pytest.raises(DesignError, match="duplicate bearing name 'x_wheel_1a'"):
        load_design(_write(tmp_path, data))
    data = _gantry()
    _joint_named(data, "y_axis")["bearings"][0]["axis"] = [1.0, 1.0, 0.0]
    with pytest.raises(DesignError, match="must be a unit vector"):
        load_design(_write(tmp_path, data))
