"""Bearing life check (INT-013) against closed forms: ISO 281 basic rating life under constant load, the variable-load
equivalent of a two-level duty, the rigid-plate load share of four bearings, and an end-to-end carriage run through
the real stack. Each test prints the closed-form target beside the measured value."""

from __future__ import annotations

import io
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.cli import main
from mechsim.facade.service import FacadeServices
from mechsim.integrity.checks.bearing import Bearing, BearingParameters, shares
from mechsim.integrity.plugin import BearingPart, BearingSet, CheckRow, RunInputs
from mechsim.library.registry import default_registry
from mechsim.record.reader import RecordArchiveReader
from mechsim.testing.core_driver import core_services

C = 1000.0
C0 = 600.0
BALL = BearingPart("ball_part", C, C0)
ROLLER = BearingPart("roller_part", C, C0, roller=True)


def report(name: str, target: float, measured: float) -> None:
    print(f"{name}: closed form {target!r}, measured {measured!r}, relative {abs(measured - target) / abs(target)!r}")


def revolute_set(part: BearingPart, radial: np.ndarray, angle: np.ndarray) -> BearingSet:
    """One bearing on the axis of a revolute joint about z, loaded radially along x."""
    rows = angle.shape[0]
    force = np.zeros((rows, 3))
    force[:, 0] = radial
    return BearingSet(
        joint="shaft",
        joint_type="revolute",
        axis=(0.0, 0.0, 1.0),
        names=("only",),
        parts=(part,),
        positions=np.zeros((1, 3)),
        axes=np.array([[0.0, 0.0, 1.0]]),
        turns=(1.0,),
        force=force,
        moment=np.zeros((rows, 3)),
        coordinate=angle,
    )


def evaluate(bearings: BearingSet) -> dict[tuple[str, str], CheckRow]:
    rows = bearings.coordinate.shape[0]
    inputs = RunInputs(times=np.arange(rows) * 1e-3, members=(), materials={}, temperature=298.15, bearings=(bearings,))
    result = Bearing().evaluate(inputs, BearingParameters(), 1)
    return {(row.subject, row.quantity): row for row in result.rows}


@pytest.mark.req("INT-013")
@pytest.mark.parametrize(("part", "target"), [(BALL, 8.0e6), (ROLLER, 2.0 ** (10.0 / 3.0) * 1.0e6)])
def test_constant_load_of_half_the_rating_gives_the_iso_281_life(part: BearingPart, target: float) -> None:
    # ISO 281: L10 = (C / P)^p million revolutions. P = C / 2: ball (p = 3) 2^3 = 8 million revolutions exactly; roller
    # (p = 10 / 3) 2^(10/3) = 10.0794 million. Constant P makes P_eq = (sum P^p dN / sum dN)^(1/p) = P up to the
    # round-off of one power and one root (a few ulp), so 1e-12 relative is the closed form's bound.
    angle = np.linspace(0.0, 20.0 * math.pi, 101)
    rows = evaluate(revolute_set(part, np.full(101, C / 2.0), angle))
    life = rows[("only", "bearing_life")]
    report("L10 (revolutions)", target, life.value)
    assert life.value == pytest.approx(target, rel=1e-12, abs=0.0)
    detail = dict(life.detail)
    # The run turns 10 revolutions: repetitions L10 / 10.
    assert detail["run_motion"] == pytest.approx(10.0, rel=1e-12, abs=0.0)
    assert detail["repetitions"] == pytest.approx(target / 10.0, rel=1e-12, abs=0.0)
    static = rows[("only", "bearing_static_load")]
    # s0 = C0 / max P = 600 / 500.
    assert static.value == pytest.approx(C / 2.0, rel=1e-15, abs=0.0)
    assert static.margin is not None
    assert static.margin.min == pytest.approx(C0 / (C / 2.0), rel=1e-15, abs=0.0)


@pytest.mark.req("INT-013")
def test_two_level_duty_takes_the_cube_mean_weighted_by_revolutions() -> None:
    # Two levels over equal revolutions N_1 = N_2: P_eq = ((P_1^3 N_1 + P_2^3 N_2) / (N_1 + N_2))^(1/3); with
    # P_2 = 2 P_1, P_eq = P_1 ((1 + 8) / 2)^(1/3) = P_1 (9 / 2)^(1/3) = 1.650964 P_1. Sample k's load weighs the
    # revolutions turned into it (the first sample turns none), so rows 1..n carry P_1 and n+1..2n carry P_2.
    p1 = 100.0
    n = 50
    radial = np.concatenate(([p1], np.full(n, p1), np.full(n, 2.0 * p1)))
    angle = np.arange(2 * n + 1) * 0.1
    rows = evaluate(revolute_set(BALL, radial, angle))
    life = rows[("only", "bearing_life")]
    target = p1 * 4.5 ** (1.0 / 3.0)
    measured = dict(life.detail)["equivalent_load"]
    report("P_eq (N)", target, measured)
    assert measured == pytest.approx(target, rel=1e-12, abs=0.0)
    assert target / p1 == pytest.approx(1.650964, rel=1e-6, abs=0.0)
    assert life.value == pytest.approx((C / target) ** 3 * 1.0e6, rel=1e-12, abs=0.0)


def plate_set(force: np.ndarray, moment: np.ndarray, a: float, b: float) -> BearingSet:
    """Four bearings at the corners (+-a/2, +-b/2, 0) of a plate travelling along x (a prismatic joint)."""
    corners = np.array([[sx * a / 2.0, sy * b / 2.0, 0.0] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)])
    return BearingSet(
        joint="slide",
        joint_type="prismatic",
        axis=(1.0, 0.0, 0.0),
        names=("c1", "c2", "c3", "c4"),
        parts=(BALL,) * 4,
        positions=corners,
        axes=np.tile([0.0, 1.0, 0.0], (4, 1)),
        turns=(1.0,) * 4,
        force=force[None, :],
        moment=moment[None, :],
        coordinate=np.zeros(1),
    )


@pytest.mark.req("INT-013")
@pytest.mark.parametrize("about", ["x", "y"])
def test_four_bearings_share_a_centred_force_and_an_in_plane_moment_as_a_rigid_plate(about: str) -> None:
    # Rigid plate on equal springs (k), corners p_i = (+-a/2, +-b/2, 0) about their centroid; springs resist only
    # normal to the travel axis x. A centred force F along z translates the plate: F / 4 each. A moment M about x
    # turns it by theta about x; corner i moves theta x p_i = (0, 0, theta y_i) (no x part, so the springs carry all
    # of it) and pushes k theta y_i along z; the moment sum is k theta sum y_i^2 = k theta b^2 = M, so corner i takes
    # M y_i / b^2 = +-M / (2 b). About y: theta y x p_i = (0, 0, -theta x_i), share -M x_i / a^2 = -+M / (2 a).
    # Shares are linear in (F, M) and solved by one 6 x 6 pseudo-inverse: 1e-12 relative to F / 4.
    a = 0.1
    b = 0.06
    force_z = 40.0
    couple = 1.5
    moment = np.zeros(3)
    if about == "x":
        moment[0] = couple
    else:
        moment[1] = couple
    forces, residual = shares(plate_set(np.array([0.0, 0.0, force_z]), moment, a, b))
    corners = [(sx, sy) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)]
    scale = force_z / 4.0
    for (sx, sy), share in zip(corners, forces, strict=True):
        targets = {"x": force_z / 4.0 + sy * couple / (2.0 * b), "y": force_z / 4.0 - sx * couple / (2.0 * a)}
        target = targets[about]
        report(f"corner ({sx:+.0f}, {sy:+.0f}) z share (N)", target, float(share[0, 2]))
        assert abs(float(share[0, 2]) - target) <= 1e-12 * scale
        assert abs(float(share[0, 0])) <= 1e-12 * scale
        assert abs(float(share[0, 1])) <= 1e-12 * scale
    assert float(np.max(np.abs(residual))) <= 1e-12 * scale


# ===== End to end ===========================================================

MASS = 2.0
GRAVITY = 9.81
ALONG = 0.2
STEP = 1.0e-3
DURATION = 1.0
PART = "ooznest_vslot_wheel_625_2rs"

DESIGN = f"""name: bearing_carriage
version: 1.0.0
source_hash: unset
status: draft
description: A carriage on a horizontal frictionless slide with one wheel bearing (INT-013 reference).
environment:
  gravity: [{ALONG} m/s**2, 0 m/s**2, -{GRAVITY} m/s**2]
  ambient_temperature: 298.15 K
bodies:
  - name: carriage
    material: steel_8_8_fastener
    process:
      kind: machined
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.05 m, 0.05 m, 0.02 m]
    mass_properties:
      mass: {MASS} kg
      com: [0 m, 0 m, 0 m]
      inertia:
        ixx: 1e-4 kg*m**2
        iyy: 1e-4 kg*m**2
        izz: 1e-4 kg*m**2
joints:
  - name: slide
    type: prismatic
    parent: world
    child: carriage
    placement:
      position: [0 m, 0 m, 0 m]
    axis: [1.0, 0.0, 0.0]
    linear:
      - friction: 0 N
        damping: 0 N*s/m
        backlash: 0 m
    bearings:
      - name: wheel
        part: {PART}
        position: [0 m, 0 m, 0 m]
        axis: [0.0, 1.0, 0.0]
"""

CASE = f"""id: BR1
title: Carriage running down a frictionless slide
design:
  name: bearing_carriage
  version: 1.0.0
seed: 0
initial_state:
  joints: []
rates:
  physics_step: {STEP * 1000.0:g} ms
physics:
  adapter: native
end:
  at: {DURATION} s
  max_duration: 5 s
criteria:
  - name: coasted
    check: value
    quantity: joint:slide.position
    statistic: final
    comparison: within
    target: {0.5 * ALONG * DURATION**2} m
    relative_limit: "0.01"
"""


def _rows(report_data: dict[str, Any]) -> dict[str, dict[str, Any]]:
    for check in report_data["checks"]:
        if check["check"] == "bearing":
            return {str(row["quantity"]): row for row in check["rows"]}
    raise AssertionError("no bearing check in the report")


@pytest.mark.req("INT-013")
def test_a_carriage_on_one_wheel_bearing_down_a_frictionless_slide_has_the_closed_form_life(tmp_path: Path) -> None:
    # The case has no start velocity input, so gravity gets a component g_x along the frictionless slide (x): the
    # carriage accelerates at g_x from rest, and normal to the slide the only force is the weight's -g_z part, so the
    # slide's reaction normal to x is F = m g_z up (parent on child; along x it is zero), its com at the child origin
    # so no moment. One bearing takes the whole reaction: P = m g_z, radial (the wheel axis is y), and the design
    # states no structural section, so the load factor is 1. L10 = (C / P)^3 1e6 revolutions. The engine's joint
    # reaction is the Newton-Euler load to round-off (ENG-013 limit rows: m g at 1e-9 relative, eng.md), so 1e-6
    # relative is the bound stated in INT-013's row, and P enters L10 cubed: 3e-6 on the life. Travel s = g_x T^2 / 2,
    # revolutions s / (pi d) with the part's rolling diameter d; the scheme is first order in time: each step's
    # position error is at most g_x h t, so the recorded coordinate at the last sample t_n is within g_x h t_n of the
    # closed form there, and t_n is within one step h of T: relative 3 h / T in all. Repetitions are L10 over the
    # check's own revolutions (one division, 1e-12).
    design_dir = tmp_path / "designs" / "bearing_carriage"
    design_dir.mkdir(parents=True)
    design = design_dir / "design.yaml"
    design.write_text(DESIGN, encoding="utf-8")
    (design_dir / "integrity.yaml").write_text("schema_version: 1\nchecks:\n  - check: bearing\n", encoding="utf-8")
    case = tmp_path / "BR1.yaml"
    case.write_text(CASE, encoding="utf-8")
    out = tmp_path / "out"
    stdout = io.StringIO()
    stderr = io.StringIO()
    services = FacadeServices(runner=core_services(tmp_path / "designs"), reader=RecordArchiveReader())
    code = main(["run", str(case), "--design", str(design), "--out", str(out)], services, stdout, stderr)
    assert code == 0, stdout.getvalue() + stderr.getvalue()
    (path,) = out.glob("*.integrity.json")
    rows = _rows(json.loads(path.read_text(encoding="utf-8")))
    values = default_registry().part(PART).values
    capacity = values["dynamic_load_rating"]
    diameter = values["rolling_diameter"]
    assert isinstance(capacity, float)
    assert isinstance(diameter, float)
    load = MASS * GRAVITY
    life = rows["bearing_life"]
    detail = life["detail"]
    revolutions = 0.5 * ALONG * DURATION**2 / (math.pi * diameter)
    report("P (N)", load, float(detail["equivalent_load"]))
    assert float(detail["equivalent_load"]) == pytest.approx(load, rel=1e-6, abs=0.0)
    report("run revolutions", revolutions, float(detail["run_motion"]))
    assert float(detail["run_motion"]) == pytest.approx(revolutions, rel=3.0 * STEP / DURATION, abs=0.0)
    target = (capacity / load) ** 3 * 1.0e6
    report("L10 (revolutions)", target, float(life["value"]))
    assert float(life["value"]) == pytest.approx(target, rel=3e-6, abs=0.0)
    measured = float(life["value"]) / float(detail["run_motion"])
    assert float(detail["repetitions"]) == pytest.approx(measured, rel=1e-12, abs=0.0)
    static = rows["bearing_static_load"]
    assert float(static["value"]) == pytest.approx(load, rel=1e-6, abs=0.0)
