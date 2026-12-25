"""Tier 2 fastener break through the real stack (INT-030, brief M4-I6 follow-up): `CoreDriver` builds a fastening
listed under `fastener_break` as a releasable weld (`builder.breakable`), the tier 1 party requests the release and
physics records it; without the entry the same design runs on its rigid joint with no line. Also the post-run spring
moments after a buckling collapse (INT-029): r k times the recorded rotation from the collapse row on."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.integrity.beam import node_moments
from mechsim.integrity.inputs import BODY_POSITION, node_chains, section_properties, spring_stiffness
from mechsim.integrity.plugin import BodyPoses, IntegrityError, MemberInputs
from mechsim.integrity.service import IntegrityService
from mechsim.testing import core_driver
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.runner import Services, run_case
from tests.unit.test_integrity_tier1 import cantilever_model

PAYLOAD_FORCE = "physics/payloads/force"

# A 0.1 m steel cube (steel_8_8_fastener, 7850 kg/m^3: m = 7.85 kg) on the fixed joint `block_mount` of a post fixed
# to the world, gravity -y; the case hangs a welded 1 kg crate on the block (released only at 0.19 s, so it is
# welded, BLD-036) and a payload change takes it to 3 kg at 0.12 s, after the evaluation start 0.1 s.
DESIGN = """name: bolted_block
version: 1.0.0
source_hash: unset
status: draft
description: A steel cube bolted to a fixed post (INT-030 test design).
environment:
  gravity: [0 m/s**2, -9.81 m/s**2, 0 m/s**2]
  ambient_temperature: 298.15 K
bodies:
  - name: post
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.1 m, 0.1 m, 0.1 m]
  - name: block
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.1 m, 0.1 m, 0.1 m]
joints:
  - name: post_mount
    type: fixed
    parent: world
    child: post
    placement:
      position: [0 m, 0 m, 0 m]
  - name: block_mount
    type: fixed
    parent: post
    child: block
    placement:
      position: [0.1 m, 0 m, 0 m]
"""
CASE = """id: B1
title: A bolted block under its own weight
design:
  name: bolted_block
  version: 1.0.0
seed: 0
initial_state:
  joints: []
  payload:
    attached: true
    body: block
    mass: 1 kg
faults:
  - kind: payload_change
    start: 0.12 s
    target: block
    mass: 3 kg
  - kind: payload_change
    start: 0.19 s
    target: block
    mass: 0 kg
rates:
  physics_step: 1 ms
physics:
  adapter: native
end:
  at: 0.2 s
  max_duration: 1 s
integrity:
  evaluate_from: 0.1 s
criteria:
  - name: block_reported
    check: value
    quantity: pose:block.y
    statistic: final
    comparison: at_most
    limit: 1 m
"""
BREAK = """schema_version: 1
checks:
  - check: fastener_break
    fastenings:
      block_mount:
        breaking_load: {load!r} N
"""
H = 1e-3
G = 9.81
W = 2.0 * math.pi * 1000.0
BLOCK = 7850.0 * 1e-3
CRATE_START = 1.0
CRATE_HEAVY = 3.0


def first_loaded_force() -> tuple[float, float]:
    """The block weld's recorded force before the crate's change and in the row one tick after it, derived from one
    step of the engine's scheme (backward Euler on the welds' springs and dampers, positions q + h v').

    At rest each weld carries what hangs below it exactly: the block weld (M_w = BLOCK + CRATE_HEAVY, sized for the
    crate's heaviest mass: k_b = M_w w^2, c_b = 2 M_w w) holds F_0 = (BLOCK + CRATE_START) g at the sag x_0 = -F_0 /
    k_b; the crate's default weld (k_c = m w^2 with the crate's current mass m, ENG-035) sags g / w^2 whatever m. The
    change to m2 is applied before the step at t_s (the physics party's schedule), so the row t_s, whose step came
    before it, records F_0. In the step from t_s the crate's weld, re-scaled to m2, holds m2 g at the same sag, so
    with a = k_c h + c_c = m2 (w^2 h + 2 w), b = k_b h + c_b = M_w (w^2 h + 2 w) and the relative rate v_c - v_b:
      crate: m2 v_c / h = -(a)(v_c - v_b)                  -> v_c = a v_b / (m2 / h + a)
      block: BLOCK v_b / h = -(m2 - CRATE_START) g - b v_b + a (v_c - v_b)
    and the weld force that step applied, recorded in the row t_s + h (ENG-035), is F_1 = -k_b (x_0 + h v_b) - c_b v_b =
    F_0 - b v_b."""
    m2 = CRATE_HEAVY
    weld = BLOCK + CRATE_HEAVY
    a = m2 * (W * W * H + 2.0 * W)
    b = weld * (W * W * H + 2.0 * W)
    share = a / (m2 / H + a)
    v_b = -(m2 - CRATE_START) * G / (BLOCK / H + b + a - a * share)
    f_0 = (BLOCK + CRATE_START) * G
    return f_0, f_0 - b * v_b


def _run(tmp_path: Path, integrity: str | None, design: str = DESIGN, case_text: str = CASE) -> tuple[Any, CoreDriver]:
    folder = tmp_path / "designs" / str(design.split("\n", 1)[0].removeprefix("name: "))
    folder.mkdir(parents=True)
    (folder / "design.yaml").write_text(design, encoding="utf-8")
    if integrity is not None:
        (folder / "integrity.yaml").write_text(integrity, encoding="utf-8")
    case = tmp_path / "B1.yaml"
    case.write_text(case_text, encoding="utf-8")
    designs = tmp_path / "designs"
    driver = CoreDriver(designs_root=designs)
    services = Services(
        lambda: driver, core_builder, RecordArchiver(designs), designs, integrity=IntegrityService(designs)
    )
    result: Any = run_case(case, services, None, tmp_path / "runs")
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    return result, driver


def _changes(driver: CoreDriver) -> list[tuple[float, str]]:
    view = driver.recording()
    times = view.times()
    return [
        (float(times[row]), str(event.detail))
        for row, event in view.recording.events
        if str(event.kind) == "model_change"
    ]


def _positions(driver: CoreDriver) -> tuple[Any, Any]:
    """Times and every body's world position per row."""
    view = driver.recording()
    times = np.asarray(view.times(), dtype=np.float64)
    positions = np.asarray(view.recording.series[BODY_POSITION].values, dtype=np.float64).reshape(len(times), -1, 3)
    return times, positions


def _weld_forces(driver: CoreDriver) -> Any:
    view = driver.recording()
    rows = len(view.times())
    return np.asarray(view.recording.series[PAYLOAD_FORCE].values, dtype=np.float64).reshape(rows, -1, 3)


@pytest.mark.req("INT-030", "BLD-031", "TST-044")
def test_a_load_crossing_the_breaking_load_between_ticks_releases_the_block_at_the_derived_tick(
    tmp_path: Path,
) -> None:
    # The crate's change at t_s = 120 ms lifts the block weld's recorded force from F_0 (rows up to 120 ms) to F_1
    # (row 121 ms, first_loaded_force); B halfway between, so the load crosses B strictly between the rows 120 and
    # 121 ms, after the evaluation start. The party requests the release in row 121 ms, physics applies it before its
    # next step and lists it in row 122 ms (ruling 26); nothing before.
    f_0, f_1 = first_loaded_force()
    breaking = 0.5 * (f_0 + f_1)
    print(f"block weld: F_0 {f_0:.9g} N, F_1 {f_1:.9g} N, breaking load {breaking:.9g} N")
    assert f_0 < breaking < f_1
    result, driver = _run(tmp_path, BREAK.format(load=breaking))
    times, positions = _positions(driver)
    forces = np.linalg.norm(_weld_forces(driver)[:, 0, :], axis=1)
    row = {round(float(t) * 1000.0): n for n, t in enumerate(times)}
    print(f"recorded block weld force: 120 ms {forces[row[120]]:.9g} N, 121 ms {forces[row[121]]:.9g} N")
    assert np.all(forces[: row[120] + 1] < breaking)
    assert forces[row[120]] == pytest.approx(f_0, rel=1e-9)
    assert forces[row[121]] == pytest.approx(f_1, rel=1e-9)
    trace = driver.integrity_trace
    assert len(trace.requests) == 1
    # The block's weld (payload 1, carrier the post 0) once; the crate's weld (payload 2) is released by the case's
    # fault at 190 ms, listed at 191 ms.
    released = [change for change in _changes(driver) if change[1].startswith("load_released")]
    assert len(released) == 2
    assert released[0][0] == pytest.approx(0.122, abs=1e-12)
    assert released[0][1] == "load_released payload 1 value 0"
    assert released[1][0] == pytest.approx(0.191, abs=1e-12)
    assert released[1][1] == "load_released payload 2 value 1"
    lines = [line for line in driver.approximations if line.startswith("integrity tier 2 fastener break (INT-030)")]
    assert len(lines) == 1
    assert "fastening 'block_mount' built breakable: 'block' welded to 'post'" in lines[0]
    assert f"composite M = {BLOCK + CRATE_HEAVY:.6g} kg" in lines[0]
    assert lines[0] in result.report.approximations
    # Free from the step at 121 ms: the block and the crate interact only through the crate's weld, an internal
    # force, so their centre of mass moves by the engine's free-body recurrence under g alone, y_(k+1) - 2 y_k +
    # y_(k-1) = -g h^2 exactly (rounding only, 1e-12 m), from the row after the first free step until the crate's
    # release (internal too) and the end. Before 121 ms the block stays within its weld's static figure.
    com = (BLOCK * positions[:, 1, 1] + CRATE_HEAVY * positions[:, 2, 1]) / (BLOCK + CRATE_HEAVY)
    second = com[row[122] + 1 :] - 2.0 * com[row[122] : -1] + com[row[122] - 1 : -2]
    print(f"free centre of mass: second difference {second.min():.12e} to {second.max():.12e}, -g h^2 {-G * H * H:.6e}")
    np.testing.assert_allclose(second, -G * H * H, rtol=0.0, atol=1e-12)
    assert np.all(np.abs(positions[: row[121] + 1, 1, 1]) <= G / W**2 + 1e-9)


@pytest.mark.req("INT-030", "BLD-031")
def test_without_the_entry_the_mount_stays_a_rigid_joint_and_no_line(tmp_path: Path) -> None:
    result, driver = _run(tmp_path, None)
    assert [change for change in _changes(driver) if change[1].startswith("load_released payload 1")] == []
    assert not any("fastener break" in line for line in driver.approximations)
    _, positions = _positions(driver)
    assert np.all(positions[:, 1, 1] == positions[0, 1, 1])
    assert result.report is not None


@pytest.mark.req("INT-030", "INT-029")
def test_an_integrity_file_without_tier_2_entries_leaves_the_prepared_document_as_translation_gives_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The driver's tier 2 path (breakable build, weld gains, request wiring) must leave a design whose file has no
    # tier 2 entry exactly on translation's document: the model passed with the block's fixed joint, the case's own
    # payload list, no weld entry, the loaded text that translation's plus the case's evaluation start, and no tier 1
    # party (so no limits table and no tier 2 key in one).
    prepared: list[tuple[Any, ...]] = []
    loaded: list[str] = []
    original_prepare = core_driver.prepare_native_model
    original_model = core_driver.core.PreparedModel

    def prepare(*arguments: Any, **keywords: Any) -> Any:
        prepared.append(arguments)
        return original_prepare(*arguments, **keywords)

    def model(text: str, artifact: str, version: str) -> Any:
        loaded.append(text)
        return original_model(text, artifact, version)

    monkeypatch.setattr(core_driver, "prepare_native_model", prepare)
    monkeypatch.setattr(core_driver.core, "PreparedModel", model)
    _, driver = _run(tmp_path, "schema_version: 1\nchecks: []\n")
    assert len(prepared) == 1
    built, _, _, payloads, _ = prepared[0]
    block = next(body for body in built.bodies if body.name == "block")
    assert block.joint is not None
    assert block.joint.type == "fixed"
    assert payloads == {"payload": "block"}
    document = json.loads(loaded[-1])
    assert all("weld" not in entry for entry in document["payloads"])
    expected = json.loads(original_prepare(*prepared[0]).model_json)
    expected["carried_evaluation_start"] = 0.1
    expected["rope_snap_evaluation_start"] = 0.1
    assert document == expected
    assert driver.integrity_trace is None
    assert not any("fastener break" in line for line in driver.approximations)


# ===== A weld sized for what it holds (INT-030, review blocker) =========

# The review's probe: a 7.85 g bracket (0.01 m cube) bolted to a fixed post holds a 7.85 kg block (0.1 m cube) at
# lever arm d = 0.2 m along x, gravity -y. Composite about the bracket's com (the weld point): M = m_k + m_b, I_zz =
# m_k a_k^2 / 6 + m_b a_b^2 / 6 + m_b d^2. Statics (K x = F, the scheme's equilibrium exact): the weld point sags
# M g / (M w^2) = g / w^2 = 2.4849e-7 m whatever M; the moment m_b g d turns the bracket by m_b g d / (I_zz w^2),
# which drops the block by d times that; I_zz >= m_b d^2 bounds the turn by g / (d w^2). Block drop = g / w^2 (1 +
# m_b d^2 / I_zz) <= 2 g / w^2.
BRACKET_DESIGN = """name: bracket_block
version: 1.0.0
source_hash: unset
status: draft
description: A light bracket holding a heavy block at a lever arm (INT-030 test design).
environment:
  gravity: [0 m/s**2, -9.81 m/s**2, 0 m/s**2]
  ambient_temperature: 298.15 K
bodies:
  - name: post
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.1 m, 0.1 m, 0.1 m]
  - name: bracket
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.01 m, 0.01 m, 0.01 m]
  - name: block
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.1 m, 0.1 m, 0.1 m]
joints:
  - name: post_mount
    type: fixed
    parent: world
    child: post
    placement:
      position: [0 m, 0 m, 0 m]
  - name: bracket_mount
    type: fixed
    parent: post
    child: bracket
    placement:
      position: [0.1 m, 0 m, 0 m]
  - name: block_mount
    type: fixed
    parent: bracket
    child: block
    placement:
      position: [0.2 m, 0 m, 0 m]
"""
BRACKET_CASE = """id: B1
title: A bracket holding a block
design:
  name: bracket_block
  version: 1.0.0
seed: 0
initial_state:
  joints: []
rates:
  physics_step: 1 ms
physics:
  adapter: native
end:
  at: 0.3 s
  max_duration: 1 s
integrity:
  evaluate_from: 0.0 s
criteria:
  - name: block_reported
    check: value
    quantity: pose:block.y
    statistic: final
    comparison: at_most
    limit: 1 m
"""
BRACKET = 7850.0 * 1e-6
ARM = 0.2


def bracket_figures() -> tuple[float, float, float]:
    """M (kg), the weld point's sag and the block's drop (m), from the statics above."""
    mass = BRACKET + BLOCK
    inertia = BRACKET * 0.01**2 / 6.0 + BLOCK * 0.1**2 / 6.0 + BLOCK * ARM**2
    sag = G / W**2
    return mass, sag, sag * (1.0 + BLOCK * ARM**2 / inertia)


@pytest.mark.req("INT-030", "ENG-035")
def test_a_light_bracket_holding_a_heavy_block_holds_it_within_the_static_figure(tmp_path: Path) -> None:
    # B = 1.5 times the static load M g. The weld is block-diagonal (translational M w^2, rotational I w^2, dampers
    # 2 M w and 2 I w), not proportional to the composite's spatial inertia, so its coupled modes are not all
    # critical: with s = M d^2 / I_c the damping ratios run down to 1 / sqrt(1 + s), at least 1 / sqrt(2) = 0.707
    # (s <= 1 when the weld point is the held body's com inside the composite). A step load (gravity at t = 0) on a
    # mode with ratio zeta peaks at 1 + exp(-pi zeta / sqrt(1 - zeta^2)) of its static value, so the weld force
    # stays at or below (1 + e^(-pi / 2)) M g = 1.2079 M g (position overshoot at most 4.3 percent of the sag);
    # backward Euler at w h = 6.3 only damps it further. B = 1.5 M g sits above that bound: no break.
    mass, sag, drop = bracket_figures()
    static = mass * G
    result, driver = _run(
        tmp_path, BREAK.format(load=1.5 * static).replace("block_mount", "bracket_mount"), BRACKET_DESIGN, BRACKET_CASE
    )
    times, positions = _positions(driver)
    forces = np.linalg.norm(_weld_forces(driver)[:, 0, :], axis=1)
    # Displacements from the reference configuration (the bracket at x = 0.1 m, the block at 0.3 m), not from row 0:
    # the first recorded row is the state after the first step, already about three quarters of the way to the sag
    # (one backward Euler step of a critically damped weld at w h = 6.3 covers w^2 h^2 / (1 + w h)^2 of it).
    reference = np.array([0.1, 0.0, 0.0])
    bracket = np.linalg.norm(positions[:, 1, :] - reference, axis=1)
    block = np.abs(positions[:, 2, 1])
    print(f"bracket sag: derived {sag:.6e} m, final {bracket[-1]:.6e} m, largest {bracket.max():.6e} m")
    print(f"block drop: derived {drop:.6e} m, final {block[-1]:.6e} m, largest {block.max():.6e} m")
    print(f"weld force: static {static:.9g} N, peak {forces.max():.9g} N, final {forces[-1]:.9g} N")
    # The drop is first order in the weld's rotation theta_0 = m_b g d / (I w^2) = 1.19e-6 rad. Exactly, the gravity
    # torque is m_b g d cos(theta) and the block falls d sin(theta) more than the weld point: for a rotational spring
    # linear in theta, theta = theta_0 cos(theta) = theta_0 - theta_0^3 / 2 and d sin(theta) = d theta_0 - (2/3) d
    # theta_0^3 (-(1/2) or -(5/8) d theta_0^3 for a spring in sin(theta) or 2 sin(theta / 2)). The neglected term is
    # at most d theta_0^3 = 3.4e-19 m, six orders below 1e-12 m (INT-030). The sag has no such term: the weld force
    # is M g at any rotation.
    theta = (drop - sag) / ARM
    print(f"weld rotation {theta:.6e} rad, neglected term at most {ARM * theta**3:.3e} m")
    assert ARM * theta**3 < 1e-12
    assert bracket[-1] == pytest.approx(sag, abs=1e-12)
    assert block[-1] == pytest.approx(drop, abs=1e-12)
    assert np.all(block <= drop + 1e-9)
    assert forces[-1] == pytest.approx(static, rel=1e-9)
    assert forces.max() <= (1.0 + math.exp(-math.pi / 2.0)) * static
    assert driver.integrity_trace.peak_fastener_load[0] == pytest.approx(forces.max(), rel=1e-12)
    assert len(driver.integrity_trace.requests) == 0
    assert [change for change in _changes(driver) if change[1].startswith("load_released")] == []
    line = next(line for line in result.report.approximations if "fastener break (INT-030)" in line)
    assert f"composite M = {mass:.6g} kg" in line
    assert times[-1] == pytest.approx(0.3, abs=1e-12)


# ===== Post-run moments after a collapse (INT-029) ======================


@pytest.mark.req("INT-029")
def test_post_run_moments_use_the_collapsed_stiffness_from_its_row() -> None:
    # The tier 1 party reads M_j = k_j theta_j with k_j = r k from the tick after its request (its own stiffness
    # request applied at the start of its next step, core/integrity/CLAUDE.md): the post-run check reads the same
    # value from the recorded `spring_stiffness` event's row on, and the built k before.
    model = cantilever_model()
    chain = node_chains(model)["arm"]
    k = float(chain.stiffness)
    rows, n, r = 6, 8, 0.25
    collapse_row = 3

    class Event:
        def __init__(self, detail: str) -> None:
            self.kind = "model_change"
            self.detail = detail

    events = tuple((collapse_row, Event(f"spring_stiffness spring {j} value {r * k!r}")) for j in range(n))
    stiffness = spring_stiffness(model, events, rows, [0])["arm"]
    assert np.all(np.isnan(stiffness[:collapse_row]))
    assert np.all(stiffness[collapse_row:] == r * k)
    angles = 1e-3 * (np.arange(n, dtype=np.float64) + 1.0)
    total = 1 + chain.first_body + chain.count
    orientations = np.tile(np.asarray([1.0, 0.0, 0.0, 0.0]), (rows, total, 1))
    absolute = np.cumsum(angles)
    for j in range(n):
        half = (absolute[j] + math.atan2(chain.orientation[3], chain.orientation[0]) * 2.0) / 2.0
        orientations[:, chain.first_body + j, :] = [math.cos(half), 0.0, 0.0, math.sin(half)]
    bodies = BodyPoses(np.zeros((rows, total, 3)), orientations)
    section = section_properties(model.lumped_members[0].section)
    member = MemberInputs("arm", "steel", section, ((0.0, "clamped"),), None, nodes=chain, spring_stiffness=stiffness)
    moments, _ = node_moments(member, bodies)
    reference, _ = node_moments(MemberInputs("arm", "steel", section, ((0.0, "clamped"),), None, nodes=chain), bodies)
    np.testing.assert_array_equal(moments[:collapse_row], reference[:collapse_row])
    np.testing.assert_allclose(moments[collapse_row:], r * reference[collapse_row:], rtol=1e-9, atol=0.0)
    np.testing.assert_allclose(reference[0], k * angles, rtol=1e-9, atol=0.0)
    wrong = MemberInputs(
        "arm", "steel", section, ((0.0, "clamped"),), None, nodes=chain, spring_stiffness=stiffness[:, :2]
    )
    with pytest.raises(IntegrityError):
        node_moments(wrong, bodies)
