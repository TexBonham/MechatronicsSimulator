"""Tier 2 fastener break through the real stack (INT-030, brief M4-I6 follow-up): `CoreDriver` builds a fastening
listed under `fastener_break` as a releasable weld (`builder.breakable`), the tier 1 party requests the release and
physics records it; without the entry the same design runs on its rigid joint with no line. Also the post-run spring
moments after a buckling collapse (INT-029): r k times the recorded rotation from the collapse row on."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.integrity.beam import node_moments
from mechsim.integrity.inputs import BODY_POSITION, node_chains, section_properties, spring_stiffness
from mechsim.integrity.plugin import BodyPoses, IntegrityError, MemberInputs
from mechsim.integrity.service import IntegrityService
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.runner import Services, run_case
from tests.unit.test_integrity_tier1 import cantilever_model

# A 0.1 m steel cube (steel_8_8_fastener, 7850 kg/m^3: m = 7.85 kg, m g = 77.0085 N) on the fixed joint `block_mount`
# of a post fixed to the world, gravity -y. The weld is exact at rest (m g, ENG-035) once its start transient has
# decayed (critically damped at 1 kHz: far below 1e-9 of m g within 0.1 s), so with B = 70 N < m g the load already
# exceeds B; the evaluation start 0.1 s holds the release back (ruling 72) and the first row at or after it, 100 ms,
# is the first counted tick past B: the request goes out there and physics lists the release in the next row, 101 ms.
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
rates:
  physics_step: 1 ms
physics:
  adapter: native
end:
  at: 0.15 s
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
        breaking_load: 70 N
"""
WEIGHT = 7850.0 * 1e-3 * 9.81


def _run(tmp_path: Path, integrity: str | None) -> tuple[Any, CoreDriver]:
    folder = tmp_path / "designs" / "bolted_block"
    folder.mkdir(parents=True)
    (folder / "design.yaml").write_text(DESIGN, encoding="utf-8")
    if integrity is not None:
        (folder / "integrity.yaml").write_text(integrity, encoding="utf-8")
    case = tmp_path / "B1.yaml"
    case.write_text(CASE, encoding="utf-8")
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


def _heights(driver: CoreDriver) -> tuple[Any, Any]:
    """Times and the block's (body 1) world y per row."""
    view = driver.recording()
    times = np.asarray(view.times(), dtype=np.float64)
    positions = np.asarray(view.recording.series[BODY_POSITION].values, dtype=np.float64).reshape(len(times), -1, 3)
    return times, positions[:, 1, 1]


@pytest.mark.req("INT-030", "BLD-031", "TST-044")
def test_a_listed_mount_breaks_at_the_evaluation_start_and_the_block_falls_free(tmp_path: Path) -> None:
    result, driver = _run(tmp_path, BREAK)
    trace = driver.integrity_trace
    assert len(trace.requests) == 1
    released = [change for change in _changes(driver) if change[1].startswith("load_released")]
    assert len(released) == 1
    assert released[0][0] == pytest.approx(0.101, abs=1e-12)
    assert released[0][1] == "load_released payload 1 value 0"
    lines = [line for line in driver.approximations if line.startswith("integrity tier 2 fastener break (INT-030)")]
    assert len(lines) == 1
    assert "fastening 'block_mount' built breakable: 'block' welded to 'post'" in lines[0]
    assert lines[0] in result.report.approximations
    # Free after the release: the block falls; with g alone its height changes by g h^2 k (k + 1) / 2 + k h v_0 over k
    # steps (semi-implicit Euler), so after the 50 steps to 150 ms it has dropped at least g h^2 50 * 51 / 2 = 0.0125 m.
    times, heights = _heights(driver)
    # Row 101 ms already holds the first free step (released before it), row 100 ms the last welded state.
    at_release = int(np.argmin(np.abs(times - 0.100)))
    assert heights[-1] < heights[at_release] - 9.81 * 1e-6 * 50 * 51 / 2 + 1e-12
    assert abs(heights[at_release] - heights[0]) <= WEIGHT / (7.85 * (2 * math.pi * 1000.0) ** 2) * (1 + 1e-9)


@pytest.mark.req("INT-030", "BLD-031")
def test_without_the_entry_the_mount_stays_a_rigid_joint_and_no_line(tmp_path: Path) -> None:
    result, driver = _run(tmp_path, None)
    assert _changes(driver) == []
    assert not any("fastener break" in line for line in driver.approximations)
    _, heights = _heights(driver)
    assert np.all(heights == heights[0])
    assert result.report is not None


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
