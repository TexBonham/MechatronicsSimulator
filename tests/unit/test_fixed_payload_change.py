"""A payload attached at t = 0 that no fault releases is a fixed child of its carrier (ruling 24); a payload change to a
non-zero mass on it changes the child's mass at the fault's tick (TST-052, brief M6-S1), a change to 0 kg still
releases it (BLD-036). Oracle from statics, not from the code.

The carrier is a 0.1 m steel cube (steel_8_8_fastener, 7850 kg/m^3: m_c = 7.85 kg) on a frictionless, undamped
prismatic joint along world x; gravity is -y. Gravity and the payload's weight are normal to the joint's axis, so they
do no work on its one DOF: started at rest, the generalized force on it is 0 at every tick and the carrier and its
fixed child stay at rest whatever the payload's mass. At rest the fixed joint's reaction on the payload (parent on
child, world-aligned) is (0, m g, 0) and the carrier's joint carries the subtree, (0, (m_c + m) g, 0). Each is a
Newton-Euler recursion of a few products on magnitudes under 200 N, exact to round-off: 1e-9 relative (the TST-052 row)
is ~10^7 ulp and far below any physical term, so no settling is allowed or needed: the reaction steps on the change's
tick.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.runner import Services, run_case

G = 9.81
CARRIER = 7850.0 * 0.1**3
M1 = 2.5
M2 = 5.216
CHANGE = 0.05
H = 1e-3
TOLERANCE = 1e-9
REACTION = "physics/joints/reaction_force"
JOINTS = "physics/joint_positions"

DESIGN = """name: slide_carrier
version: 1.0.0
source_hash: unset
status: draft
description: A steel cube on a frictionless slide normal to gravity (TST-052 test design).
environment:
  gravity: [0 m/s**2, -9.81 m/s**2, 0 m/s**2]
  ambient_temperature: 298.15 K
bodies:
  - name: carrier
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
  - name: slide
    type: prismatic
    parent: world
    child: carrier
    placement:
      position: [0 m, 1 m, 0 m]
    axis: [1.0, 0.0, 0.0]
    linear:
      - friction: 0 N
        damping: 0 N*s/m
        backlash: 0 m
"""

CASE = """id: F1
title: A fixed payload taking a mass change
design:
  name: slide_carrier
  version: 1.0.0
seed: 0
initial_state:
  joints:
    - joint: slide
      position: 0 m
      velocity: 0 m/s
  payload:
    attached: true
    body: carrier
    mass: 2.5 kg
{faults}rates:
  physics_step: 1 ms
physics:
  adapter: native
end:
  at: 0.1 s
  max_duration: 1 s
criteria:
  - name: carrier_reported
    check: value
    quantity: pose:carrier.y
    statistic: final
    comparison: at_most
    limit: 2 m
"""


def _case(mass: str | None) -> str:
    faults = ""
    if mass is not None:
        faults = f"faults:\n  - kind: payload_change\n    start: {CHANGE} s\n    target: carrier\n    mass: {mass}\n"
    return CASE.replace("{faults}", faults)


def _run(tmp_path: Path, case_text: str) -> CoreDriver:
    folder = tmp_path / "designs" / "slide_carrier"
    folder.mkdir(parents=True)
    (folder / "design.yaml").write_text(DESIGN, encoding="utf-8")
    case = tmp_path / "F1.yaml"
    case.write_text(case_text, encoding="utf-8")
    designs = tmp_path / "designs"
    driver = CoreDriver(designs_root=designs)
    result: Any = run_case(case, Services(lambda: driver, core_builder, RecordArchiver(designs), designs), None, None)
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    return driver


def _reactions(driver: CoreDriver) -> tuple[Any, Any, list[str]]:
    view = driver.recording()
    times = np.asarray(view.times(), dtype=np.float64)
    values = np.asarray(view.recording.series[REACTION].values, dtype=np.float64).reshape(len(times), -1, 3)
    names = [str(name) for name in view.recording.series[JOINTS].names]
    assert len(names) == values.shape[1]
    return times, values, names


def _vertical(values: Any, names: list[str], joint: str) -> Any:
    return values[:, names.index(joint), 1]


@pytest.mark.req("TST-052", "TST-020")
def test_a_fixed_payload_steps_its_reactions_from_m1_g_to_m2_g_on_the_change_tick(tmp_path: Path) -> None:
    times, values, names = _reactions(_run(tmp_path / "fault", _case(f"{M2} kg")))
    payload = _vertical(values, names, "payload_fixed")
    support = _vertical(values, names, "slide")
    before = times < CHANGE - H / 2.0
    after = times > CHANGE + H / 2.0
    assert before.sum() > 10
    assert after.sum() > 10
    print(
        f"TST-052 payload reaction before: target {M1 * G!r} N measured {float(payload[before].min())!r} to "
        f"{float(payload[before].max())!r} N; after: target {M2 * G!r} N measured {float(payload[after].min())!r} to "
        f"{float(payload[after].max())!r} N; bound {TOLERANCE!r} relative"
    )
    print(
        f"TST-052 support reaction before: target {(CARRIER + M1) * G!r} N "
        f"measured {float(support[before].max())!r} N; "
        f"after: target {(CARRIER + M2) * G!r} N measured {float(support[after].max())!r} N"
    )
    np.testing.assert_allclose(payload[before], M1 * G, rtol=TOLERANCE, atol=0.0)
    np.testing.assert_allclose(payload[after], M2 * G, rtol=TOLERANCE, atol=0.0)
    np.testing.assert_allclose(support[before], (CARRIER + M1) * G, rtol=TOLERANCE, atol=0.0)
    np.testing.assert_allclose(support[after], (CARRIER + M2) * G, rtol=TOLERANCE, atol=0.0)


@pytest.mark.req("TST-052")
def test_the_run_before_the_change_is_bit_for_bit_the_run_without_it(tmp_path: Path) -> None:
    """Naming the payload in `fixed_payloads` changes nothing until the change's tick: every dense series agrees bit for
    bit on every row before it, compared as bytes (a NaN column is equal to itself)."""
    changed = _run(tmp_path / "fault", _case(f"{M2} kg")).recording()
    plain = _run(tmp_path / "plain", _case(None)).recording()
    times = np.asarray(changed.times(), dtype=np.float64)
    assert np.array_equal(times, np.asarray(plain.times(), dtype=np.float64))
    rows = int((times < CHANGE - H / 2.0).sum())
    compared = 0
    for name, series in changed.recording.series.items():
        values = np.asarray(series.values)
        if values.shape[:1] != times.shape:
            continue
        other = np.asarray(plain.recording.series[name].values)
        assert values.dtype == other.dtype, name
        if values.dtype.kind == "O":
            assert values[:rows].tolist() == other[:rows].tolist(), name
        else:
            assert values[:rows].tobytes() == other[:rows].tobytes(), name
        compared += 1
    assert compared > 10
    assert REACTION in changed.recording.series


@pytest.mark.req("TST-052", "BLD-036")
def test_a_release_to_zero_still_releases_the_payload_welded_from_the_start(tmp_path: Path) -> None:
    """A payload a fault releases is welded from t = 0 (BLD-036): its joint is `payload_free`, `attached` goes false on
    the release, and the carrier alone on its slide then carries m_c g (no force along x after the release, so any
    velocity along the slide stays constant and the vertical reaction is the carrier's weight, round-off exact)."""
    driver = _run(tmp_path, _case("0 kg"))
    times, values, names = _reactions(driver)
    assert "payload_fixed" not in names
    view = driver.recording()
    attached = np.asarray(view.recording.series["physics/payloads/attached"].values).reshape(len(times))
    assert attached[times < CHANGE - H / 2.0].all()
    assert not attached[times > CHANGE + H / 2.0].any()
    support = _vertical(values, names, "slide")
    np.testing.assert_allclose(support[times > CHANGE + 1.5 * H], CARRIER * G, rtol=TOLERANCE, atol=0.0)
