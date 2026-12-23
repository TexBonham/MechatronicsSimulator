"""A payload attached at t = 0 that no fault releases is a fixed child of its carrier (ruling 24); a payload change to a
non-zero mass on it changes the child's mass at the fault's tick (TST-052, brief M6-S1), a change to 0 kg still
releases it (BLD-036). Oracle from statics, not from the code.

The carrier is a 0.1 m steel cube (steel_8_8_fastener, 7850 kg/m^3: m_c = 7.85 kg) on a frictionless, undamped
prismatic joint along world x; gravity is -y. Gravity and the payload's weight are normal to the joint's axis, so they
do no work on its one DOF: started at rest, the generalized force on it is 0 at every tick and the carrier and its
fixed child stay at rest whatever the payload's mass. At rest the fixed joint's reaction on the payload (parent on
child, world-aligned) is (0, m g, 0) and the carrier's joint carries the subtree, (0, (m_c + m) g, 0). Each is a
Newton-Euler recursion of a few products on magnitudes under 200 N, exact to round-off: 1e-9 relative (the TST-052 row)
is ~10^7 ulp and far below any physical term, so no settling is allowed or needed. The fault's tick t_c schedules the
change and the engine's model change is effective from the next step, so the row at t_c still reads m_1 and the row at
t_c + h is the first at m_2 (TST-052).
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.builder.payload import with_payload
from mechsim.design.schema import load_design
from mechsim.testing import core_wiring
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.runner import Services, run_case
from mechsim.testing.schema import CASE_PAYLOAD_BODY, DESIGNS_ROOT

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
    return _driven(case, designs)


def _driven(case: Path, designs: Path) -> CoreDriver:
    driver = CoreDriver(designs_root=designs)
    _completed(driver, case, designs)
    return driver


def _completed(driver: CoreDriver, case: Path, designs: Path) -> Any:
    result: Any = run_case(case, Services(lambda: driver, core_builder, RecordArchiver(designs), designs), None, None)
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    return result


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
    before = times < CHANGE + H / 2.0
    after = times > CHANGE + H / 2.0
    assert before.sum() > 10
    assert after.sum() > 10
    (at,) = np.flatnonzero(np.abs(times - CHANGE) < H / 2.0)
    assert times[at + 1] == pytest.approx(CHANGE + H, abs=H / 2.0)
    print(
        f"TST-052 row at t_c: payload {float(payload[at])!r} N target {M1 * G!r} N; "
        f"row at t_c + h: {float(payload[at + 1])!r} N target {M2 * G!r} N; bound {TOLERANCE!r} relative"
    )
    assert payload[at] == pytest.approx(M1 * G, rel=TOLERANCE, abs=0.0)
    assert payload[at + 1] == pytest.approx(M2 * G, rel=TOLERANCE, abs=0.0)
    assert support[at] == pytest.approx((CARRIER + M1) * G, rel=TOLERANCE, abs=0.0)
    assert support[at + 1] == pytest.approx((CARRIER + M2) * G, rel=TOLERANCE, abs=0.0)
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
    bit on every row up to and including the change's tick, compared as bytes (a NaN column is equal to itself)."""
    changed = _run(tmp_path / "fault", _case(f"{M2} kg")).recording()
    plain = _run(tmp_path / "plain", _case(None)).recording()
    times = np.asarray(changed.times(), dtype=np.float64)
    assert np.array_equal(times, np.asarray(plain.times(), dtype=np.float64))
    rows = int((times < CHANGE + H / 2.0).sum())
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


SWING_DESIGN = DESIGN.replace("name: slide_carrier", "name: swing_carrier").replace(
    """  - name: slide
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
""",
    """  - name: swing
    type: revolute
    parent: world
    child: carrier
    placement:
      position: [0 m, 1 m, 0 m]
    axis: [0.0, 0.0, 1.0]
    angular:
      - friction: 0 N*m
        damping: 0 N*m*s/rad
        backlash: 0 rad
""",
)
SWING_START = 0.3
SWING_BOUND = 1e-12


def _swing(tmp_path: Path, start_mass: float, change: float | None) -> Any:
    text = _case(None)
    if change is not None:
        text = CASE.replace(
            "{faults}",
            f"faults:\n  - kind: payload_change\n    start: 0 s\n    target: carrier\n    mass: {change} kg\n",
        )
    text = (
        text.replace("slide_carrier", "swing_carrier")
        .replace(
            "joint: slide\n      position: 0 m\n      velocity: 0 m/s",
            f"joint: swing\n      position: {SWING_START} rad\n      velocity: 0 rad/s",
        )
        .replace("mass: 2.5 kg", f"mass: {start_mass} kg")
        .replace("at: 0.1 s", "at: 1 s")
    )
    folder = tmp_path / "designs" / "swing_carrier"
    folder.mkdir(parents=True)
    (folder / "design.yaml").write_text(SWING_DESIGN, encoding="utf-8")
    case = tmp_path / "F2.yaml"
    case.write_text(text, encoding="utf-8")
    designs = tmp_path / "designs"
    driver = CoreDriver(designs_root=designs)
    result: Any = run_case(case, Services(lambda: driver, core_builder, RecordArchiver(designs), designs), None, None)
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    view = driver.recording()
    series = view.recording.series[JOINTS]
    values = np.asarray(series.values, dtype=np.float64).reshape(len(view.times()), -1)
    return values[:, [str(name) for name in series.names].index("swing")]


@pytest.mark.req("TST-052", "TST-020")
def test_a_change_at_t0_on_a_swinging_carrier_runs_as_the_payload_built_at_m2(tmp_path: Path) -> None:
    """The carrier swings on a frictionless revolute joint about world z from 0.3 rad; its centre is on the axis, so the
    hanging payload's weight drives the swing and its mass and inertia about the axis (m d^2 plus its own box inertia)
    both set the motion: theta'' = -m g d sin(theta) / (I_c + I_box(m) + m d^2), and I_box scales with m. A change to
    m_2 at t = 0 keeps q and v (v is 0 at the start) and scales the child's mass and inertia by m_2 / m_1, so from
    the first step it is the run built with m_2. The two differ only by the rounding of m_1 I / m_1 scaled against
    m_2 I (a few ulp, relative 1e-15); a 1 s run of a stable swing of amplitude 0.3 rad carries that to under
    1e-14 rad, so 1e-12 rad (the TST-052 row) is two orders above round-off. The m_1 run differs (the payload's mass is
    in the motion), so the equality is not vacuous: its frequency changes with m because I_c does not scale."""
    changed = _swing(tmp_path / "changed", M1, M2)
    built = _swing(tmp_path / "built", M2, None)
    light = _swing(tmp_path / "light", M1, None)
    assert changed.shape == built.shape == light.shape
    worst = float(np.max(np.abs(changed - built)))
    apart = float(np.max(np.abs(light - built)))
    print(
        f"TST-052 swing: change at t = 0 against the m_2 run, measured max |d theta| {worst!r} rad bound "
        f"{SWING_BOUND!r}; the m_1 run against the m_2 run {apart!r} rad"
    )
    assert worst <= SWING_BOUND
    assert apart > 1e3 * SWING_BOUND


# The shipped arm (designs/arm) held horizontal by its brakes, not homed: a shaft brake per joint, each shaft driving
# its link through a gear, so the shoulder's brake holds link1 and all on it and the elbow's holds link2 and the wrist.
ARM_CASE = """id: F3
title: A payload change on the arm with its brakes
design:
  name: arm
  version: 0.1.0
controller_mode: native
seed: 0
initial_state:
  joints:
    - joint: shoulder
      position: 0 rad
      velocity: 0 rad/s
    - joint: elbow
      position: 0 rad
      velocity: 0 rad/s
  controller:
    state: not_homed
  payload:
    attached: true
    body: {body}
    mass: 0.5 kg
{faults}physics:
  static_start: true
integrity:
  evaluate_from: 2 ms
end:
  at: 0.012 s
  max_duration: 0.012 s
criteria:
  - name: wrist_reported
    check: value
    quantity: pose:wrist.x
    statistic: final
    comparison: at_most
    limit: 2 m
"""


def _arm(tmp_path: Path, body: str, changes: list[tuple[float, float]]) -> tuple[Any, list[dict[str, Any]]]:
    """The run's report and its rows' `physics` dicts."""
    faults = ""
    for at, mass in changes:
        faults += f"  - kind: payload_change\n    start: {at} s\n    target: {body}\n    mass: {mass} kg\n"
    if faults:
        faults = f"faults:\n{faults}"
    case = tmp_path / "F3.yaml"
    case.write_text(ARM_CASE.replace("{faults}", faults).replace("{body}", body), encoding="utf-8")
    rows: list[dict[str, Any]] = []
    driver = CoreDriver((lambda row: rows.append(row.to_dict(coupling=False)["physics"]),), DESIGNS_ROOT)
    return _completed(driver, case, DESIGNS_ROOT).report, rows


def _python_tier(report: Any) -> list[str]:
    """The instances the report names on the Python tier (LIB-009)."""
    (line,) = [note for note in report.notes if note.startswith("slow path: ")] or [": "]
    return re.findall(r"(\w+) \(brake, \d+ per step\)", line)


@pytest.mark.req("TST-052", "BLD-035", "SIG-020")
@pytest.mark.parametrize(
    ("body", "followers"), [("wrist", ["shoulder_brake", "elbow_brake"]), ("link1", ["shoulder_brake"])]
)
def test_each_brake_that_holds_the_payload_follows_its_mass(tmp_path: Path, body: str, followers: list[str]) -> None:
    """The held brake's drive is tau = K_b (rest - theta) with K_b = 100 / (A0 h^2) (SIG-020), rest its shaft's start
    coordinate, so each row's K_b is tau / (rest - theta). A0 at each mass is the brake's in a model built with the
    payload at that mass, a route that never changes a mass in place. A brake that holds the payload has the A0 of the
    mass in force, first on the row after the change's tick; for a payload on link1 the elbow's keeps the one it has.
    The faults are out of time order, one brings no new mass and the last returns to the start's. Shaft angles differ
    from rest by 1e-7 rad or more near coordinates of 0 rad: 1e-9 relative."""
    changes = [(0.009, 0.5), (0.003, 0.75), (0.005, 0.75), (0.006, 0.25)]
    report, rows = _arm(tmp_path, body, changes)
    assert _python_tier(report) == followers
    assert not any("inverse inertia" in line for line in (*report.approximations, *report.notes))
    build: Any = core_builder(load_design(DESIGNS_ROOT / "arm" / "design.yaml"), "native")
    for name in ("shoulder_brake", "elbow_brake"):
        instance = next(item for item in build.wiring.instances if item.name == name)
        stiffness = {}
        for mass in (0.5, 0.75, 0.25):
            model = with_payload(build.physics, CASE_PAYLOAD_BODY, body, mass, fixed=True)
            places, _ = core_wiring.joint_places(model)
            params = core_wiring.brake_parameters(instance, places, model)
            stiffness[mass] = 100.0 / (params["inverse_inertia"] * H * H)
        assert (len(set(stiffness.values())) == 3) == (name in followers)
        for index, row in enumerate(rows[2:], start=2):
            at = (index + 1) * H
            force = 0.5
            for since, mass in sorted(changes):
                if at > since + H / 2.0:
                    force = mass
            joint = params["joint"]
            torque = next(drive["torque"] for drive in row["joint_drive_torques"] if drive["joint"] == joint)
            sag = rows[0]["joint_positions"][joint] - row["joint_positions"][joint]
            print(f"{name} {at:.3f} s, {force} kg: K_b {torque / sag:.9g}, closed form {stiffness[force]:.9g} N m/rad")
            assert abs(sag) > 1e-8
            assert torque / sag == pytest.approx(stiffness[force], rel=1e-9)


@pytest.mark.req("TST-052")
def test_no_brake_follows_without_a_new_mass_or_without_a_brake(tmp_path: Path) -> None:
    """No fault, a change to the start's own mass, a release to 0 kg (the payload is then welded, which no brake
    counts) and a mass change on a design with no brake each leave every component the C++ built-in it was."""
    for name, changes in (("plain", []), ("same", [(0.003, 0.5)]), ("release", [(0.003, 0.0)])):
        folder = tmp_path / name
        folder.mkdir()
        assert _python_tier(_arm(folder, "wrist", changes)[0]) == [], name
    slide = tmp_path / "slide" / "designs" / "slide_carrier"
    slide.mkdir(parents=True)
    (slide / "design.yaml").write_text(DESIGN, encoding="utf-8")
    case = tmp_path / "F1.yaml"
    case.write_text(_case(f"{M2} kg"), encoding="utf-8")
    assert _python_tier(_completed(CoreDriver(designs_root=slide.parent), case, slide.parent).report) == []
