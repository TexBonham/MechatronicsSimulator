"""A brake's holding stiffness after a fixed payload's mass change (TST-052, SIG-020; brief M7-S1).

The held brake is a joint drive tau = K_b (rest - theta) solved at the step's end state (PHY-034), K_b = 100 / (A0 h^2)
with A0 = 1 / J_s and J_s = J + I_o / N^2 the shaft's inertia with the driven link's reflected through the gear
(SIG-020, BLD-035). A payload fixed to the link counts in I_o, so a mass change moves J_s from J_1 to J_2 and the brake
sized at the start would keep K_1 = 100 J_1 / h^2 against J_2. What that costs, on J_s theta'' = L - K theta in
backward Euler, x the shaft's sag and L its load torque:

- the sag is L_2 / K_1 = (J_2 / J_1) L_2 / K_2, too large by J_2 / J_1 after mass is added, too small after it is
  removed;
- the scheme's roots, z^2 (1 + kappa) - 2 z + 1 = 0 with kappa = K h^2 / J_2 = 100 J_1 / J_2, have |z| =
  1 / sqrt(1 + kappa) < 1 for every kappa > 0: softer or stiffer, the implicit drive never leaves its stability limit
  (it has none), it only settles slower (|z| = 0.0995 as designed) or faster;
- the torque held at rest is L_2 whatever K_b is, and slip is judged on it, so the holding torque does not move.

The design here is horizontal: a link (mass LINK_MASS, centre LINK_ARM from the joint) with a small tip body fixed at
TIP_ARM along it, both on a revolute joint about z, geared N : 1 (efficiency 1, stiffness k) to a shaft with the
brake. The payload hangs from the tip: a box of edge a, its centre drop d below the tip (BLD-036, d = half the tip
box's diagonal + a / 2 + 0.01 m), so I_o(m) = LINK_IC + LINK_MASS LINK_ARM^2 + TIP_I + TIP_MASS TIP_ARM^2
+ m (a^2 / 6 + TIP_ARM^2 + d^2), and at the link angle theta_o (negative: it hangs on the gear's stretch) the load is
L_o(m) = g (LINK_MASS LINK_ARM cos + TIP_MASS TIP_ARM cos + m (TIP_ARM cos + d sin))(theta_o), L = L_o / N on the
shaft (ruling 47: at standstill the gear's gain is 1 / N exactly).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim import _core as core
from mechsim.builder.payload import with_payload
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.core_wiring import RemassedBrake, brake_mass_changes, brake_parameters, joint_places
from mechsim.testing.runner import Services, prepare, run_case
from mechsim.testing.schema import ROOT
from tests.reference.gear_support import (
    LINK_IC,
    LOGIC,
    RATE,
    SHAFT_IZZ,
    G,
    _declared,
    brake,
    geared_design,
    rotary_switch,
)

LINK_MASS = 0.1
LINK_ARM = 0.1
TIP_MASS = 0.05
TIP_ARM = 0.2
TIP_EDGE = 0.02
TIP_I = 1e-5
RATIO = 20.0
GEAR_STIFFNESS = 2000.0
EDGE = 0.1
DROP = TIP_EDGE * math.sqrt(3.0) / 2.0 + EDGE / 2.0 + 0.01
H = 1e-3
CHANGE = 0.05
END = 1.5
START_MASS = 0.4
GROWN = 3.0 * START_MASS

CASE = """id: B1
title: A braked geared link whose payload changes mass
design:
  name: geared_link
  version: 1.0.0
seed: 0
initial_state:
  joints:
    - joint: shaft_spin
      position: 0 rad
      velocity: 0 rad/s
    - joint: swing
      position: {swing!r} rad
      velocity: 0 rad/s
  payload:
    attached: true
    body: tip
    mass: {mass!r} kg
{faults}rates:
  physics_step: 1 ms
physics:
  adapter: native
  static_start: true
  substeps: {substeps}
integrity:
  evaluate_from: 2 ms
end:
  at: {end!r} s
  max_duration: 2 s
criteria:
  - name: shaft_reported
    check: value
    quantity: joint:shaft_spin.position
    statistic: final
    comparison: at_most
    limit: 10000 rad
"""


def _inertia(mass: float) -> float:
    """J_s, the shaft's inertia with the link's, the tip's and the payload's reflected (module docstring)."""
    link = LINK_IC + LINK_MASS * LINK_ARM**2 + TIP_I + TIP_MASS * TIP_ARM**2
    return SHAFT_IZZ + (link + mass * (EDGE**2 / 6.0 + TIP_ARM**2 + DROP**2)) / RATIO**2


def _stiffness(mass: float) -> float:
    return 100.0 * _inertia(mass) / (H * H)


def _load(mass: float, theta: float) -> float:
    """The shaft's static load torque L_o / N at the link angle `theta`."""
    along = (LINK_MASS * LINK_ARM + (TIP_MASS + mass) * TIP_ARM) * math.cos(theta)
    return G * (along + mass * DROP * math.sin(theta)) / RATIO


def _design(torque: float, damping_ratio: float) -> dict[str, Any]:
    gear = {
        "ratio": f"{RATIO}",
        "efficiency": "1",
        "stiffness": f"{GEAR_STIFFNESS} N*m/rad",
        "damping_ratio": f"{damping_ratio}",
    }
    never = rotary_switch("3 rad", True)
    held = brake(torque)
    for component in (never, held):
        component.pop("signals")
    data = geared_design(LINK_MASS, LINK_ARM, False, gear=gear, components=[never, held])
    data["wiring"] = [
        {"source": "switch.out", "destination": "brake.release"},
        {"source": "logic_psu.v_out", "destination": "brake.vcc"},
        {"source": "logic_psu.gnd", "destination": "brake.ground"},
    ]
    data["power"]["rails"][0]["consumers"] = ["brake"]
    data["bodies"].append(
        {
            "name": "tip",
            "material": "aluminium_6063_t5_extrusion",
            "process": {"kind": "extrusion"},
            "geometry": {
                "kind": "primitives",
                "shapes": [{"shape": "box", "position": ["0 m", "0 m", "0 m"], "size": [f"{TIP_EDGE} m"] * 3}],
            },
            "mass_properties": _declared(TIP_MASS, (0.0, 0.0, 0.0), TIP_I),
        }
    )
    data["joints"].append(
        {
            "name": "tip_fixed",
            "type": "fixed",
            "parent": "link",
            "child": "tip",
            "placement": {"position": [f"{TIP_ARM} m", "0 m", "0 m"]},
        }
    )
    return data


class _NullControlled(CoreDriver):
    """The runner's driver with the core's null controller on the logic rail, since the design has no firmware."""

    def _register_signals(self, kernel: Any, *arguments: Any) -> None:
        super()._register_signals(kernel, *arguments)
        runtime = core.make_controller_runtime("null", core.Rate(RATE))
        firmware = core.FirmwareImage()
        firmware.path = "firmware/app"
        firmware.tick_hz = RATE
        runtime.load(firmware)
        config = core.ControllerPartyConfig()
        config.rail = LOGIC
        kernel.register_party(core.ControllerParty(runtime, config))


class _Run:
    """A run's recorded shaft and link angles, the brake's drive torque and the tip's payload reaction, per row."""

    def __init__(self, driver: CoreDriver, report: Any, torques: list[float]) -> None:
        self.report = report
        view = driver.recording()
        self.times = np.asarray(view.times(), dtype=np.float64)
        rows = len(self.times)
        series = view.recording.series
        joints = series["physics/joint_positions"]
        names = [str(name) for name in joints.names]
        values = np.asarray(joints.values, dtype=np.float64).reshape(rows, -1)
        self.shaft = values[:, names.index("shaft_spin")]
        self.link = values[:, names.index("swing")]
        self.torque = np.asarray(torques, dtype=np.float64)
        assert len(self.torque) == rows
        reactions = np.asarray(series["physics/joints/reaction_force"].values, dtype=np.float64)
        self.weight = np.zeros(rows)
        if "payload_fixed" in names:
            self.weight = reactions.reshape(rows, len(names), 3)[:, names.index("payload_fixed"), 1]


def _run(
    tmp_path: Path,
    changes: list[tuple[float, float]],
    torque: float = 0.5,
    damping_ratio: float = 0.7,
    substeps: int = 1,
    end: float = END,
) -> _Run:
    tmp_path.mkdir(parents=True, exist_ok=True)
    designs = tmp_path / "designs"
    folder = designs / "geared_link"
    folder.mkdir(parents=True)
    (folder / "design.yaml").write_text(json.dumps(_design(torque, damping_ratio)), encoding="utf-8")
    faults = ""
    for at, mass in changes:
        faults += f"  - kind: payload_change\n    start: {at!r} s\n    target: tip\n    mass: {mass!r} kg\n"
    if faults:
        faults = f"faults:\n{faults}"
    stretch = -_load(START_MASS, 0.0) * RATIO / GEAR_STIFFNESS
    case = tmp_path / "B1.yaml"
    case.write_text(
        CASE.format(swing=stretch, mass=START_MASS, faults=faults, substeps=substeps, end=end), encoding="utf-8"
    )
    torques: list[float] = []

    def torque_of(row: Any) -> None:
        drives = row.to_dict(coupling=False)["physics"]["joint_drive_torques"]
        torques.append(sum(float(drive["torque"]) for drive in drives))

    driver = _NullControlled((torque_of,), designs)
    result: Any = run_case(case, Services(lambda: driver, core_builder, RecordArchiver(designs), designs), None, None)
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    return _Run(driver, result.report, torques)


@pytest.mark.req("TST-052", "SIG-020")
@pytest.mark.parametrize("factor", [3.0, 0.25])
def test_a_braked_joint_sags_by_the_new_inertias_stiffness(tmp_path: Path, factor: float) -> None:
    """The brake engages on the first row (a switch the link never reaches holds its release low) at rest = the shaft's
    start, 0 rad exactly, and never slips. After the change and the gear's ring-down the shaft rests at -L_2 / K_2,
    K_2 = 100 J_s(m_2) / h^2 and L_2 at the measured link angle; before it at -L_1 / K_1 (the static start's). The
    ring-down of the link on the gear, omega^2 = k / I_o, decays at zeta omega + omega^2 h / 2, at least 50 1/s at the
    heaviest mass (I_o = 0.062 kg m^2, zeta = 0.2: 36 + 16), so 1.45 s leaves under e^-70 of it. Statics to round-off:
    the angles and torques carry 1e-16 relative, the solver's residual about 1e-12 of them, so 1e-9 relative. The stale
    stiffness would give J_2 / J_1 times the sag, printed."""
    grown = factor * START_MASS
    run = _run(tmp_path, [(CHANGE, grown)])
    before = int(np.flatnonzero(run.times < CHANGE - H / 2.0)[-1])
    for row, mass in ((before, START_MASS), (-1, grown)):
        load = _load(mass, float(run.link[row]))
        target = -load / _stiffness(mass)
        print(
            f"TST-052 sag at {run.times[row]:.4g} s, {mass} kg: closed form L / K_b {target:.12g} rad, measured "
            f"{run.shaft[row]:.12g} rad; with the start's stiffness {-load / _stiffness(START_MASS):.12g} rad"
        )
        assert run.shaft[row] == pytest.approx(target, rel=1e-9)
        assert run.torque[row] == pytest.approx(load, rel=1e-9)
    ratio = _inertia(grown) / _inertia(START_MASS)
    assert abs(ratio - 1.0) > 0.2


@pytest.mark.req("TST-052", "SIG-020")
@pytest.mark.parametrize("substeps", [1, 3])
def test_the_stiffness_changes_on_the_row_the_new_mass_first_moves(tmp_path: Path, substeps: int) -> None:
    """The held drive's torque is K_b (0 - theta) at the step's end, so each row's K_b is -tau / theta. The row at the
    fault's tick t_c is the last the engine steps with m_1 and the row at t_c + h the first with m_2 (TST-052): the
    same rows are the last at K_1 and the first at K_2, the payload's reaction and the stiffness together; then K_3 and
    back to K_1 at the start's mass. A quotient of two recorded numbers of one law: round-off, 1e-9 relative. With
    several engine steps per tick the drive law reaches the tick's stiffness on its last engine step (ruling 49), the
    row's."""
    changes = [(0.05, 1.2), (0.08, 0.1), (0.11, START_MASS)]
    run = _run(tmp_path, changes, substeps=substeps, end=0.15)
    masses = np.full(len(run.times), START_MASS)
    for at, mass in changes:
        masses[run.times > at + H / 2.0] = mass
    held = slice(2, None)
    measured = -run.torque[held] / run.shaft[held]
    expected = np.asarray([_stiffness(float(mass)) for mass in masses[held]])
    for at, mass in changes:
        row = int(np.argmin(np.abs(run.times - at)))
        print(
            f"TST-052 row {run.times[row]:.4g} s: K_b {measured[row - 2]:.9g}, row {run.times[row + 1]:.4g} s: "
            f"{measured[row - 1]:.9g} N m/rad, closed form at {mass} kg {_stiffness(mass):.9g}"
        )
    np.testing.assert_allclose(measured, expected, rtol=1e-9, atol=0.0)
    held_mass = START_MASS
    for at, mass in changes:
        row = int(np.argmin(np.abs(run.times - at)))
        assert run.weight[row] == pytest.approx(held_mass * G, rel=0.1)
        assert abs(run.weight[row + 1] / (held_mass * G) - 1.0) > 0.3
        held_mass = mass


@pytest.mark.req("TST-052", "SIG-020")
def test_the_grown_payload_is_held_up_to_the_rated_torque(tmp_path: Path) -> None:
    """Slip is judged on the drive's torque, so a grown payload is held while its load, transient included, stays under
    the rated torque T_b, and slips above it. The mass change steps the gear's spring load from L_1 to L_2: the link on
    the held shaft is k, I_2 and the D sized at build for zeta at I_b, the link's and tip's own inertia without the
    case's payload (BLD-041), so zeta_2 = zeta sqrt(I_b / I_2) and
    the load peaks at most at P = L_2 + (L_2 - L_1) exp(-pi zeta_2 / sqrt(1 - zeta_2^2)) (backward Euler only adds
    damping; the shaft's own motion, kappa = 100, is 1 percent of L_2 - L_1 at most and damped by 0.1 per step). With
    T_b 2 percent above P the shaft stays in the hold band L_2 / K_2; with T_b 2 percent under L_2 it slips: from rest
    under L_2 - T_b it turns (L_2 - T_b) t^2 / (2 J_2) in t, 4e3 bands in 0.2 s, and does not stop."""
    zeta = 0.7
    built, grown = [(_inertia(mass) - SHAFT_IZZ) * RATIO**2 for mass in (0.0, GROWN)]
    zeta_2 = zeta * math.sqrt(built / grown)
    low, high = _load(START_MASS, 0.0), _load(GROWN, 0.0)
    peak = high + (high - low) * (math.exp(-math.pi * zeta_2 / math.sqrt(1.0 - zeta_2**2)) + 0.01)
    band = high / _stiffness(GROWN)
    holds = _run(tmp_path / "holds", [(CHANGE, GROWN)], torque=1.02 * peak, damping_ratio=zeta)
    slips = _run(tmp_path / "slips", [(CHANGE, GROWN)], torque=0.98 * high, damping_ratio=zeta, end=0.4)
    reached = float(np.max(np.abs(holds.torque)))
    print(
        f"rated {1.02 * peak:.6g} N m: load {high:.6g}, peak bound {peak:.6g}, reached {reached:.6g} N m, shaft at "
        f"{holds.shaft[-1]:.6g} rad, band {band:.6g}; rated {0.98 * high:.6g} N m: shaft at {slips.shaft[-1]:.6g} rad"
    )
    assert reached <= peak
    assert holds.shaft[-1] == pytest.approx(-_load(GROWN, float(holds.link[-1])) / _stiffness(GROWN), rel=1e-9)
    assert abs(slips.shaft[-1]) > 1e3 * band


@pytest.mark.req("TST-052")
def test_a_change_to_the_same_mass_leaves_the_built_in_brake(tmp_path: Path) -> None:
    """A change that brings no new mass, and a release to 0 kg (the payload is then welded and enters no brake), leave
    the brake the C++ built-in alone: no component on the Python tier, and the same-mass run's angles and torques bit
    for bit the run's without a fault. A changing mass puts the brake there and the report says so (LIB-009)."""
    plain = _run(tmp_path / "plain", [], end=0.1)
    same = _run(tmp_path / "same", [(CHANGE, START_MASS)], end=0.1)
    released = _run(tmp_path / "released", [(CHANGE, 0.0)], end=0.1)
    changed = _run(tmp_path / "changed", [(CHANGE, GROWN)], end=0.1)
    for name in ("shaft", "link", "torque"):
        assert getattr(plain, name).tobytes() == getattr(same, name).tobytes(), name
        until = plain.times < CHANGE + H / 2.0
        assert getattr(plain, name)[until].tobytes() == getattr(changed, name)[until].tobytes(), name
    for run in (plain, same, released):
        assert [note for note in run.report.notes if note.startswith("slow path")] == []
    (note,) = [note for note in changed.report.notes if note.startswith("slow path")]
    print(note)
    assert note.startswith("slow path: 1 component(s) on the Python tier: brake (brake, ")
    for run in (plain, same, released, changed):
        assert not any("inverse inertia stays" in line for line in run.report.approximations)


@pytest.mark.req("TST-052", "BLD-035")
def test_a_belts_brake_takes_the_new_mass_through_the_pulley_radius() -> None:
    """The gantry's lift brake on its belt: 1 / A0 = J + m c^2 (c the pulley radius, m all the belt carries), so each
    change of the hook's payload by dm moves 1 / A0 by dm c^2, whatever the rest. Sums and quotients of values within
    one decade: 1e-9 relative. The changes come out of time order and one repeats the mass in force; none of them
    touches another component, and without a fixed payload or a change there is nothing to follow."""
    build: Any = core_builder(prepare(ROOT / "test_cases" / "gantry" / "G3.yaml").design)
    instances = {instance.name: instance for instance in build.wiring.instances}
    model = with_payload(build.physics, "payload", "hook", 1.0, fixed=True)
    places, _ = joint_places(model)
    lift = instances["lift_brake"]
    start = 1.0 / brake_parameters(lift, places, model)["inverse_inertia"]
    radius = next(belt.pulley_radius for belt in model.transmissions if belt.shaft_joint == lift.acts_on)
    changes = [(300, 1.0), (100, 3.0), (200, 3.0)]
    found = brake_mass_changes(lift, places, model, "payload", changes)
    assert [tick for tick, _ in found] == [100, 300]
    grown, back = [1.0 / brake_parameters(lift, places, changed)["inverse_inertia"] for _, changed in found]
    print(f"TST-052 belt: 1 / A0 grows by {grown - start:.12g} kg m^2, closed form {2.0 * radius**2:.12g}")
    assert grown - start == pytest.approx(2.0 * radius**2, rel=1e-9)
    assert back == start
    assert brake_mass_changes(instances["load_cell"], places, model, "payload", changes) == []
    assert brake_mass_changes(lift, places, model, None, changes) == []
    assert brake_mass_changes(lift, places, model, "payload", []) == []


def _brake(inverse_inertia: float) -> Any:
    return core.make_signal_component(
        "brake",
        "holder",
        {
            "joint": 0,
            "brake_torque": 1.0,
            "engage_delay": 0.002,
            "release_delay": 0.003,
            "power_off_engaged": True,
            "inverse_inertia": inverse_inertia,
        },
    )


def _state(angle: float, torque: float) -> Any:
    state = core.PhysicsOutputs()
    state.joint_positions = [angle]
    applied = core.JointDriveTorque()
    applied.joint = 0
    applied.torque = torque
    state.joint_drive_torques = [applied]
    return state


@pytest.mark.req("TST-052", "SIG-020")
def test_the_change_moves_the_stiffness_and_no_other_state_of_the_brake() -> None:
    """One recorded history (engaged at rest, slipping on 1.5 N m over a 1 N m brake, sticking when the joint stops,
    released, moving, engaged on the moving joint, stuck again) given to a brake of A0 = 500, one of 2000 and the one
    that changes from the first to the second at each tick in turn: engaged and torque outputs and every held rest are
    the same for all, only the stiffness is 100 / (A0 h^2) of the mass in force. So a change in a hold, a slip or a
    delay carries the state over, whatever the tick."""
    angles = [0.3, 0.3, 0.3, 0.31, 0.33, 0.36, 0.36, 0.36, 0.36, 0.4, 0.45, 0.5, 0.55, 0.6, 0.62, 0.62, 0.62]
    torques = [0.0, 0.5, 1.5, 1.0, 1.0, 1.0, 1.0, 0.2, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.3]
    release = [0.0] * 5 + [1.0] * 5 + [0.0] * 7
    clock = core.ComponentClock()
    clock.base_rate = core.Rate(1000)
    clock.period = core.Duration(1)

    def history(component: Any) -> list[tuple[list[float], list[tuple[float, float]]]]:
        component.start(clock)
        rows = []
        for tick, (angle, torque, level) in enumerate(zip(angles, torques, release, strict=True)):
            component.begin_tick(core.SimTime(tick))
            component.set_inputs([level, 24.0])
            component.sample(_state(angle, torque))
            component.latch_outputs()
            assert component.take_notes() == []
            drives = [(drive.rest, drive.stiffness) for drive in component.joint_drives()]
            rows.append((list(component.output_values()), drives))
        return rows

    light, heavy = history(_brake(2000.0)), history(_brake(500.0))
    kinds = set()
    for soft, stiff in zip(light, heavy, strict=True):
        assert soft[0] == stiff[0]
        assert len(soft[1]) == len(stiff[1])
        for (rest_soft, k_soft), (rest_stiff, k_stiff) in zip(soft[1], stiff[1], strict=True):
            assert k_stiff == pytest.approx(4.0 * k_soft, rel=1e-12)
            holding = k_soft == pytest.approx(100.0 / (2000.0 * H * H), rel=1e-12)
            kinds.add(holding)
            if holding:
                assert rest_soft == rest_stiff
    assert kinds == {True, False}
    assert any(len(row[1]) == 0 for row in light)
    ticks = len(angles)
    for tick in range(ticks + 1):
        first = max(tick - 1, 0)
        assert history(RemassedBrake(_brake(2000.0), [(tick, _brake(500.0))])) == light[:first] + heavy[first:], tick
    twice = [(3, _brake(500.0)), (9, _brake(2000.0))]
    assert history(RemassedBrake(_brake(2000.0), twice)) == light[:2] + heavy[2:8] + light[8:]


@pytest.mark.req("TST-052")
@pytest.mark.parametrize(("change", "first"), [(0, 0), (4, 0), (5, 1), (8, 1), (9, 2)])
def test_the_change_takes_the_first_physics_step_at_or_after_its_tick(change: int, first: int) -> None:
    """Base ticks finer than the layer's period (4 base ticks, layer and physics steps at 0, 4, 8, 12): physics takes a
    change at base tick c in its first step at or after c and applies there the drive the layer published one step
    before, so the layer step to change at is the first s with 4 s + 4 >= c; at c = 0 the first step of all."""
    clock = core.ComponentClock()
    clock.base_rate = core.Rate(4 * RATE)
    clock.period = core.Duration(4)
    holder = RemassedBrake(_brake(2000.0), [(change, _brake(500.0))])
    holder.start(clock)
    stiffness = []
    for step in range(4):
        holder.begin_tick(core.SimTime(4 * step))
        holder.set_inputs([0.0, 24.0])
        holder.sample(_state(0.1, 0.0))
        holder.latch_outputs()
        (drive,) = holder.joint_drives()
        stiffness.append(drive.stiffness)
    expected = [100.0 / (2000.0 * H * H)] * first + [100.0 / (500.0 * H * H)] * (4 - first)
    assert stiffness == pytest.approx(expected, rel=1e-12)
