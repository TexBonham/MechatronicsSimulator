"""Analytical references on the second design, the two-joint arm (brief M5-A2): the held extended pose's shaft load
torques and gear twist (ACC-050), the forward kinematics of the homed and target poses (ACC-047, ACC-048) and the
overload case's stall bounds (ACC-054), each against its closed form in `docs/spec/acc.md`, computed here from the
design's geometry and the catalog parts it names, never from a run. The runs are the arm's cases (`test_cases/arm/`,
A2, A3, A5 and A9), each under 10 s of wall time, so the tier runs them."""

import math

import numpy as np
import pytest

from mechsim.library.registry import default_registry
from mechsim.scoring.score import available_torque
from mechsim.testing.core_driver import CoreDriver
from mechsim.testing.schema import ROOT
from tests.conftest import CaseRuns

ARM = ROOT / "test_cases" / "arm"
G = 9.81
L1 = 0.30
L2 = 0.25
# Masses from designs/arm/design.yaml: 6063-T5 at 2690 kg/m^3 and 52100 steel at 7810 kg/m^3 (the material records'
# typical densities), boxes and cylinders as declared; the elbow drive's declared 0.902 kg plus its motor shaft.
ALUMINIUM = 2690.0
STEEL = 7810.0
M1 = ALUMINIUM * 0.300 * 0.030 * 0.010
C1 = 0.150
M_E = 0.902 + STEEL * math.pi * 0.0025**2 * 0.020
M2 = ALUMINIUM * 0.250 * 0.025 * 0.010
C2 = 0.125
M_W = ALUMINIUM * 0.020**3
DESIGN_LOAD = 0.575
GEAR = default_registry().part("gear_pair_generic_20to1").values
N = float(GEAR["ratio"])
ETA = float(GEAR["efficiency"])
K_GEAR = float(GEAR["stiffness"])
SHOULDER_MOTOR = default_registry().part("stepperonline_23hs22_2804s")
ELBOW_MOTOR = default_registry().part("stepperonline_17hs19_2004s1")
# A stepper's detent stiffness at its rest, K = T_h pi / (2 step), the full step 2 pi / 200 (ACC-050's motors' lag).
FULL_STEP = 2.0 * math.pi / 200.0
MICROSTEP = 2.0 * math.pi / (200.0 * 16.0 * N)
SWITCH_RESOLUTION = math.radians(0.1)


def _detent(part: object) -> float:
    return float(part.values["holding_torque"]) * math.pi / (2.0 * FULL_STEP)  # type: ignore[attr-defined]


def _torques(theta_1: float, theta_2: float, payload: float = DESIGN_LOAD) -> tuple[float, float]:
    """The static joint torques (ACC-048's general form): every mass the links carry about each joint."""
    outer = M2 * C2 + (M_W + payload) * L2
    tau_1 = G * (
        (M1 * C1 + M_E * L1 + (M2 + M_W + payload) * L1) * math.cos(theta_1) + outer * math.cos(theta_1 + theta_2)
    )
    tau_2 = G * outer * math.cos(theta_1 + theta_2)
    return tau_1, tau_2


def _fk(theta_1: float, theta_2: float) -> tuple[float, float]:
    return (
        L1 * math.cos(theta_1) + L2 * math.cos(theta_1 + theta_2),
        L1 * math.sin(theta_1) + L2 * math.sin(theta_1 + theta_2),
    )


def _run(case_runs: CaseRuns, case: str, bindings: dict[str, str] | None = None) -> CoreDriver:
    result, driver = case_runs.get(ARM / f"{case}.yaml", bindings)
    assert result.report is not None, result.score
    assert not result.report.errored, f"{case}: {result.report.error}"
    return driver


def _series(driver: CoreDriver, reference: str) -> tuple[np.ndarray, np.ndarray]:
    series = driver.recording().series(reference)
    return np.asarray(series.times, dtype=float), np.asarray(series.values, dtype=float)


def _hold_window(driver: CoreDriver) -> tuple[float, float]:
    """ACC-050's derived window: 5 s from 10.5 s after the arrival (the last motion end)."""
    arrival = max(float(event.time) for event in driver.recording().events() if event.kind == "motion_end")
    return arrival + 10.5, arrival + 15.5


def test_arm_oracles_reproduce_the_rows() -> None:
    """The closed forms here are the rows' (ACC-050: tau_1 = 6.9393 N m, tau_2 = 1.6691 N m, tau / n 0.34697 and
    0.08346 N m, sag 2.117 mm; ACC-048: IK (0.891231, -1.453863) rad; ACC-054: 1.774 kg, 1.513 kg, printed cut to their
    last digit: 1.77450 kg), recomputed from the design's geometry and the catalog to the rows' printed digits."""
    tau_1, tau_2 = _torques(0.0, 0.0)
    assert (round(tau_1, 4), round(tau_2, 4)) == (6.9393, 1.6691)
    assert (round(tau_1 / N, 5), round(tau_2 / N, 5)) == (0.34697, 0.08346)
    assert round((tau_1 * (L1 + L2) + tau_2 * L2) / K_GEAR * 1e3, 3) == 2.117
    x, y = _fk(0.891231, -1.453863)
    assert (round(x, 6), round(y, 6)) == (0.4, 0.1)
    assert abs(_stall_bound() - 1.774) < 1e-3
    assert abs(_brake_bound() - 1.513) < 1e-3


@pytest.mark.req("ACC-050")
@pytest.mark.req("PHY-033")
def test_arm_held_shaft_load_torques(case_runs: CaseRuns) -> None:
    """A5, the extended pose held at the design load: each shaft's load torque (`physics/transmissions/
    shaft_load_torque`, PHY-033) within 2 % of tau_i / n over ACC-050's derived window, no efficiency at rest (ruling
    47): the efficiency switch's creep decays from at most 1/eta - 1 = 11.1 % with tau = n F (1/eta - 1) / (omega_s K)
    = 6.12 s on the shoulder, inside 2 % from 6.12 ln(11.1 / 2) = 10.5 s after arrival."""
    driver = _run(case_runs, "A5")
    start, end = _hold_window(driver)
    stored = driver.recording().recording.series["physics/transmissions/shaft_load_torque"]
    times = np.asarray(driver.recording().series("joint:shoulder.position").times, dtype=float)
    inside = (times >= start) & (times <= end)
    rows = np.asarray(stored.values, dtype=float)[inside]
    for gear, tau in zip(("shoulder_gear", "elbow_gear"), _torques(0.0, 0.0), strict=True):
        load = rows[:, list(stored.names).index(gear)]
        oracle = tau / N
        worst = float(np.max(np.abs(load / oracle - 1.0)))
        print(
            f"A5 {gear}: tau/n {oracle:.6f} N m; measured {load.min():.6f} to {load.max():.6f} N m, worst {worst:.4%}"
        )
        assert worst <= 0.02


@pytest.mark.req("ACC-050")
def test_arm_extended_sag_against_the_gear_stiffness(case_runs: CaseRuns) -> None:
    """A5: each gear's twist at the held pose, the motor shaft's turn / n less the joint's, both from the first row (the
    start pose, each shaft placed at n times its joint's start with the gear unstretched), is the static joint torque
    over the gear stiffness, tau_i / k (3.470 and 0.835 mrad; the output-side spring carries the whole static load),
    within the 2 % of ACC-050's window, and the end-point sag it gives, (tau_1 (l_1 + l_2) + tau_2 l_2) / k = 2.117 mm,
    is the row's figure within the same 2 %."""
    driver = _run(case_runs, "A5")
    start, end = _hold_window(driver)
    twists = []
    for joint, tau in zip(("shoulder", "elbow"), _torques(0.0, 0.0), strict=True):
        times, output = _series(driver, f"joint:{joint}.position")
        _, motor = _series(driver, f"joint:{joint}_motor_spin.position")
        inside = (times >= start) & (times <= end)
        twist = (motor[inside] - motor[0]) / N - (output[inside] - output[0])
        oracle = tau / K_GEAR
        worst = float(np.max(np.abs(twist / oracle - 1.0)))
        print(
            f"A5 {joint} gear twist: tau/k {oracle:.7f} rad; measured {twist.min():.7f} to {twist.max():.7f}, "
            f"{worst:.4%}"
        )
        assert worst <= 0.02
        twists.append(float(np.mean(twist)))
    sag = twists[0] * (L1 + L2) + twists[1] * L2
    tau_1, tau_2 = _torques(0.0, 0.0)
    oracle = (tau_1 * (L1 + L2) + tau_2 * L2) / K_GEAR
    print(f"A5 end-point sag from the gears: {sag * 1e3:.4f} mm against {oracle * 1e3:.4f} mm")
    assert abs(sag / oracle - 1.0) <= 0.02


def _pose_budget(theta_1: float, theta_2: float) -> float:
    """The end point's distance from FK(theta) allowed by the row's budget (ACC-048): each joint off its commanded
    angle by its gear's twist tau_i / k, its motor's lag (tau_i / n) / K_i / n, one microstep and the homing origin
    (the switch resolution, 0.1 deg), moving the end point by at most abs(e_1) r + abs(e_2) l_2, r the shoulder to
    wrist distance."""
    tau_1, tau_2 = _torques(theta_1, theta_2)
    e_1 = abs(tau_1) / K_GEAR + abs(tau_1) / N / _detent(SHOULDER_MOTOR) / N + MICROSTEP + SWITCH_RESOLUTION
    e_2 = abs(tau_2) / K_GEAR + abs(tau_2) / N / _detent(ELBOW_MOTOR) / N + MICROSTEP + SWITCH_RESOLUTION
    return e_1 * math.hypot(*_fk(theta_1, theta_2)) + e_2 * L2


@pytest.mark.req("ACC-047")
@pytest.mark.req("ACC-048")
@pytest.mark.parametrize(("case", "commanded"), [("A2", (-1.6, -2.4)), ("A3", (0.891231, -1.453863))])
def test_arm_forward_kinematics(case_runs: CaseRuns, case: str, commanded: tuple[float, float]) -> None:
    """The homed pose (A2: the switch angles) and the target pose (A3: ACC-048's IK) at the run's end. The recorded end
    point is the FK of the recorded joint angles (rigid links: equal to 1e-9 m, rounding of 0.55 m in doubles is 1e-16
    m), and lies within the row's budget of the FK of the commanded angles (`_pose_budget`; at the target 1.15 mm
    compliance, 0.11 mm lag, the microstep and 1.40 mm of homing origin)."""
    driver = _run(case_runs, case)
    _, shoulder = _series(driver, "joint:shoulder.position")
    _, elbow = _series(driver, "joint:elbow.position")
    _, x = _series(driver, "pose:wrist.x")
    _, y = _series(driver, "pose:wrist.y")
    recorded = (float(x[-1]) + L1 + L2, float(y[-1]))
    from_joints = _fk(float(shoulder[-1]), float(elbow[-1]))
    closed = _fk(*commanded)
    rigid = math.dist(recorded, from_joints)
    miss = math.dist(recorded, closed)
    budget = _pose_budget(*commanded)
    print(
        f"{case}: end point {recorded}, FK of the joints {from_joints} ({rigid:.2e} m), FK of the commanded angles "
        f"{closed}: {miss * 1e3:.4f} mm against the budget {budget * 1e3:.4f} mm"
    )
    assert rigid <= 1e-9
    assert miss <= budget


def _pull_out_at_cruise() -> tuple[float, float]:
    """The NEMA 23's pull-out and viscous torque at the arm's cruise, 0.4 rad/s at the joint, n times at the motor."""
    curve = SHOULDER_MOTOR.torque_speed_curve
    assert curve is not None
    omega = 0.4 * N
    pull_out = available_torque(tuple((float(point.speed), float(point.torque)) for point in curve), omega)
    return pull_out, float(SHOULDER_MOTOR.values["viscous_damping"]) * omega


def _moment_without_payload() -> float:
    return M1 * C1 + M_E * L1 + M2 * L1 + M_W * L1 + M2 * C2 + M_W * L2


def _stall_bound() -> float:
    pull_out, viscous = _pull_out_at_cruise()
    return ((pull_out - viscous) * N * ETA / G - _moment_without_payload()) / (L1 + L2)


def _brake_bound() -> float:
    return (0.6 * N / G - _moment_without_payload()) / (L1 + L2)


def _faults(driver: CoreDriver) -> list[str]:
    return [event.detail for event in driver.recording().events() if event.kind == "controller_fault"]


@pytest.mark.req("ACC-054")
def test_arm_stall_bounds_against_the_overload_case(case_runs: CaseRuns) -> None:
    """A9 against ACC-054's bounds, from the catalog: the shoulder stalls lifting through horizontal at cruise above
    ((T_po - c omega) n eta / g - M_0) / (l_1 + l_2) = 1.774 kg, and its 0.6 N m brake (ruling 12) slips above 1.513 kg.
    With 2.5 kg, above both, the lift ends in encoder_mismatch with the shoulder below horizontal; with 1.5 kg, below
    both (15 % under the stall bound), the same lift passes horizontal and ends at 0.6 rad with no fault, within A2's
    per-joint origin budget of 0.0125 rad (its gear twist there is 4.9 mrad, the origin at most 1.75 mrad). The stall
    angle the closed form gives at 2.5 kg, cos theta = (T_po - c omega) n eta / (g (M_0 + 2.5 (l_1 + l_2))), is printed
    beside the run's first stall."""
    over = _run(case_runs, "A9")
    under = _run(case_runs, "A9", {"overload_mass": "1.5 kg"})
    assert _stall_bound() < 2.5
    assert _brake_bound() < 2.5
    assert 1.5 < _brake_bound() < _stall_bound()
    times, shoulder = _series(over, "joint:shoulder.position")
    stalls = [float(event.time) for event in over.recording().events() if event.kind == "motor_stall"]
    pull_out, viscous = _pull_out_at_cruise()
    moment = G * (_moment_without_payload() + 2.5 * (L1 + L2))
    with_eta = -math.acos((pull_out - viscous) * N * ETA / moment)
    without_eta = -math.acos((pull_out - viscous) * N / moment)
    at_stall = float(shoulder[int(np.argmin(np.abs(times - stalls[0])))])
    print(
        f"A9 2.5 kg: faults {_faults(over)}, first stall {stalls[0]:.3f} s at theta_1 {at_stall:.4f} rad; closed form "
        f"{with_eta:.4f} rad (eta in the demand), {without_eta:.4f} rad (without); bounds stall "
        f"{_stall_bound():.4f} kg, "
        f"brake {_brake_bound():.4f} kg"
    )
    assert "encoder_mismatch" in _faults(over)
    assert float(np.max(shoulder[times >= 9.5])) < 0.0
    times_under, shoulder_under = _series(under, "joint:shoulder.position")
    print(f"A9 1.5 kg: faults {_faults(under)}, final shoulder {shoulder_under[-1]:.5f} rad")
    assert _faults(under) == []
    assert float(np.max(shoulder_under[times_under >= 9.5])) > 0.0
    assert abs(float(shoulder_under[-1]) - 0.6) <= 0.0125
