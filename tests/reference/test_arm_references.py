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
# The case payload's offset (BLD-036, ACC-048): the 0.1 m box hangs below the wrist's reference-configuration origin by
# the wrist's shape extent (its 0.02 m cube's half diagonal), half the box and the 0.01 m clearance, fixed in the
# wrist's frame, so perpendicular to link 2.
D_PAYLOAD = math.sqrt(3.0) * 0.010 + 0.050 + 0.010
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
    """The static joint torques (ACC-048's general form): every mass the links carry about each joint, and the payload's
    offset, its centre at R(theta_1 + theta_2) (0, -d) from the wrist, m_p g d sin(theta_1 + theta_2) on both."""
    outer = M2 * C2 + (M_W + payload) * L2
    offset = payload * G * D_PAYLOAD * math.sin(theta_1 + theta_2)
    tau_1 = G * (
        (M1 * C1 + M_E * L1 + (M2 + M_W + payload) * L1) * math.cos(theta_1) + outer * math.cos(theta_1 + theta_2)
    )
    tau_2 = G * outer * math.cos(theta_1 + theta_2)
    return tau_1 + offset, tau_2 + offset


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
    0.08346 N m, sag 2.117 mm; ACC-048: IK (0.891231, -1.453863) rad, tau_1 = 4.4913 N m, tau_2 = 1.1792 N m, budget
    1.07 mm; ACC-054: steady 1.974 kg, the fifth microstep's 0.03647 N m at 8.880 rad/s, tau* 0.76700 N m, reconciled
    1.835 kg, brake 1.503 kg, stall angle -0.5475 rad at 2.5 kg), recomputed from the design's geometry and the catalog
    to the rows' printed digits."""
    tau_1, tau_2 = _torques(0.0, 0.0)
    assert (round(tau_1, 4), round(tau_2, 4)) == (6.9393, 1.6691)
    assert (round(tau_1 / N, 5), round(tau_2 / N, 5)) == (0.34697, 0.08346)
    assert round((tau_1 * (L1 + L2) + tau_2 * L2) / K_GEAR * 1e3, 3) == 2.117
    x, y = _fk(0.891231, -1.453863)
    assert (round(x, 6), round(y, 6)) == (0.4, 0.1)
    target_1, target_2 = _torques(0.891231, -1.453863)
    assert (round(target_1, 4), round(target_2, 4)) == (4.4913, 1.1792)
    assert round((target_1 * math.hypot(0.4, 0.1) + target_2 * L2) / K_GEAR * 1e3, 2) == 1.07
    assert round(_curve(0.4 * N), 5) == 0.80907
    assert round(_payload_for(_curve(0.4 * N) * N * ETA / G), 3) == 1.974
    step, omega = _fifth_microstep(_threshold())
    assert (round(step, 5), round(omega, 3)) == (0.03647, 8.88)
    assert round(_threshold(), 5) == 0.767
    assert round(_stall_bound(), 3) == 1.835
    assert round(_brake_bound(), 3) == 1.503
    assert round(_stall_angle(2.5, _threshold()), 4) == -0.5475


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
    is the row's figure within the same 2 %. The recorded end point (pose:wrist.y, -2.05 to -2.17 mm) is not held to
    the 2 %: it carries the homing origin, each joint within the switch resolution of its true origin (ACC-047), which
    moves the extended end point by up to 0.55 x 1.745e-3 + 0.25 x 1.745e-3 = 1.40 mm; the twists are differences of
    motor and joint angles, which the origin does not enter."""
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
    m), and lies within the row's budget of the FK of the commanded angles (`_pose_budget`; at the target 1.07 mm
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


def _moment_without_payload() -> float:
    return M1 * C1 + M_E * L1 + M2 * L1 + M_W * L1 + M2 * C2 + M_W * L2


def _payload_for(moment: float) -> float:
    """The payload whose peak gear moment through the lift is `moment` (ACC-054): the gear torque g [A cos theta_1 + B
    sin theta_1], A = M_0 + m_p (l_1 + l_2), B = m_p d, peaks at g R, R = sqrt(A^2 + B^2); R = `moment` is the
    quadratic ((l_1 + l_2)^2 + d^2) m_p^2 + 2 M_0 (l_1 + l_2) m_p + M_0^2 - R^2 = 0, its positive root."""
    a = (L1 + L2) ** 2 + D_PAYLOAD**2
    b = 2.0 * _moment_without_payload() * (L1 + L2)
    c = _moment_without_payload() ** 2 - moment**2
    return (-b + math.sqrt(b * b - 4.0 * a * c)) / (2.0 * a)


def _curve(omega: float) -> float:
    curve = SHOULDER_MOTOR.torque_speed_curve
    assert curve is not None
    return available_torque(tuple((float(point.speed), float(point.torque)) for point in curve), omega)


def _fifth_microstep(load: float) -> tuple[float, float]:
    """ACC-054's per-tick drive torque step: at cruise the firmware issues 4.07437 microsteps a tick (FW-066), four at
    4 mu / h = 7.854 rad/s and a fifth every 13.45 ticks; the fifth raises the detent's lead by pi / 32 of phase from
    phi_0 (T_h sin phi_0 = load + D_m omega), Delta T = T_h [sin(phi_0 + pi / 32) - sin phi_0], and the implicit step
    moves the rotor Delta x = Delta T / (J / h^2 + D_m / h + K_t + k / (n^2 eta)), so the drive torque read back rises
    by Delta T - (K_t + D_m / h) Delta x and the shaft speed to 4 mu / h + Delta x / h. Returns both."""
    holding = float(SHOULDER_MOTOR.values["holding_torque"])
    damping = float(SHOULDER_MOTOR.values["viscous_damping"])
    shaft_mass = STEEL * math.pi * 0.0025**2 * 0.020
    inertia = float(SHOULDER_MOTOR.values["rotor_inertia"]) + 0.5 * shaft_mass * 0.0025**2
    tick = 1e-3
    microstep = 2.0 * math.pi / (200.0 * 16.0)
    phase = math.asin((load + damping * 0.4 * N) / holding)
    lead = phase + math.pi * microstep / (2.0 * FULL_STEP)
    torque_step = holding * (math.sin(lead) - math.sin(phase))
    tangent = _detent(SHOULDER_MOTOR) * math.cos(lead)
    rotor = torque_step / (inertia / tick**2 + damping / tick + tangent + K_GEAR / (N * N * ETA))
    return torque_step - (tangent + damping / tick) * rotor, 4.0 * microstep / tick + rotor / tick


def _threshold() -> float:
    """tau*, the steady shaft load at which the fifth microstep's tick crosses the curve (ACC-054): tau* = T(omega_5) -
    Delta tau, both evaluated at tau* (a fixed point, iterated from the curve at cruise)."""
    load = _curve(0.4 * N)
    for _ in range(6):
        step, omega = _fifth_microstep(load)
        load = _curve(omega) - step
    return load


def _stall_bound() -> float:
    """Lifting, the shaft carries the gear torque over n eta: g R = tau* n eta."""
    return _payload_for(_threshold() * N * ETA / G)


def _brake_bound() -> float:
    """At rest, no efficiency credit: g R = T_b n, T_b = 0.6 N m (ruling 12)."""
    return _payload_for(0.6 * N / G)


def _stall_angle(payload: float, load: float) -> float:
    """theta_s, where the lifting shaft load first reaches `load` (ACC-054): atan2(B, A) - acos(load n eta / (g R))."""
    along = _moment_without_payload() + payload * (L1 + L2)
    across = payload * D_PAYLOAD
    return math.atan2(across, along) - math.acos(load * N * ETA / (G * math.hypot(along, across)))


def _faults(driver: CoreDriver) -> list[str]:
    return [event.detail for event in driver.recording().events() if event.kind == "controller_fault"]


def _first_stall_angle(driver: CoreDriver) -> float:
    times, shoulder = _series(driver, "joint:shoulder.position")
    stalls = [float(event.time) for event in driver.recording().events() if event.kind == "motor_stall"]
    assert stalls, "no motor_stall event"
    return float(shoulder[int(np.argmin(np.abs(times - stalls[0])))])


# One fifth-microstep interval of joint travel: 0.4 rad/s over 1 / (4.07437 - 4) ticks of 1 ms.
FIFTH_INTERVAL = 0.4 * 1e-3 / (0.4 * 64000.0 / (2.0 * math.pi) * 1e-3 - 4.0)


def _bracket_holds() -> None:
    """The static oracle held to ACC-050's 2 % on the demand keeps the bound inside [1.784, 1.885] kg, inside the
    bracket 1.74 kg and 1.93 kg (5 % each side of 1.835 kg); both bounds under the case's 2.5 kg."""
    assert _payload_for(0.98 * _threshold() * N * ETA / G) > 1.74
    assert _payload_for(1.02 * _threshold() * N * ETA / G) < 1.93
    assert _brake_bound() < _stall_bound() < 2.5


@pytest.mark.req("ACC-054")
def test_arm_lifts_under_the_stall_bound(case_runs: CaseRuns) -> None:
    """A9 with 1.74 kg, 5 % under ACC-054's reconciled bound (round 8 ruling 14, the payload's offset counted; the
    model stalls once the steady shaft load exceeds tau* = 0.76700 N m, above 1.835 kg): the lift passes horizontal and
    ends at 0.6 rad with no fault, within A2's per-joint origin budget of 0.0125 rad (the gear twist there 5.8 mrad,
    the motor's lag 0.5 mrad, the origin at most 1.75 mrad)."""
    _bracket_holds()
    driver = _run(case_runs, "A9", {"overload_mass": "1.74 kg"})
    times, shoulder = _series(driver, "joint:shoulder.position")
    print(f"A9 1.74 kg: faults {_faults(driver)}, final shoulder {shoulder[-1]:.5f} rad")
    assert _faults(driver) == []
    assert float(np.max(shoulder[times >= 9.5])) > 0.0
    assert abs(float(shoulder[-1]) - 0.6) <= 0.0125


@pytest.mark.req("ACC-054")
@pytest.mark.parametrize(("payload", "bindings"), [(1.93, {"overload_mass": "1.93 kg"}), (2.5, None)])
def test_arm_stalls_over_the_bound(case_runs: CaseRuns, payload: float, bindings: dict[str, str] | None) -> None:
    """A9 with 1.93 kg (5 % over ACC-054's reconciled 1.835 kg) and with the case's 2.5 kg: the lift ends in
    encoder_mismatch below horizontal, the first stall at theta_1 in [theta_s(0.98 tau*), theta_s(1.02 tau*) + one
    fifth-microstep interval]: the static oracle held to ACC-050's 2 % on the demand, and the stall on the first
    fifth-microstep tick past the crossing."""
    _bracket_holds()
    driver = _run(case_runs, "A9", bindings)
    times, shoulder = _series(driver, "joint:shoulder.position")
    threshold = _threshold()
    measured = _first_stall_angle(driver)
    low = _stall_angle(payload, 0.98 * threshold)
    high = _stall_angle(payload, 1.02 * threshold) + FIFTH_INTERVAL
    print(
        f"A9 {payload} kg: faults {_faults(driver)}; first stall at theta_1 {measured:.4f} rad, closed form "
        f"{_stall_angle(payload, threshold):.4f} rad, band [{low:.4f}, {high:.4f}]; bounds {_stall_bound():.4f} kg, "
        f"steady {_payload_for(_curve(0.4 * N) * N * ETA / G):.4f} kg, brake {_brake_bound():.4f} kg"
    )
    assert "encoder_mismatch" in _faults(driver)
    assert float(np.max(shoulder[times >= 9.5])) < 0.0
    assert low <= measured <= high
