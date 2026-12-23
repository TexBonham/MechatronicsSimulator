"""The gear pair and the rotary limit switch through the native adapter and the signal layer (BLD-045, BLD-035,
BLD-041, LIB-040, DES-043; the gear pair oracles row of `docs/spec/bld.md`; briefs M5-G1, M5-G1b).

Fixture (`gear_support.geared_design`): a shaft of axial inertia I_s = SHAFT_IZZ on a free revolute joint, geared at
N (shaft angle over link angle) to a link of mass m whose centre of mass is c from its own revolute joint (below it
when hanging, along +x otherwise) with centroidal inertia LINK_IC, so I_o = LINK_IC + m c^2. The gear is a torsion
spring k at the output on the stretch theta_s / N - theta_o; the shaft feels -(1 / N) times the output torque.

Efficiency. The engine's efficiency (ruling 47) is a gain n (1 + s_w alpha) with a shaft damper |alpha| n |F| /
max(|omega|, omega_s) in the step's first solve; at eta = 1, alpha = 0 and the coupling is the lossless spring the
eigenproblem below assumes, so the mode and damping fixtures override efficiency to 1. The sag and the brake keep
the part's 0.90: at standstill the gain is n exactly.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest

from tests.reference.gear_support import (
    LINK_IC,
    RATE,
    SHAFT_IZZ,
    G,
    brake,
    built,
    controlled,
    encoder,
    geared_design,
    layer_rows,
    model_of,
    physics_samples,
    pin_level,
    rotary_switch,
)
from tests.reference.test_member_damping import (
    closed_decrement,
    corrected_decrement,
    lobe_peaks,
    measured_decrement,
    scheme_decrement,
)

K = 2000.0
EFFICIENCY = 0.90
MODE_MASS = 0.5
MODE_ARM = 0.2
AMPLITUDE = 0.01
RAW_TOLERANCE = 5e-3
CORRECTED_TOLERANCE = 5e-4
MAX_X = 0.025


# ===== Modes ==============================================================


def mode_roots(ratio: float, i_s: float, i_o: float, k: float, mgc: float) -> tuple[float, float]:
    """omega^2 of the slow and the stiff mode. Linearised about the hanging rest, T = (I_s theta_s'^2 +
    I_o theta_o'^2) / 2 and V = (k (theta_s / N - theta_o)^2 + m g c theta_o^2) / 2, so M = diag(I_s, I_o) and
    K = [[k / N^2, -k / N], [-k / N, k + m g c]]; det(K - omega^2 M) = 0 is
    I_s I_o w^2 - (I_s (k + m g c) + I_o k / N^2) w + k m g c / N^2 = 0 in w = omega^2."""
    a = i_s * i_o
    b = i_s * (k + mgc) + i_o * k / (ratio * ratio)
    c = k * mgc / (ratio * ratio)
    root = math.sqrt(b * b - 4.0 * a * c)
    return 2.0 * c / (b + root), (b + root) / (2.0 * a)


def mode_shape(ratio: float, i_s: float, k: float, omega2: float) -> float:
    """theta_s / theta_o of a mode: the first row of (K - omega^2 M) phi = 0, (k / N^2 - omega^2 I_s) phi_s =
    (k / N) phi_o; about N in the slow mode (negative when N is), of the opposite sign in the stiff one."""
    return (k / ratio) / (k / (ratio * ratio) - omega2 * i_s)


def zero_crossings(values: list[float], rate: int) -> list[float]:
    """Times of the sign changes of the samples (sample j at (j + 1) / rate), linearly interpolated."""
    times: list[float] = []
    for index in range(len(values) - 1):
        low, high = values[index], values[index + 1]
        if (low > 0.0 and high <= 0.0) or (low < 0.0 and high >= 0.0):
            times.append((index + 1 + low / (low - high)) / rate)
    return times


@pytest.mark.req("BLD-045")
@pytest.mark.req("LIB-040")
@pytest.mark.parametrize("mode", ["slow", "stiff"])
@pytest.mark.parametrize("ratio", [20.0, -20.0])
def test_the_two_modes_are_the_roots_of_the_linearised_eigenproblem(ratio: float, mode: str) -> None:
    # Bounds (gear pair oracles row): 0.5 percent raw; scheme-corrected (closed form times atan(x) / x, backward
    # Euler's per-step phase atan(x) for x = omega h) within 0.05 percent, at x <= 0.025 where 1 - atan(x) / x <=
    # x^2 / 3 = 2.1e-4; the small-swing shift theta^2 / 16 = 6e-6 at 0.01 rad. Started at rest on the closed-form
    # shape, the link is one damped cosine whose zero crossings are spaced exactly pi / omega_h.
    mgc = MODE_MASS * G * MODE_ARM
    i_o = LINK_IC + MODE_MASS * MODE_ARM * MODE_ARM
    slow, stiff = mode_roots(ratio, SHAFT_IZZ, i_o, K, mgc)
    omega2 = slow
    periods = 3
    if mode == "stiff":
        omega2 = stiff
        periods = 10
    omega = math.sqrt(omega2)
    rate = 1000 * math.ceil(omega / (MAX_X * 1000.0))
    x = omega / rate
    shape = mode_shape(ratio, SHAFT_IZZ, K, omega2)
    model = model_of(geared_design(MODE_MASS, MODE_ARM, True, gear={"efficiency": "1", "ratio": f"{ratio}"}))
    starts = {"swing": AMPLITUDE, "shaft_spin": shape * AMPLITUDE}
    steps = math.ceil(periods * 2.0 * math.pi / omega * rate)
    samples = physics_samples(model, starts, steps, rate)
    crossings = zero_crossings([link for _, link in samples], rate)
    measured = math.pi * (len(crossings) - 1) / (crossings[-1] - crossings[0])
    corrected = omega * math.atan(x) / x
    rigid = math.sqrt(mgc / (i_o + ratio * ratio * SHAFT_IZZ))
    print(
        f"N {ratio} {mode}: omega closed form {omega:.9g} rad/s (rigid limit {rigid:.9g}), measured {measured:.9g}, "
        f"scheme-corrected {corrected:.9g}, x {x:.4g}, shape {shape:.6g}, crossings {len(crossings)}"
    )
    assert x <= MAX_X
    assert len(crossings) >= 2 * periods - 1
    assert abs(measured / omega - 1.0) <= RAW_TOLERANCE
    assert abs(measured / corrected - 1.0) <= CORRECTED_TOLERANCE
    if mode == "slow":
        ratio_measured = sum(s * o for s, o in samples) / sum(o * o for _, o in samples)
        print(f"slow mode shaft / link amplitude {ratio_measured:.9g}, mode shape {shape:.9g}")
        assert ratio_measured * shape > 0.0
        assert abs(ratio_measured / shape - 1.0) <= RAW_TOLERANCE


# ===== Static sag =========================================================


@pytest.mark.req("BLD-045")
@pytest.mark.req("LIB-021")
@pytest.mark.parametrize("ratio", [20.0, -20.0])
def test_a_horizontal_link_sags_m_g_c_over_k_from_a_shaft_at_its_limit(ratio: float) -> None:
    """LIB-021: `gear_pair`."""
    # The link's weight m g c (cos theta_o) turns it negative; the gear's output spring holds it, k (theta_s / N -
    # theta_o) = m g c cos theta_o, and pushes the shaft by -(1 / N) of that: negative for N > 0 (held at its
    # lower limit 0), positive for N < 0 (its upper limit 0). With theta_s = 0, delta = -theta_o = m g c / k to
    # delta^2 / 2 (cos): m = 0.1 kg, c = 0.05 m give delta = 2.45e-5 rad, delta^2 / 2 = 3e-10 < 1e-9. Backward Euler
    # damps the stiff mode, omega = sqrt(k / I_o) = 943 rad/s, by 1 / sqrt(1 + x^2) = 0.73 per 1 ms step, so 2000
    # steps settle it far below 1e-9.
    mass, arm = 0.1, 0.05
    limits = (0.0, 1.0)
    if ratio < 0.0:
        limits = (-1.0, 0.0)
    model = model_of(geared_design(mass, arm, False, gear={"ratio": f"{ratio}"}, shaft_limits=limits))
    samples = physics_samples(model, {"swing": 0.0, "shaft_spin": 0.0}, 2000, RATE)
    shaft, link = samples[-1]
    delta = mass * G * arm / K
    print(f"N {ratio}: sag {-link:.12g} rad, closed form m g c / k {delta:.12g}, shaft {shaft:.3g} rad")
    assert delta * delta / 2.0 < 1e-9
    assert abs(-link / delta - 1.0) <= 1e-9


# ===== Damping ============================================================


@pytest.mark.req("BLD-041")
def test_the_gear_damping_ratio_gives_the_stiff_mode_its_decrement() -> None:
    # BLD-041 and the structural damping decrement row: zeta = 0.1 on the gear's mode with the shaft held (a 1e9
    # kg m^2 shaft: the reduced inertia I_o N^2 I_s / (I_o + N^2 I_s) is I_o to 6e-14), no gravity, so
    # I_o theta'' + D theta' + k theta = 0 with D = 2 zeta sqrt(k I_o), omega = sqrt(k / I_o) and the logarithmic
    # decrement 2 pi zeta / sqrt(1 - zeta^2). x = omega h <= zeta / 100: backward Euler adds pi x per period, removed
    # to (x / zeta)^2 by 1 + x / (2 zeta); 2 percent raw, 0.2 percent corrected. Peaks refined by a parabola at
    # 20 kHz, 417 samples per period (>= 350, error below 1e-6).
    zeta, periods, hz = 0.1, 4, 20000
    i_o = LINK_IC + MODE_MASS * MODE_ARM * MODE_ARM
    omega = math.sqrt(K / i_o)
    substeps = math.ceil(omega / (hz * zeta / 100.0))
    h = 1.0 / (hz * substeps)
    gear = {"efficiency": "1", "damping_ratio": f"{zeta}"}
    data = geared_design(MODE_MASS, MODE_ARM, True, gear=gear, shaft_izz=1e9, gravity=0.0)
    model = model_of(data)
    steps = math.ceil((periods + 4) * 2.0 * math.pi / omega * hz)
    samples = physics_samples(model, {"swing": 1e-3, "shaft_spin": 0.0}, steps, hz, substeps)
    measured = measured_decrement(lobe_peaks([link for _, link in samples]), periods)
    closed = closed_decrement(zeta)
    corrected = corrected_decrement(zeta, omega * h)
    print(
        f"decrement measured {measured:.9g}, closed form {closed:.9g}, scheme-corrected {corrected:.9g}, exact scheme "
        f"{scheme_decrement(zeta, omega, h):.9g}, x {omega * h:.3g}, {2.0 * math.pi / omega * hz:.0f} samples/period"
    )
    assert omega * h <= zeta / 100.0
    assert abs(measured / closed - 1.0) <= 0.02
    assert abs(measured / corrected - 1.0) <= 0.002


# ===== Brake through the gear =============================================


def _brake_rows(ratio: float, load: float, torque: float, arm: float) -> tuple[list[dict[str, Any]], float, float]:
    """The rows of a horizontal link whose static joint torque is `load` held by a brake of `torque` on the shaft,
    started on the gear's static stretch (theta_o = -m g c / k, theta_s = 0) so the gear's own transient stays small;
    with the link's mass m and the brake stiffness K_b = 100 / (A0 h^2), A0 = 1 / (J + I_o / N^2)."""
    mass = load / (G * arm)
    data = controlled(geared_design(mass, arm, False, gear={"ratio": f"{ratio}"}, components=[brake(torque)]))
    rows = layer_rows(built(data), {"swing": -load / K, "shaft_spin": 0.0}, 600)
    i_o = LINK_IC + mass * arm * arm
    inverse_inertia = 1.0 / (SHAFT_IZZ + i_o / (ratio * ratio))
    stiffness = 100.0 / (inverse_inertia / (RATE * RATE))
    return rows, mass, stiffness


def _shaft(row: dict[str, Any]) -> float:
    return float(row["physics"]["joint_positions"][0])


def _torque(row: dict[str, Any]) -> float:
    return float(row["physics"]["joint_drive_torques"][0]["torque"])


@pytest.mark.req("BLD-035")
@pytest.mark.req("BLD-045")
@pytest.mark.parametrize("ratio", [20.0, -20.0])
def test_a_shaft_brake_holds_a_link_below_brake_torque_times_n(ratio: float) -> None:
    # Ruling 47: at standstill the gear's gain is n = 1 / N exactly (efficiency unused), so a link whose static joint
    # torque is m g c cos theta_o loads the shaft by m g c cos theta_o / N. At 0.9 T_b N the brake holds: after
    # settling the shaft no longer moves and the brake's read-back torque is that load. 300 ticks of the gear's
    # stiff mode (backward Euler 0.954 per step) settle it below 1e-9 by the end.
    #
    # The hold band T_b / K_b holds A0 behaviourally (BLD-035): the held brake is the drive tau = K_b (rest - theta_s)
    # with no damping at the step's end state, one rest once stuck, so between two held rows K_b = -d tau / d theta_s,
    # and K_b = 100 / (A0 h^2) with A0 = 1 / (J + I_o / N^2). The gear's settling transient after row 20 moves tau by
    # about 1e-4 N m and theta_s by about 1e-8 rad; their rounding (ulps 1e-17 N m and 5e-20 rad) is below 1e-11 of
    # the differences, so 1e-9 relative.
    torque, arm = 0.05, 0.2
    rows, mass, stiffness = _brake_rows(ratio, 0.9 * torque * abs(ratio), torque, arm)
    link = float(rows[-1]["physics"]["joint_positions"][1])
    read_back = _torque(rows[-1])
    expected = mass * G * arm * math.cos(link) / abs(ratio)
    moved = abs(_shaft(rows[-1]) - _shaft(rows[300]))
    print(
        f"N {ratio}: brake torque read back {read_back:.12g} N m, closed form {expected:.12g}; shaft moved {moved:.3g}"
    )
    assert moved <= 1e-9
    assert abs(abs(read_back) / expected - 1.0) <= 1e-9
    held = rows[20:]
    high = max(held, key=_torque)
    low = min(held, key=_torque)
    measured = (_torque(high) - _torque(low)) / (_shaft(low) - _shaft(high))
    print(
        f"N {ratio}: hold band T_b / K_b measured {torque / measured:.12g} rad, closed form {torque / stiffness:.12g}"
    )
    assert abs(measured / stiffness - 1.0) <= 1e-9


@pytest.mark.req("BLD-035")
@pytest.mark.req("BLD-045")
@pytest.mark.parametrize("ratio", [20.0, -20.0])
def test_a_shaft_brake_slips_above_brake_torque_times_n_over_efficiency(ratio: float) -> None:
    # Back-driven at speed the gear's gain is n eta (ruling 47): a load of 1.1 T_b N / eta puts 1.1 T_b / eta on the
    # held shaft (above T_b: it slips) and 1.1 T_b on the moving one (above T_b: it keeps slipping). A held brake
    # deflects at most T_b / K_b from its rest; the shaft leaves that band by a thousand times, turning as the
    # falling link drives it (theta_s = N theta_o, so against the sign of N).
    torque, arm = 0.05, 0.2
    rows, _, stiffness = _brake_rows(ratio, 1.1 * torque * abs(ratio) / EFFICIENCY, torque, arm)
    travel = _shaft(rows[-1]) - _shaft(rows[300])
    band = torque / stiffness
    print(f"N {ratio}: shaft travel {travel:.6g} rad over 0.3 s, hold band T_b / K_b {band:.3g} rad")
    assert abs(travel) > 1e3 * band
    assert travel * ratio < 0.0


# ===== Limit switch =======================================================


def crossing_time(theta0: float, theta1: float, omega2: float, nodes: int = 64) -> float:
    """t* from rest at theta0 to theta1 of theta'' = -omega^2 sin theta: energy gives theta'^2 = 2 omega^2 (cos theta
    - cos theta0), so t* = integral of d theta / sqrt(2 omega^2 (cos theta - cos theta0)); theta = theta0 + u^2
    removes the endpoint's inverse square root, leaving a smooth integrand for Gauss-Legendre."""
    points, weights = np.polynomial.legendre.leggauss(nodes)
    top = math.sqrt(theta1 - theta0)
    total = 0.0
    for point, weight in zip(points, weights, strict=True):
        u = 0.5 * top * (float(point) + 1.0)
        if u == 0.0:
            continue
        drop = math.cos(theta0 + u * u) - math.cos(theta0)
        total += float(weight) * 2.0 * u / math.sqrt(2.0 * omega2 * drop)
    return 0.5 * top * total


def backward_euler_crossing(theta0: float, theta1: float, omega2: float, h: float) -> float:
    """The crossing time of backward Euler's first-order modified equation y' = f + (h / 2) f'(y) f(y) (the scheme's
    one-step map expanded to h^2): theta' = v - (h / 2) omega^2 sin theta, v' = -omega^2 sin theta - (h / 2)
    omega^2 cos theta v, integrated by RK4 at 1e-5 s with the crossing interpolated."""

    def rate(state: tuple[float, float]) -> tuple[float, float]:
        theta, v = state
        return (
            v - 0.5 * h * omega2 * math.sin(theta),
            -omega2 * math.sin(theta) - 0.5 * h * omega2 * math.cos(theta) * v,
        )

    dt = 1e-5
    state = (theta0, 0.0)
    t = 0.0
    while True:
        k1 = rate(state)
        k2 = rate((state[0] + 0.5 * dt * k1[0], state[1] + 0.5 * dt * k1[1]))
        k3 = rate((state[0] + 0.5 * dt * k2[0], state[1] + 0.5 * dt * k2[1]))
        k4 = rate((state[0] + dt * k3[0], state[1] + dt * k3[1]))
        following = (
            state[0] + dt / 6.0 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]),
            state[1] + dt / 6.0 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]),
        )
        if following[0] >= theta1:
            return t + dt * (theta1 - state[0]) / (following[0] - state[0])
        state = following
        t += dt


@pytest.mark.req("DES-043")
@pytest.mark.req("BLD-035")
@pytest.mark.req("LIB-041")
@pytest.mark.req("LIB-021")
@pytest.mark.parametrize("twist", [0.0, 0.5])
@pytest.mark.parametrize("slow_path", [(), ("rotary_limit_switch",)])
def test_a_rotary_switch_changes_level_when_the_swing_crosses_its_angle(
    slow_path: tuple[str, ...], twist: float
) -> None:
    """LIB-021: `rotary_limit_switch`."""
    # A pendulum (I_o theta'' = -m g c sin theta, omega^2 = m g c / I_o) released at rest from -1.7 rad swings up
    # through -1.5 rad at t* (the energy integral). The switch at -1.5 rad with actuate_above false is actuated
    # (closed, level 1) below it and opens at the crossing. Gear pair oracles row: the level changes within
    # [t*, t* + 2 h] of t*, h the layer period (the crossing falls in one physics step, read at most one coupling
    # step late), widened by backward Euler's crossing-time error e: the modified equation's shift is exact to
    # first order and its O(h_p^2) remainder below it at omega h_p = 7e-4, so e = 2 |t_BE - t*|.
    # With the joint placed turned by `twist` about its axis the link hangs at q = -twist, so the same swing is
    # q0 = -1.7 - twist with the switch at -1.5 - twist in the joint's coordinate; the wiring adds the twist back
    # (BLD-035), inside the reader's branch since q0 + twist = -1.7 rad.
    theta0, theta1, substeps = -1.7, -1.5, 10
    mass, arm = MODE_MASS, MODE_ARM
    omega2 = mass * G * arm / (LINK_IC + mass * arm * arm)
    t_star = crossing_time(theta0, theta1, omega2)
    assert abs(crossing_time(theta0, theta1, omega2, 32) - t_star) <= 1e-12
    h = 1.0 / RATE
    shift = backward_euler_crossing(theta0, theta1, omega2, h / substeps) - t_star
    error = 2.0 * abs(shift)
    switch = rotary_switch(f"{theta1 - twist!r} rad", False)
    data = controlled(_twisted(geared_design(mass, arm, True, geared=False, components=[switch]), twist))
    ticks = math.ceil((t_star + 0.05) * RATE)
    rows = layer_rows(built(data), {"swing": theta0 - twist}, ticks, substeps, slow_path)
    levels = [pin_level(row, "switch.out") for row in rows]
    first_open = next(index for index, level in enumerate(levels) if level == 0.0)
    changed = float(rows[first_open]["time"]) / RATE
    print(
        f"switch opened at {changed:.6f} s; closed form t* {t_star:.9f} s, window [{t_star - error:.6f}, "
        f"{t_star + 2.0 * h + error:.6f}] s (backward Euler shift {shift:.3g} s)"
    )
    assert all(level == 1.0 for level in levels[:first_open])
    assert all(level == 0.0 for level in levels[first_open:])
    assert t_star - error <= changed <= t_star + 2.0 * h + error


# ===== The reader's first sample and the half-turn placement ==============


def _twisted(data: dict[str, Any], twist: float) -> dict[str, Any]:
    """The link's joint placed turned by `twist` about its own axis z."""
    data["joints"][1]["placement"]["orientation"] = [math.cos(twist / 2.0), 0.0, 0.0, math.sin(twist / 2.0)]
    return data


@pytest.mark.req("BLD-035")
@pytest.mark.req("SIG-030")
@pytest.mark.parametrize("slow_path", [(), ("rotary_limit_switch",)])
@pytest.mark.parametrize(
    ("twist", "start"),
    [(0.0, 2.0), (1.0, 1.5), (0.0, 4.0), (1.0, 2.5), (0.0, -4.0), (-1.0, -2.5)],
)
def test_a_rotary_switch_reads_its_joint_whatever_its_start_plus_twist(
    twist: float, start: float, slow_path: tuple[str, ...]
) -> None:
    # BLD-035: the wiring adds the placement's twist phi to the position and hands the reader the joint and phi; the
    # reader returns q + phi from the start, its first sample on the 2 pi branch of the published q0 + phi (SIG-030's
    # operation order, brief M5-E17b). A still joint (no gravity) at q0 = `start`, placed with `twist` about its axis,
    # with a switch at start - 0.5 rad, actuate_above true, is actuated (closed, level 1) from the first tick:
    # q0 + phi = 2.0 and 2.5 rad (inside (-pi, pi]) and 4.0, 3.5, -4.0 and -3.5 rad (outside it, 2 pi off before the
    # prime) read right, on the C++ built-in and on its Python plugin alike (SIG-030).
    switch = rotary_switch(f"{start - 0.5!r} rad", True)
    data = geared_design(MODE_MASS, MODE_ARM, True, geared=False, components=[switch], gravity=0.0)
    rows = layer_rows(built(controlled(_twisted(data, twist))), {"swing": start}, 5, 1, slow_path)
    assert [pin_level(row, "switch.out") for row in rows] == [1.0] * 5


def _half_turned(data: dict[str, Any]) -> dict[str, Any]:
    """The link's joint placed turned a half turn about the joint frame's x, normal to its axis z."""
    data["joints"][1]["placement"]["orientation"] = [0.0, 1.0, 0.0, 0.0]
    return data


@pytest.mark.req("BLD-035")
@pytest.mark.req("SIG-030")
@pytest.mark.parametrize("slow_path", [(), ("rotary_limit_switch",)])
@pytest.mark.parametrize(("position", "level"), [(1.5, 1.0), (2.5, 0.0)])
def test_a_rotary_switch_on_a_joint_placed_a_half_turn_about_a_normal_reads_its_joint(
    position: float, level: float, slow_path: tuple[str, ...]
) -> None:
    # BLD-035 (brief M5-E17b, ruling 1's refusal lifted): the pose holds no angle about the axis there (both terms of
    # 2 atan2(r_v . a', r_w) vanish for every q), so the reader returns the published joint coordinate q itself (phi =
    # 0). A still joint at q = 2.0 rad: a switch at 1.5 rad, actuate_above true, is actuated from the first tick, one
    # at 2.5 rad is not (the pose-read angle, 0, would leave both open).
    switch = rotary_switch(f"{position!r} rad", True)
    data = geared_design(MODE_MASS, MODE_ARM, True, geared=False, components=[switch], gravity=0.0)
    rows = layer_rows(built(controlled(_half_turned(data))), {"swing": 2.0}, 5, 1, slow_path)
    assert [pin_level(row, "switch.out") for row in rows] == [level] * 5


@pytest.mark.req("SIG-001")
def test_an_encoder_on_a_swinging_revolute_joint_counts() -> None:
    # SIG-001: a sensor turns the physical state into a signal. A pendulum released from 1 rad swings through 2 rad
    # in its first half period, thousands of 600 ppr quadrature counts, so channel A must change level.
    data = geared_design(MODE_MASS, MODE_ARM, True, geared=False, components=[encoder()])
    omega = math.sqrt(MODE_MASS * G * MODE_ARM / (LINK_IC + MODE_MASS * MODE_ARM * MODE_ARM))
    rows = layer_rows(built(controlled(data)), {"swing": 1.0}, math.ceil(math.pi / omega * RATE))
    assert len({pin_level(row, "encoder.channel_a") for row in rows}) > 1


@pytest.mark.req("BLD-035")
@pytest.mark.req("SIG-001")
@pytest.mark.req("SIG-030")
@pytest.mark.parametrize("slow_path", [(), ("incremental_encoder",)])
def test_an_encoder_on_a_joint_placed_a_half_turn_about_a_normal_counts(slow_path: tuple[str, ...]) -> None:
    # BLD-035 (brief M5-E17b, ruling 1's refusal lifted): the reader reads the published joint coordinate there, so the
    # link released at rest from 1 rad moves under gravity over the unturned joint's first half period, whichever side
    # of the axis the half turn leaves its mass centre on (not at an equilibrium at 1 rad), so the encoder counts and
    # channel A changes level (SIG-001). The pose-read angle, 0 for every q, would hold it still.
    data = geared_design(MODE_MASS, MODE_ARM, True, geared=False, components=[encoder()])
    omega = math.sqrt(MODE_MASS * G * MODE_ARM / (LINK_IC + MODE_MASS * MODE_ARM * MODE_ARM))
    ticks = math.ceil(math.pi / omega * RATE)
    rows = layer_rows(built(controlled(_half_turned(data))), {"swing": 1.0}, ticks, 1, slow_path)
    assert len({pin_level(row, "encoder.channel_a") for row in rows}) > 1
