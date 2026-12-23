"""Closed forms of the planar crank-rocker (DES-057), from the crank angle alone; nothing here reads the simulator.

Ground pivots O = (0, 0) and D = (d, 0), crank a (O to A), coupler b (A to B), rocker c (D to B); angles from the
world x axis, about z: q the crank's, t3 the coupler's (A towards B), t4 the rocker's (D towards B).

Position: A = a (cos q, sin q); f^2 = |AD|^2 = a^2 + d^2 - 2 a d cos q (law of cosines at O). B is on the circles (A, b)
and (D, c): along AD at p = (b^2 - c^2 + f^2) / (2 f) from A and sqrt(b^2 - p^2) to one side of it, on the left of
A to D for the branch the design starts on (B above the ground line). With the transmission angle mu at B,
cos mu = (b^2 + c^2 - f^2) / (2 b c); f runs over [d - a, d + a], so sin mu stays above the lower of its two end values
(sin mu is concave in mu on (0, pi) and mu is monotone in f): `SIN_MU_MIN` = 0.7332 for this design.

Velocity: the time derivative of a e(q) + b e(t3) = d x + c e(t4), dotted with e(t3): w4 = w2 a sin(q - t3) /
(c sin(t4 - t3)); dotted with e(t4): w3 = w2 a sin(q - t4) / (b sin(t4 - t3)) with the sign below.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

GROUND = 0.30
CRANK = 0.10
COUPLER = 0.25
ROCKER = 0.25
REFERENCE_CRANK = math.pi


@dataclass(frozen=True)
class Pose:
    crank: float
    coupler: float
    rocker: float


def pose(q: float) -> Pose:
    ax, ay = CRANK * math.cos(q), CRANK * math.sin(q)
    f = math.sqrt(CRANK**2 + GROUND**2 - 2.0 * CRANK * GROUND * math.cos(q))
    ux, uy = (GROUND - ax) / f, -ay / f
    p = (COUPLER**2 - ROCKER**2 + f * f) / (2.0 * f)
    side = math.sqrt(COUPLER**2 - p * p)
    bx, by = ax + p * ux - side * uy, ay + p * uy + side * ux
    return Pose(q, math.atan2(by - ay, bx - ax), math.atan2(by, bx - GROUND))


def sin_mu(q: float) -> float:
    f2 = CRANK**2 + GROUND**2 - 2.0 * CRANK * GROUND * math.cos(q)
    cosine = (COUPLER**2 + ROCKER**2 - f2) / (2.0 * COUPLER * ROCKER)
    return math.sqrt(1.0 - cosine * cosine)


SIN_MU_MIN = min(sin_mu(0.0), sin_mu(math.pi))


def rocker_ratio(q: float, t3: float, t4: float) -> float:
    """w4 / w2."""
    return CRANK * math.sin(q - t3) / (ROCKER * math.sin(t4 - t3))


def coupler_ratio(q: float, t3: float, t4: float) -> float:
    """w3 / w2: a sin(q - t4) + b (w3 / w2) sin(t3 - t4) = 0."""
    return CRANK * math.sin(q - t4) / (COUPLER * math.sin(t4 - t3))


def wrapped(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


# ===== Energy ===========================================================

DENSITY = 2690.0  # aluminium_6063_t5_extrusion, typical; `test_four_bar` checks the built masses against MASSES
WIDTH = 0.01
GRAVITY = 9.81
LENGTHS = (CRANK, COUPLER, ROCKER)
MASSES = tuple(DENSITY * WIDTH * WIDTH * length for length in LENGTHS)
SPINS = tuple(mass * (length**2 + WIDTH**2) / 12.0 for mass, length in zip(MASSES, LENGTHS, strict=True))


def potential(q: float) -> float:
    """V of the three uniform bars above the ground line."""
    at = pose(q)
    y_a = CRANK * math.sin(q)
    heights = (0.5 * y_a, y_a + 0.5 * COUPLER * math.sin(at.coupler), 0.5 * ROCKER * math.sin(at.rocker))
    return GRAVITY * sum(mass * height for mass, height in zip(MASSES, heights, strict=True))


def _tangent(q: float) -> tuple[float, float, float]:
    """d(joint coordinates) / dq: the crank's, the coupler's relative to the crank, the rocker's."""
    at = pose(q)
    return (1.0, coupler_ratio(q, at.coupler, at.rocker) - 1.0, rocker_ratio(q, at.coupler, at.rocker))


def _coupling(q: float) -> tuple[float, float]:
    """beta = m3 a (b / 2) cos r and its derivative in r, r = t3 - q: the one configuration-dependent term of the joint
    mass matrix, T = (A q'^2 + C (q' + r')^2 + 2 beta q' (q' + r') + I4 t4'^2) / 2."""
    r = pose(q).coupler - q
    scale = 0.5 * MASSES[1] * CRANK * COUPLER
    return scale * math.cos(r), -scale * math.sin(r)


INERTIA_A = SPINS[0] + 0.25 * MASSES[0] * CRANK**2 + MASSES[1] * CRANK**2
INERTIA_C = SPINS[1] + 0.25 * MASSES[1] * COUPLER**2
INERTIA_4 = SPINS[2] + 0.25 * MASSES[2] * ROCKER**2
DIFFERENCE = 1e-4


def _quadratic(q: float, x: tuple[float, float, float], y: tuple[float, float, float]) -> float:
    """x^T H y."""
    beta = _coupling(q)[0]
    turn_x, turn_y = x[0] + x[1], y[0] + y[1]
    return (
        INERTIA_A * x[0] * y[0]
        + INERTIA_C * turn_x * turn_y
        + beta * (x[0] * turn_y + y[0] * turn_x)
        + INERTIA_4 * x[2] * y[2]
    )


def reduced_inertia(q: float) -> float:
    """M(q): T = M q'^2 / 2."""
    u = _tangent(q)
    return _quadratic(q, u, u)


def crank_acceleration(q: float, rate: float) -> float:
    """M q'' + M' q'^2 / 2 + V' = 0 (Lagrange on the one free coordinate), derivatives by central differences."""
    slope = (reduced_inertia(q + DIFFERENCE) - reduced_inertia(q - DIFFERENCE)) / (2.0 * DIFFERENCE)
    pull = (potential(q + DIFFERENCE) - potential(q - DIFFERENCE)) / (2.0 * DIFFERENCE)
    return -(0.5 * slope * rate * rate + pull) / reduced_inertia(q)


def energy_error_density(q: float, rate: float) -> float:
    """eps of `energy_error_coefficient`, from the crank angle and rate of the exact motion."""
    acceleration = crank_acceleration(q, rate)
    u = _tangent(q)
    ahead, behind = _tangent(q + DIFFERENCE), _tangent(q - DIFFERENCE)
    curve = [(ahead[k] - behind[k]) / (2.0 * DIFFERENCE) for k in range(3)]
    v = (rate, u[1] * rate, u[2] * rate)
    a = (acceleration, u[1] * acceleration + curve[1] * rate**2, u[2] * acceleration + curve[2] * rate**2)
    along = sum(u[k] * a[k] for k in range(3)) / sum(value * value for value in u)
    normal = [0.5 * (a[k] - along * u[k]) for k in range(3)]
    beta, slope = _coupling(q)
    turn = v[0] + v[1]
    bias = v[0] * slope * (a[1] * (2.0 * v[0] + v[1]) + v[1] * (2.0 * a[0] + a[1])) - v[1] * 2.0 * slope * v[0] * a[0]
    mass = -0.5 * beta * v[1] ** 2 * v[0] * turn + slope * normal[1] * v[0] * turn
    at = pose(q)
    arms = (
        GRAVITY * (0.5 * MASSES[0] + MASSES[1]) * CRANK,
        0.5 * GRAVITY * MASSES[1] * COUPLER,
        0.5 * GRAVITY * MASSES[2] * ROCKER,
    )
    pull = (
        arms[0] * math.cos(q) + arms[1] * math.cos(at.coupler),
        arms[1] * math.cos(at.coupler),
        arms[2] * math.cos(at.rocker),
    )
    curvature = -(
        arms[0] * math.sin(q) * v[0] ** 2
        + arms[1] * math.sin(at.coupler) * turn**2
        + arms[2] * math.sin(at.rocker) * v[2] ** 2
    )
    return bias + mass - 0.5 * _quadratic(q, a, a) + 0.5 * curvature + sum(pull[k] * normal[k] for k in range(3))


def energy_error_coefficient(q0: float, times: list[float], step: float = 1e-4) -> list[float]:
    """e1(t) of T + V - (T + V)(0) = h e1(t) + O(h^2) for the engine's step on this mechanism released from rest at q0.

    The step (ADR 0013) with no spring or damper: H(x_n) (v' - v) = h (f(x_n) - c(x_n, v)) + J_n^T lambda with
    J_n v' = 0; x^ = x_n + h v'; x' = x^ + delta, the least-norm correction onto the loop. Gravity f = -V_x and the
    velocity-product force c are taken at the step's start: this part is semi-implicit, not backward, Euler, so the
    scheme has no reason to lose energy in every step and the error's sign is the sign of the integral below.
    With v' - v = h a, a the exact acceleration to leading order, and D the derivative along a coordinate vector:
      T(x', v') - T(x_n, v') = v'^T DH[h v' + delta] v' / 2 + h^2 v^T D2H[v, v] v / 4
      T(x_n, v') - T(x_n, v) = h v'^T (f - c(v)) - h^2 a^T H a / 2          (J_n v' = 0 removes lambda)
      V(x') - V(x_n)         = -h v'^T f + h^2 v^T V_xx v / 2 + V_x . delta
    c(v) = c(v') - h (dc/dv) a and v'^T c(v') = v'^T DH[v'] v' / 2 cancel every term of order h. J_n v' = 0 leaves x^
    off
    the loop by h^2 D2phi[v, v] / 2 = -h^2 J a / 2 (the loop's acceleration), so delta = h^2 P a / 2, P the projection
    on the normal of the loop's tangent u, in the engine's joint coordinates. One step's change is h^2 eps with
      eps = v^T (dc/dv) a + v^T D2H[v, v] v / 4 + v^T DH[P a / 2] v / 2 - a^T H a / 2 + v^T V_xx v / 2 + V_x . P a / 2,
    and the sum over t / h steps is h times the integral of eps along the exact motion, integrated here with the
    classical Runge-Kutta rule on the one free coordinate."""

    def rates(state: tuple[float, float, float]) -> tuple[float, float, float]:
        return (state[1], crank_acceleration(state[0], state[1]), energy_error_density(state[0], state[1]))

    def moved(state: tuple[float, float, float], k: tuple[float, float, float], h: float) -> tuple[float, float, float]:
        return (state[0] + h * k[0], state[1] + h * k[1], state[2] + h * k[2])

    state = (q0, 0.0, 0.0)
    done = 0
    out: list[float] = []
    for time in times:
        target = round(time / step)
        while done < target:
            k1 = rates(state)
            k2 = rates(moved(state, k1, 0.5 * step))
            k3 = rates(moved(state, k2, 0.5 * step))
            k4 = rates(moved(state, k3, step))
            total = (
                k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0],
                k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1],
                k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2],
            )
            state = moved(state, total, step / 6.0)
            done += 1
        out.append(state[2])
    return out
