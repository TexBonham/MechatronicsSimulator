"""Neutral model to the own engine's model document (PHY-018, PHY-020): build time only, stepping is
`core/physics/native/` (`NativeAdapter`), which parses this JSON into `engine::MultibodyModel`.

Engine body order: the neutral bodies in file order (so neutral body, joint and payload indices are engine indices),
then a fixed world anchor when a constraint names the world (engine loop constraints join two bodies), then the C++
side appends member segments and rope nodes. Constraints keep neutral order; members, ropes and transmissions too.
Per-DOF arrays are in engine velocity order: planar [x, y, theta], spherical [rx, ry, rz], free [rx, ry, rz, x, y, z]
(angular first, Featherstone); the adapter maps free-joint generalized forces back to the neutral linear-first order.
"""

from __future__ import annotations

import json
import math
import re
from collections.abc import Callable, Collection, Mapping, Sequence
from dataclasses import dataclass, replace
from typing import Any

import numpy as np

from mechsim.physics.driven import driven_inertia, driven_mass, multiply, reference_poses
from mechsim.physics.neutral import (
    WORLD,
    BeltPulley,
    Body,
    Box,
    Capsule,
    ConvexHull,
    Cylinder,
    Drag,
    GearPair,
    HingeConstraint,
    LeadScrew,
    LinearDof,
    LumpedMember,
    PhysicsModel,
    Plane,
    Rope,
    Sphere,
)
from mechsim.run_lines import Approximation, Plain, number_text

FORMAT = "mechsim-native-1"
SUPPORTED_ELEMENTS: tuple[str, ...] = (
    "body",
    "joint.revolute",
    "joint.prismatic",
    "joint.fixed",
    "joint.planar",
    "joint.spherical",
    "joint.free",
    "shape.sphere",
    "shape.capsule",
    "shape.box",
    "shape.cylinder",
    "shape.convex_hull",
    "shape.plane",
    "constraint.point",
    "constraint.hinge",
    "contacts",
    "lumped_member",
    "transmission.belt_pulley",
    "transmission.lead_screw",
    "transmission.gear_pair",
    "rope",
    "drag",
)
WORLD_ANCHOR = "world.anchor"
SLIP_VELOCITY = 1e-4
WELD_FREQUENCY = 1000.0
SNATCH_LIMIT = 0.2
MODE_RESOLUTION = 0.2
CLAMPED_MIN_SEGMENTS = 8
# The integrator tiers (TST-051, ADR 0017) and the tier's approximation lines (PHY-039).
BACKWARD_EULER = "backward_euler"
GENERALIZED_ALPHA = "generalized_alpha"
TIER_RESOLUTION = 0.99
BIAS_LOSS_LIMIT = 1e-3
CONTACT_ACTIVATION_LIMIT = 0.1
# carried_ratio_limit of core/engine member_loads.hpp: 2 (1 + 2 percent), the bound of a load applied no faster than
# suddenly plus the chain's discretisation tolerance (ENG-052, brief M3-E7c); bound as core.CARRIED_RATIO_LIMIT.
CARRIED_RATIO_LIMIT = 2.04
# Up to this dynamic ratio a line says that the bending follows the load (PHY-035; chosen: the jib arm of ACC-056 raised
# and lowered reads 1.13, the gantry's rails 0.4 to 1.02, a power failure 1.4 to 3.3).
SHAKEN = 1.2


class UnmappableElementError(ValueError):
    """An element the own engine cannot carry exactly (PHY-019), naming the element."""

    def __init__(self, element: str, reason: str) -> None:
        super().__init__(f"{element}: {reason}")
        self.element = element
        self.reason = reason


class StartStateError(ValueError):
    """A start state the native adapter cannot place."""


@dataclass(frozen=True)
class Translation:
    document: dict[str, Any]
    report: tuple[Approximation, ...]

    @property
    def text(self) -> str:
        return json.dumps(self.document, sort_keys=True, separators=(",", ":"), allow_nan=False)


def supported_elements() -> tuple[str, ...]:
    """Element kinds the translation maps; mirrors `supported_kinds` in core/physics/native/src/native_adapter.cpp."""
    return SUPPORTED_ELEMENTS


def element_kinds(model: PhysicsModel) -> tuple[str, ...]:
    kinds: list[str] = ["body"]
    for body in model.bodies:
        if body.joint is not None:
            kinds.append(f"joint.{body.joint.type}")
        kinds += [f"shape.{shape.shape}" for shape in body.shapes]
    kinds += [f"shape.{shape.shape}" for shape in model.world_shapes]
    kinds += [f"constraint.{constraint.type}" for constraint in model.constraints]
    if model.contacts is not None:
        kinds.append("contacts")
    if len(model.lumped_members) > 0:
        kinds.append("lumped_member")
    kinds += [f"transmission.{transmission.type}" for transmission in model.transmissions]
    if len(model.ropes) > 0:
        kinds.append("rope")
    if any(body.drag is not None for body in model.bodies) or any(
        rope.drag_coefficient is not None for rope in model.ropes
    ):
        kinds.append("drag")
    return tuple(dict.fromkeys(kinds))


def scheme_mode(x: float) -> tuple[float, float]:
    """Backward Euler on an oscillatory mode with x = omega h (ruling 45): the amplitude kept per period
    (1 + x^2)^(-pi / atan x) and the frequency ratio atan(x) / x; (1, 1) at x = 0."""
    if x <= 0.0:
        return (1.0, 1.0)
    angle = math.atan(x)
    return ((1.0 + x * x) ** (-math.pi / angle), angle / x)


def mode_text(x: float) -> str:
    """The published form of one oscillatory mode (ruling 45), flagged unresolved above x = 0.2."""
    kept, ratio = scheme_mode(x)
    text = f"x = omega h = {x:.3g}: amplitude kept per period {kept:.3g}, frequency ratio {ratio:.3g}"
    if x > MODE_RESOLUTION:
        text += f"; unresolved at this step (x above {MODE_RESOLUTION})"
    return text


def tier_parameters(rho_inf: float) -> tuple[float, float, float, float]:
    """Chung and Hulbert in rho_inf (ADR 0017, the engine's GeneralizedAlphaParameters): (alpha_m, alpha_f, gamma,
    beta); rho_inf 0.5 gives (0, 1/3, 5/6, 4/9)."""
    alpha_m = (2.0 * rho_inf - 1.0) / (rho_inf + 1.0)
    alpha_f = rho_inf / (rho_inf + 1.0)
    gamma = 0.5 - alpha_m + alpha_f
    beta = 0.25 * (1.0 - alpha_m + alpha_f) ** 2
    return (alpha_m, alpha_f, gamma, beta)


def tier_matrix(x: float, rho_inf: float, bias_jacobian: bool = True) -> np.ndarray:
    """The tier's amplification matrix over (u, h v, h^2 a) on u'' + omega^2 u = 0, x = omega h (PHY-039): predictor
    u_p = u + h v + (h^2 / 2) a, v_p = v + h a; residual r = (1 - alpha_f)(a + omega^2 u_p) + alpha_f (a + omega^2 u);
    S = (1 - alpha_m) + (1 - alpha_f) beta x^2 with the stiffness in S (the smooth step), 1 - alpha_m without it (a
    bias mode, ADR 0017 "Bias without a Jacobian"); da = -r / S; u' = u_p + beta h^2 da, v' = v_p + gamma h da,
    a' = a + da. Columns in units h = 1."""
    alpha_m, alpha_f, gamma, beta = tier_parameters(rho_inf)
    w2 = x * x
    system = 1.0 - alpha_m
    if bias_jacobian:
        system += (1.0 - alpha_f) * beta * w2
    matrix = np.zeros((3, 3))
    for column in range(3):
        u, v, a = (1.0 if k == column else 0.0 for k in range(3))
        u_p = u + v + 0.5 * a
        v_p = v + a
        residual = (1.0 - alpha_f) * (a + w2 * u_p) + alpha_f * (a + w2 * u)
        da = -residual / system
        matrix[:, column] = (u_p + beta * da, v_p + gamma * da, a + da)
    return matrix


def tier_mode(x: float, rho_inf: float, bias_jacobian: bool = True) -> tuple[float, float]:
    """The tier on an oscillatory mode (PHY-039): the amplitude kept per period r^(2 pi / theta) and the frequency
    ratio theta / x of the principal eigenvalue r e^(i theta), the complex eigenvalue of largest modulus of
    `tier_matrix`; (1, 1) at x = 0 and (0, 0) when no eigenvalue is complex (no oscillation left: a guard no
    sampled x reaches). A non-finite x or rho_inf is an error (invariant 7).

    In closed form but for one bisection, never LAPACK's eigenvalues, whose rounding follows the CPU's OpenBLAS kernel
    into the recorded approximation lines (INV-023). With mu = lambda - 1, w = x^2, c = 1 - alpha_f and S of
    `tier_matrix`, the matrix less the identity is N - g q^T (N the predictor's part, g = (beta, gamma, 1),
    q = (w, c w, 1 + c w / 2) / S), so det(mu - N + g q^T) = mu^3 + a2 mu^2 + a1 mu + a0 with a2 = q . g, a1 = q . N g,
    a0 = q . N^2 g:
        a2 = (1 + w (beta + c (gamma + 1/2))) / S,  a1 = w (gamma + 1/2 + c) / S,  a0 = w / S.
    All are positive, so a real root is mu = -s with s > 0; s found, the pair solves mu^2 + b mu + d = 0 with
    d = a0 / s and b = (a1 - d) / s, neither losing digits as x goes to 0 (there s -> 1 / S and b, d -> O(x^2))."""
    if not (math.isfinite(x) and math.isfinite(rho_inf)):
        raise UnmappableElementError(f"second-order tier's mode at x {x!r}, rho_inf {rho_inf!r}", "not finite")
    if x <= 0.0:
        return (1.0, 1.0)
    alpha_m, alpha_f, gamma, beta = tier_parameters(rho_inf)
    w2 = x * x
    held = 1.0 - alpha_f
    system = 1.0 - alpha_m
    if bias_jacobian:
        system += held * beta * w2
    a2 = (1.0 + w2 * (beta + held * (gamma + 0.5))) / system
    a1 = w2 * (gamma + 0.5 + held) / system
    a0 = w2 / system
    low, high = 0.0, 1.0 + max(a2, a1, a0)
    s = 0.5 * (low + high)
    while low < s < high:
        if ((s - a2) * s + a1) * s - a0 > 0.0:
            high = s
        else:
            low = s
        s = 0.5 * (low + high)
    d = a0 / s
    b = (a1 - d) / s
    squared = d - 0.25 * b * b
    if squared <= 0.0:
        return (0.0, 0.0)
    real = 1.0 - 0.5 * b
    theta = math.atan2(math.sqrt(squared), real)
    return ((real * real + squared) ** (math.pi / theta), theta / x)


def tier_bias_loss(x: float, rho_inf: float) -> float:
    """A bias mode's loss per period on the tier, ADR 0017: pi [(1 - alpha_f) beta + ((1 - rho_inf) / (1 + rho_inf))^3]
    x_b^3, (pi / 3) x_b^3 at rho_inf 0.5 (leading order of `tier_mode(x, rho_inf, False)`)."""
    _alpha_m, alpha_f, _gamma, beta = tier_parameters(rho_inf)
    return math.pi * ((1.0 - alpha_f) * beta + ((1.0 - rho_inf) / (1.0 + rho_inf)) ** 3) * x**3


def tier_bias_bound(rho_inf: float) -> float:
    """Half the bias-lag stability bound (ADR 0017): half the least x_b at which the spectral radius of the matrix
    without the bias Jacobian exceeds 1 (1.3093 at rho_inf 0.5, so 0.6547), by bisection on [0.5, 2]."""
    low, high = 0.5, 2.0
    for _ in range(60):
        middle = 0.5 * (low + high)
        if max(abs(np.linalg.eigvals(tier_matrix(middle, rho_inf, False)))) > 1.0:
            high = middle
        else:
            low = middle
    return 0.5 * high


def tier_mode_text(x: float, rho_inf: float) -> str:
    """The published form of one oscillatory mode on the tier (PHY-039), flagged unresolved when the amplitude kept
    per period or the frequency ratio falls below 0.99 (x above 0.286 at rho_inf 0.5)."""
    kept, ratio = tier_mode(x, rho_inf)
    text = (
        f"x = omega h = {x:.3g}, rho_inf {rho_inf:g}: amplitude kept per period {kept:.6g}, frequency ratio {ratio:.6g}"
    )
    if kept < TIER_RESOLUTION or ratio < TIER_RESOLUTION:
        text += f"; unresolved at this step (below {TIER_RESOLUTION} in either)"
    return text


@dataclass(frozen=True)
class Scheme:
    """The run's integrator tier for the approximation lines (PHY-031 on backward Euler, PHY-039 on the tier)."""

    integrator: str = BACKWARD_EULER
    rho_inf: float | None = None

    @property
    def tier(self) -> bool:
        return self.integrator == GENERALIZED_ALPHA

    def mode(self, x: float) -> str:
        if self.rho_inf is not None and self.tier:
            return tier_mode_text(x, self.rho_inf)
        return mode_text(x)

    def kept(self, x: float) -> tuple[float, float]:
        """The amplitude kept per period and the frequency ratio of a mode with x = omega h."""
        if self.rho_inf is not None and self.tier:
            return tier_mode(x, self.rho_inf)
        return scheme_mode(x)

    def resolved(self, x: float) -> bool:
        """False where `mode` says unresolved."""
        if self.rho_inf is not None and self.tier:
            return min(self.kept(x)) >= TIER_RESOLUTION
        return x <= MODE_RESOLUTION

    def integrates(self) -> str:
        if self.rho_inf is not None and self.tier:
            return f"integrates on the second-order tier (generalized-alpha, rho_inf {self.rho_inf:g}, ADR 0017)"
        return "integrates as backward Euler"

    def source(self) -> str:
        if self.tier:
            return "ADR 0017, PHY-039"
        return "rulings 21, 45"


# ===== Plain texts ======================================================
# A line's plain text (SCO-013) stands beside its detail; what several lines share is here.
RUN_AGAIN = "run again with `physics: {substeps: {substeps}}`"
TAKES_MORE = "that takes about {substeps} `substeps`"
# The same where the engine takes no such number at the start of this machine (ENG-052): the count up to which it takes
# every one, that the run is there or beyond already, and that it takes none. It may take more, with gaps between.
MOST_THAT_RUNS = "run again with `physics: {substeps: {substeps}}`, the most that is sure to run"
THE_MOST_IS = "the most that is sure to run is `physics: {substeps: {substeps}}`"
AT_MOST = "Nothing to do unless vibration matters: {substeps} `substeps` surely run, more may not"
AS_FINE_AS_IT_GOES = "More `substeps` can end the run, so this is as fine as it surely goes"
NONE_RUNS = "Not even `substeps: 1` runs: the error says what to do."
# In a run whose physics step is too long for a stepper (SIG-033), where more `substeps` alone can shake it.
MOTOR_FIRST = "Run at the `physics_step` of the motor's line first, and do what that run says."
# The share of each full swing that a step advised in a plain text leaves, the share below which nothing is left to
# see, and the most `substeps` a plain text advises: the time a run takes grows with them.
KEPT_GOAL = 0.9
GONE = 0.01
# The share below which a mode that no damping of the part ends is not taken for followed: a motor meets what is left of
# it at the next start or stop.
KEPT_ALONE = 0.99
LARGEST_ADVISED = 100
# Up to this number the engine is asked about each count of `substeps` (`counts_asked` of native_adapter.cpp).
COUNTS_ASKED = 100
COMPARISON_FACTOR = 5
TOO_FAST_FACTOR = 10
FRICTION_CREEP = {"m": f"{1e3 * SLIP_VELOCITY:g} mm", "rad": f"{math.degrees(SLIP_VELOCITY):.1g} degrees"}


def transmission_kind(transmission: Any) -> str:
    """What a reader calls a transmission of this neutral form."""
    if isinstance(transmission, BeltPulley):
        return "Belt"
    if isinstance(transmission, LeadScrew):
        return "Screw"
    return "Gear"


def length_text(length: float) -> str:
    """A small length (m) in millimetres."""
    return f"{1e3 * length:.2g} mm"


def share_text(share: float) -> str:
    """A share of one in percent, two digits below ten; what is less than the whole is never printed as the whole."""
    percent = 100.0 * share
    if percent < 0.1:
        return "under 0.1 %"
    if percent < 9.95:
        return f"{percent:.2g} %"
    if 99.5 <= percent < 100.0:
        if percent > 99.99:
            return "over 99.99 %"
        return f"{math.floor(100.0 * percent) / 100.0:g} %"
    return f"{percent:.0f} %"


def substeps_for(x: float, scheme: Scheme, substeps: int, goal: float = KEPT_GOAL) -> int:
    """The fewest engine steps per physics step at which a mode of x = omega h at `substeps` keeps `goal` of each swing
    and its detail is not flagged unresolved, x going as the step: `substeps` itself where it does so already."""

    def follows(count: int) -> bool:
        finer = x * substeps / count
        return scheme.resolved(finer) and scheme.kept(finer)[0] >= goal

    if follows(substeps):
        return substeps
    low, high = substeps, 2 * substeps
    while not follows(high):
        low, high = high, 2 * high
    while high - low > 1:
        middle = (low + high) // 2
        if follows(middle):
            high = middle
        else:
            low = middle
    return high


def advice(needed: int) -> tuple[str, int]:
    """What a line whose reason goes at `needed` substeps says to do, and the count it names: up to `LARGEST_ADVISED`
    that run, above it only about what it would take."""
    if needed <= LARGEST_ADVISED:
        return RUN_AGAIN, needed
    digits = len(str(needed)) - 2
    return TAKES_MORE, -(-needed // 10**digits) * 10**digits


@dataclass(frozen=True)
class Advice(Plain):
    """A plain text whose advice needs `wants` engine steps per physics step, with what it says where the engine takes
    no such number at the start of this machine (ENG-052): `most`, whose {substeps} is the count that is sure to run
    (`sure_substeps`), `finest` in a run at that count or beyond, `none` where the engine does not even take 1, and
    `later` where a stepper needs a finer physics step first (`motor_step_first`)."""

    wants: int = 0
    most: str = ""
    finest: str = ""
    none: str = ""
    later: str = ""


def advised(
    head: str,
    ending: str,
    most: str,
    finest: str,
    count: int,
    kind: str = "",
    subjects: tuple[tuple[str, str], ...] = (),
    wants: int | None = None,
    always: bool = False,
    short: str | None = None,
) -> Advice:
    """The text `head` and what to do: `ending`, which names `count` substeps, or `most` or `finest` (`Advice`). `wants`
    where the ending names no number, `short` the head before the others where they need its room."""
    if wants is None:
        wants = count
    if short is None:
        short = head
    others = [f"{short} {last}" for last in (most, finest, NONE_RUNS, MOTOR_FIRST)]
    return Advice(f"{head} {ending}", kind, subjects, count, always, wants, *others)


def raised_until(substeps: int) -> int:
    """The count asked for where a line says to raise `substeps` until it is gone."""
    return max(LARGEST_ADVISED, substeps + 1)


def sure_substeps(takes: Callable[[int], bool]) -> int:
    """The count up to which `takes` says yes to every number of engine steps per physics step, each of them asked: at
    most `COUNTS_ASKED`, and 0 where it refuses 1. The engine's check (ENG-052) can take a number beyond one that it
    refuses; such a one is left, for beside a gap a run that is taken can be near its limit."""
    count = 0
    while count < COUNTS_ASKED and takes(count + 1):
        count += 1
    return count


def within_reach(lines: Sequence[str], substeps: int, takes: Callable[[int], bool]) -> tuple[str | Approximation, ...]:
    """The run's lines with no advice that would end the next run (ENG-052, PHY-035, SCO-013): `takes` is the engine's
    own answer whether it takes a number of substeps at the start of this machine (`CarriedRecord.takes_substeps`),
    `substeps` the run's own. A line whose number it takes stays as it is, whatever it says to another line's."""
    wanted = {line.plain.wants for line in lines if isinstance(line, Approximation) and isinstance(line.plain, Advice)}
    refused = {count for count in sorted(wanted) if not takes(count)}
    if len(refused) == 0:
        return tuple(lines)
    sure = sure_substeps(takes)
    runs = takes(substeps)
    out: list[str | Approximation] = []
    for line in lines:
        if not isinstance(line, Approximation) or not isinstance(line.plain, Advice) or line.plain.wants not in refused:
            out.append(line)
            continue
        text = line.plain.most
        if runs and substeps >= sure:
            text = line.plain.finest
        elif sure == 0:
            text = line.plain.none
        out.append(Approximation(str(line), replace(line.plain, text=text, substeps=sure)))
    return tuple(out)


def motor_step_first(lines: Sequence[str]) -> tuple[str | Approximation, ...]:
    """The lines of a run whose physics step is too long for its steppers, with no number of `substeps` advised: more
    engine steps in that physics step can lose steps that the machine keeps (SIG-033, SCO-013)."""
    out: list[str | Approximation] = []
    for line in lines:
        told = line
        if isinstance(line, Approximation) and isinstance(line.plain, Advice):
            plain = line.plain
            told = Approximation(str(line), Plain(plain.later, plain.kind, plain.subjects, always=plain.always))
        out.append(told)
    return tuple(out)


def without_ringing_advice(
    lines: Sequence[str], model: PhysicsModel, values: Sequence[tuple[float, ...]]
) -> tuple[str | Approximation, ...]:
    """The run's lines, with no advice to follow the ringing of a carrying member closer where the run's blows made it
    ring beyond `SHAKEN` (PHY-035, SCO-013): the chain rings without its load, so the finer step only lets it ring
    longer, away from a body that swings with its load. `values` as `carried_validity_lines` takes them."""
    rang = {
        member_title(member)
        for member, value in zip(model.lumped_members, values, strict=True)
        if len(member.carries) > 0 and (bool(value[8]) or float(value[7]) > SHAKEN)
    }
    out: list[str | Approximation] = []
    for line in lines:
        told = line
        if isinstance(line, Approximation) and isinstance(line.plain, Advice) and line.plain.kind == FLEXIBLE:
            ((name, _),) = line.plain.subjects
            if name in rang:
                told = Approximation(str(line), Plain(RINGS_ALONE, FLEXIBLE, ((name, ""),)))
        out.append(told)
    return tuple(out)


def mode_plain(
    kind: str,
    name: str,
    x: float,
    scheme: Scheme,
    substeps: int,
    motion: str = "ringing",
    damped: bool = True,
    beside: str = "",
) -> Plain:
    """The plain text of an oscillatory mode's line: what the step leaves of each full swing, and from which `substeps`
    on it leaves nearly all. `motion` is "ringing", of a part on its own stiffness, "drive", of a joint against what
    drives or holds it, or "swing", of a load on a rope, whose rope brakes nothing (ADR 0016); `damped` whether the
    part has damping of its own, without which the step alone ends the motion, however fine; `beside` the transmission
    without damping that a motor's shaft turns."""
    kept, pace = scheme.kept(x)
    needed = substeps_for(x, scheme, substeps)
    again, count = advice(needed)
    subject = ((name, share_text(kept)),)
    if needed == substeps:
        alone = substeps_for(x, scheme, substeps, KEPT_ALONE)
        if alone > substeps and not damped and motion != "swing" and kind != FLEXIBLE:
            return _ended_by_the_step(kind, subject, motion, alone)
        return Plain(_followed(motion, damped, beside), kind, subject)
    left = "dies out too soon: at this time step a full swing keeps the share in brackets."
    text = f"ringing {left}"
    short = "ringing dies out too soon: a full swing keeps the share in brackets."
    ending = f"{_sentence(again)} and trust what stays."
    # What stays wrong at the count that is sure to run. A peak that rides on a slow load can read high as well: "may".
    still = "peaks may read wrong"
    if kind == FLEXIBLE:
        still = "bending and stress may peak low"
    if kept >= KEPT_GOAL:
        subject = ((name, share_text(pace)),)
        text = "ringing is slower than the real one, at the share of that pace in brackets."
        short, still = text, "it stays too slow"
    elif kept < GONE and needed > LARGEST_ADVISED:
        subject = ((name, ""),)
        text = "any ringing is too quick for this time step and dies at once."
        short = text
    elif motion == "drive":
        text = (
            "ringing against motor or brake dies out too soon: a full swing keeps the share in brackets, and peak "
            "torque reads low, after a blow high."
        )
        ending = ending.replace(" and trust what stays", "")
        short = "ringing against motor or brake keeps the share in brackets of a full swing."
        still = "peak torque is wrong"
    elif motion == "swing":
        text = f"a load's swing {left}"
        short = "a load's swing dies out too soon: a full one keeps the share in brackets."
        still = "the swing still dies too soon"
    most = f"{_sentence(MOST_THAT_RUNS)}: {still}."
    finest = f"{AS_FINE_AS_IT_GOES}: {still}."
    if needed > LARGEST_ADVISED:
        ending = f"Nothing to do unless vibration matters: {again}."
        if kind == FLEXIBLE and kept < KEPT_GOAL:
            still = "stress may read low"
        most = f"{AT_MOST}; {still}."
        finest = f"Nothing to do unless vibration matters: more `substeps` can end the run, and {still}."
    return advised(text, ending, most, finest, count, kind, subject, short=short)


def _ended_by_the_step(kind: str, subject: tuple[tuple[str, str], ...], motion: str, needed: int) -> Advice:
    """Of a part that states no damping: what the step takes of its ringing the real one may keep, and a motor with
    little to spare loses steps over it, so one run that leaves it nearly all is asked for."""
    head = "no damping is stated, so only this time step ends the ringing, keeping the share in brackets a swing."
    last = f"State {_damping_field(motion)} if you know it."
    again, count = advice(needed)
    ending = last
    if again == RUN_AGAIN:
        ending = f"State {_damping_field(motion)}, or {RUN_AGAIN}."
    return advised(head, ending, last, last, count, kind, subject)


def _damping_field(motion: str) -> str:
    if motion == "drive":
        return "`viscous_damping`"
    return "`damping_ratio`"


def _followed(motion: str, damped: bool, beside: str) -> str:
    if motion == "swing":
        return (
            "nothing in the rope brakes a load's swing, and this time step leaves the share in brackets of each full "
            "one. Nothing to do unless the case asks how long the load swings."
        )
    if damped and beside != "":
        return (
            "this time step leaves the share in brackets of each full swing, besides what the motor's own damping "
            f"takes. What to do about the ringing says the line on '{beside}'."
        )
    if damped:
        return (
            "this time step leaves the share in brackets of each full swing of the ringing, besides what the part's "
            "own damping takes. Nothing to do for the ringing."
        )
    return (
        "only this time step ends the ringing, by leaving the share in brackets of each full swing: no damping is "
        f"stated for the part. State that if you know it: {_damping_field(motion)}."
    )


def _sentence(text: str) -> str:
    return text[0].upper() + text[1:]


def _floats(values: Sequence[float]) -> list[float]:
    out = [float(value) for value in values]
    for value in out:
        if not math.isfinite(value):
            raise UnmappableElementError(f"value {value!r}", "not finite")
    return out


# ===== Joints ===========================================================


def _dofs(body: Body) -> list[Any]:
    joint = body.joint
    if joint is None:
        raise UnmappableElementError(f"body '{body.name}'", "no joint")
    if joint.type == "free":
        return [*joint.angular, *joint.linear]
    return [*joint.linear, *joint.angular]


def _joint(body: Body) -> dict[str, Any]:
    joint = body.joint
    if joint is None:
        raise UnmappableElementError(f"body '{body.name}'", "no joint")
    dofs = _dofs(body)
    coordinate = joint.type in ("revolute", "prismatic", "planar")
    stiffness: list[float] = []
    rest: list[float] = []
    damping: list[float] = []
    friction: list[float] = []
    lower: list[float | None] = []
    upper: list[float | None] = []
    if len(dofs) > 0:
        damping = _floats([dof.damping for dof in dofs])
        if coordinate:
            stiffness = _floats([dof.stiffness for dof in dofs])
            rest = _floats([dof.rest for dof in dofs])
            friction = _floats([dof.friction for dof in dofs])
            lower = [dof.lower for dof in dofs]
            upper = [dof.upper for dof in dofs]
        elif any(dof.friction != 0.0 for dof in dofs):
            raise UnmappableElementError(
                f"joint '{joint.name}'", f"friction on a {joint.type} joint: the own engine has no ball-joint friction"
            )
        elif any(dof.stiffness != 0.0 for dof in dofs):
            raise UnmappableElementError(
                f"joint '{joint.name}'",
                f"stiffness on a {joint.type} joint: the own engine's joint springs act on revolute, prismatic and "
                "planar coordinates only (PHY-019)",
            )
        if any(dof.lower is not None or dof.upper is not None for dof in dofs) and joint.type not in (
            "revolute",
            "prismatic",
        ):
            raise UnmappableElementError(
                f"joint '{joint.name}'",
                f"limits on a {joint.type} joint: the own engine's joint limits act on revolute and prismatic "
                "coordinates only (ENG-013, PHY-019)",
            )
        if not any(value != 0.0 for value in damping):
            damping = []
    entry: dict[str, Any] = {
        "type": joint.type,
        "position": _floats(joint.position),
        "orientation": _floats(joint.orientation),
        "axis": _floats(joint.axis),
        "stiffness": stiffness,
        "damping": damping,
        "rest": rest,
        "friction": friction,
        "lower": lower,
        "upper": upper,
    }
    if any(dof.backlash != 0.0 for dof in dofs):
        entry["backlash"] = _floats([dof.backlash for dof in dofs])
    return entry


def _body(body: Body, parent: int) -> dict[str, Any]:
    i = body.inertia
    out: dict[str, Any] = {
        "name": body.name,
        "parent": parent,
        "mass": float(body.mass),
        "com": _floats(body.com),
        "inertia": _floats([i.ixx, i.ixy, i.ixz, i.ixy, i.iyy, i.iyz, i.ixz, i.iyz, i.izz]),
        "joint": _joint(body),
    }
    if body.drag is not None:
        out["drag"] = _drag(body.drag)
    return out


def _drag(drag: Drag) -> dict[str, Any]:
    """Engine drag entry (ENG-053): written only for a body with drag data, so a model without drag translates to the
    document it gave before (invariant 6); the orientation normalised as the joints' are."""
    norm = math.sqrt(sum(float(value) * float(value) for value in drag.orientation))
    out: dict[str, Any] = {
        "shape": drag.shape,
        "coefficient": float(drag.coefficient),
        "orientation": [float(value) / norm for value in drag.orientation],
    }
    if drag.area is not None:
        out["area"] = float(drag.area)
    if drag.radius is not None:
        out["radius"] = float(drag.radius)
    if drag.face_areas is not None:
        out["face_areas"] = _floats(drag.face_areas)
    if drag.diameter is not None:
        out["diameter"] = float(drag.diameter)
    if drag.length is not None:
        out["length"] = float(drag.length)
    return out


def _drag_lines(model: PhysicsModel) -> list[Approximation]:
    """One approximation line per element with drag data (SCO-013, ENG-053)."""
    lines: list[Approximation] = []
    for body in model.bodies:
        if body.drag is not None:
            detail = (
                f"air drag on body '{body.name}': F = -(1/2) rho C_d A abs(u) u at the centre of mass, C_d = "
                f"{float(body.drag.coefficient):.3g} constant ({body.drag.shape}); the magnitude is frozen at the "
                "step's start (exact for drag alone); a step starting at rest relative to the air applies none "
                "(ENG-053)"
            )
            text = (
                "air resistance uses one drag number, in brackets, at every speed. Nothing to do if that fits the part."
            )
            subject = ((body.name, f"{float(body.drag.coefficient):.3g}"),)
            lines.append(Approximation(detail, Plain(text, "Body", subject, always=True)))
    for rope in model.ropes:
        if rope.drag_coefficient is not None:
            detail = (
                f"air drag on rope '{rope.name}': each segment a cylinder of diameter {float(rope.diameter or 0.0):.3g}"
                f" m in cross flow, C_d = {float(rope.drag_coefficient):.3g} constant, half at each end; axial flow "
                "along the rope neglected (ENG-053)"
            )
            text = (
                "air resistance uses one drag number, in brackets, at every speed; wind along the rope does nothing. "
                "Nothing to do."
            )
            subject = ((rope.name, f"{float(rope.drag_coefficient):.3g}"),)
            lines.append(Approximation(detail, Plain(text, "Rope", subject, always=True)))
    return lines


def _anchor() -> dict[str, Any]:
    return {
        "name": WORLD_ANCHOR,
        "parent": -1,
        "mass": 1.0,
        "com": [0.0, 0.0, 0.0],
        "inertia": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "joint": {
            "type": "fixed",
            "position": [0.0, 0.0, 0.0],
            "orientation": [1.0, 0.0, 0.0, 0.0],
            "axis": [0.0, 0.0, 1.0],
            "stiffness": [],
            "damping": [],
            "rest": [],
            "friction": [],
            "lower": [],
            "upper": [],
        },
    }


# ===== Shapes and contacts ==============================================


def _geometry(shape: Any, body: int) -> dict[str, Any]:
    geometry: dict[str, Any] = {
        "kind": shape.shape,
        "body": body,
        "position": _floats(shape.position),
        "orientation": _floats(shape.orientation),
        "radius": 0.0,
        "length": 0.0,
        "size": [0.0, 0.0, 0.0],
        "vertices": [],
        "material": shape.material,
    }
    if isinstance(shape, Sphere):
        geometry["radius"] = float(shape.radius)
    elif isinstance(shape, Capsule | Cylinder):
        geometry["radius"] = float(shape.radius)
        geometry["length"] = float(shape.length)
    elif isinstance(shape, Box):
        geometry["size"] = _floats(shape.size)
    elif isinstance(shape, ConvexHull):
        geometry["vertices"] = [_floats(vertex) for vertex in shape.vertices]
    elif not isinstance(shape, Plane):
        raise UnmappableElementError(f"shape {shape!r}", "unknown shape type")
    return geometry


def contact_activation_lines(model: PhysicsModel, values: tuple[Any, ...], substeps: int = 1) -> list[Approximation]:
    """PHY-039 (6), the default tier's first-order contact activation (the E12b review; round 7 ruling 30, brief
    M5-E17): a point entering contact within a step carries no force that step, so the step's energy rises by at most
    w K_n (h u)^2 / 2 at approach speed u, K_n h^2 / m_eff of the approach energy m_eff u^2 / 2 (w <= 1); one line
    naming each body with a contact shape whose K_n h^2 / m_eff exceeds `CONTACT_ACTIVATION_LIMIT`. `values` is
    `NativeAdapter.contact_activation_record().values()`: (h, K_n the contact model's largest, [(neutral body, own mass,
    m_eff)]), m_eff the engine's 1 / lambda_max(J W J^T) at the start pose (`MultibodyProvider::effective_mass`)."""
    h, stiffness, bodies = values
    light: list[str] = []
    subjects: list[tuple[str, str]] = []
    largest = 0.0
    for body, mass, effective in bodies:
        if not math.isfinite(float(effective)):
            continue
        share = float(stiffness) * float(h) * float(h) / float(effective)
        if share > CONTACT_ACTIVATION_LIMIT:
            light.append(
                f"'{model.bodies[int(body)].name}' (m_eff {float(effective):.6g} kg, own mass {float(mass):.6g} kg, "
                f"{share:.3g})"
            )
            subjects.append((model.bodies[int(body)].name, share_text(share)))
            largest = max(largest, share)
    if len(light) == 0:
        return []
    limit_mass = float(stiffness) * float(h) ** 2 / CONTACT_ACTIVATION_LIMIT
    detail = (
        "contact: first-order activation (backward Euler, PHY-039): a point entering contact within a step carries no "
        "force that step, so the step's energy rises by at most w K_n (h u)^2 / 2 at approach speed u, K_n h^2 / m_eff "
        f"of the approach energy (K_n = {float(stiffness):.6g} N/m, h = {float(h):.6g} s); bodies whose K_n h^2 / "
        f"m_eff exceeds {CONTACT_ACTIVATION_LIMIT:g} (m_eff below {limit_mass:.6g} kg; "
        "m_eff the engine's 1 / lambda_max(J W J^T) at the shape frame's origin in the start pose, loop "
        "constraints and transmissions held rigid, the lowest over the body's shapes): " + ", ".join(light)
    )
    # The share goes as the step squared.
    again, count = advice(math.ceil(substeps * math.sqrt(largest / CONTACT_ACTIVATION_LIMIT)))
    head = (
        "striking something, so light a part can come away with too much energy: about the share in brackets, more if "
        "hit off centre."
    )
    most, finest = f"{_sentence(THE_MOST_IS)}.", f"{AS_FINE_AS_IT_GOES}."
    short = "a strike can leave so light a part too much energy: about the share in brackets, more off centre."
    plain = advised(head, f"If one does, {again}.", most, finest, count, "Light body", tuple(subjects), short=short)
    return [Approximation(detail, plain)]


JOINED_PARTS = Plain(
    "Two parts joined by a joint never touch: one can pass right through the other. Nothing to do if the joint's "
    "`limits` keep them apart.",
    always=True,
)


def _contact(
    model: PhysicsModel, index: Mapping[str, int], report: list[Approximation], h: float, scheme: Scheme
) -> dict[str, Any] | None:
    contacts = model.contacts
    if contacts is None:
        return None
    geometries: list[dict[str, Any]] = [_geometry(shape, -1) for shape in model.world_shapes]
    for body in model.bodies:
        geometries += [_geometry(shape, index[body.name]) for shape in body.shapes]
    exclusions: list[list[int]] = []
    for a, b in contacts.exclusions:
        exclusions.append([index.get(a, -1), index.get(b, -1)])
    joined: list[str] = []
    for body in model.bodies:
        if body.joint is None or body.joint.type == "free":
            continue
        pair = [index.get(body.parent, -1), index[body.name]]
        if pair not in exclusions and [pair[1], pair[0]] not in exclusions:
            exclusions.append(pair)
            joined.append(f"{body.parent}-{body.name}")
    closed: list[str] = []
    for constraint in model.constraints:
        pair = [index.get(constraint.body_a, -1), index.get(constraint.body_b, -1)]
        if pair not in exclusions and [pair[1], pair[0]] not in exclusions:
            exclusions.append(pair)
            closed.append(f"{constraint.body_a}-{constraint.body_b}")
    if len(closed) > 0:
        report.append(
            Approximation(
                "contact: pairs on bodies joined by a loop closure are excluded: " + ", ".join(closed), JOINED_PARTS
            )
        )
    if len(joined) > 0:
        report.append(
            Approximation(
                "contact: pairs on bodies joined by a non-free joint are excluded, as on the bridge: "
                + ", ".join(joined),
                JOINED_PARTS,
            )
        )
    kinds = {geometry["kind"] for geometry in geometries}
    if len(kinds & {"box", "convex_hull"}) > 0:
        report.append(
            Approximation(
                "contact: box-box and hull-hull pairs carry one witness point (ruling 23; a box on a box tips; shapes "
                "on a plane use one contact per corner or vertex)",
                Plain(
                    "Two boxes touch in a single point, so a box set down on another box tips over. Nothing to do "
                    "unless a box must stand on a box.",
                    always=True,
                ),
            )
        )
    report.append(
        Approximation(
            f"contact: penalty spring-damper per pair (K_n, C_n, mu), friction regularised below {SLIP_VELOCITY} m/s",
            Plain(
                "Parts that touch sink into each other a little, as if on stiff springs, and a part lying still under "
                f"a sideways push creeps by at most {FRICTION_CREEP['m']} each second. Nothing to do.",
                always=True,
            ),
        )
    )
    if scheme.tier:
        report.append(
            Approximation(
                "contact, joint limits, lock rows and friction on the second-order tier: unilateral elements, first "
                "order (backward Euler) at the step's end, their active set read from the end state (ADR 0017; "
                "PHY-031's line stands for them)",
                Plain(
                    "Where parts touch, rub or stand at the end of their travel, `generalized_alpha` is no finer than "
                    "the usual method. Nothing to do.",
                    always=True,
                ),
            )
        )
        if any(float(pair.damping) > 0.0 for pair in (contacts.default, *contacts.pairs)):
            report.append(
                Approximation(
                    "contact damping on the second-order tier: a point's damper acts only while it pushes at the "
                    "step's start, so a damped rebound leaves too fast, by up to about sqrt(1 + 4 zeta^2), at any step "
                    "(ENG-055, known limit); backward_euler has the damped rebound",
                    Plain(
                        "A part that strikes another bounces off too fast with `integrator: generalized_alpha`, at any "
                        "step. If a bounce matters, leave `integrator` out of the case."
                    ),
                )
            )
    return {
        "default": {
            "stiffness": float(contacts.default.stiffness),
            "damping": float(contacts.default.damping),
            "friction": float(contacts.default.friction),
        },
        "pairs": [
            {
                "material_a": pair.materials[0],
                "material_b": pair.materials[1],
                "stiffness": float(pair.stiffness),
                "damping": float(pair.damping),
                "friction": float(pair.friction),
            }
            for pair in contacts.pairs
        ],
        "exclusions": exclusions,
        "slip_velocity": SLIP_VELOCITY,
        "geometries": geometries,
    }


# ===== Members, ropes and transmissions =================================


FLEXIBLE = "Flexible body"
BENT_UNDER_LOAD = (
    "in brackets how far the body bent at most. The machine moves as if nothing bent: if a drop, swing or blow "
    "matters, put the bend into the joint (designs/GUIDE.md)."
)

# Of a cantilever on the joint that turns it: the only member whose moment at the wall is that joint's.
STRESS_BY_HAND = (
    "for the stress divide the torque of the joint that holds the body by the section's modulus. Or leave `flexible` "
    "out and put the body's softness into that joint (designs/GUIDE.md)."
)
STRESS_UNKNOWN = (
    "what the body bears after that, this run cannot say. Make the blow softer and run again, or leave `flexible` out "
    "and work the bending out by hand from the pull of the load."
)
RINGS_ALONE = (
    "a blow made the body ring alone, where a real one swings with the load: a finer time step brings the stress no "
    "nearer, but maybe to an ERROR. How to get it by hand: designs/GUIDE.md."
)


def member_title(member: LumpedMember) -> str:
    """The design's body a lumped member stands for, which a reader of the report knows by that name."""
    if member.structural_member is not None:
        return member.structural_member
    return member.name


def _ends(member: LumpedMember) -> str:
    if member.root == "clamped" and member.end == "free":
        return "cantilever"
    if member.root == "pinned" and member.end == "roller":
        return "simply_supported"
    if member.root == "clamped" and member.end == "clamped":
        return "clamped"
    raise UnmappableElementError(
        f"lumped member '{member.name}'",
        f"supports ({member.root}, {member.end}): the own engine's lumped beam is cantilever, pinned-roller or "
        "clamped-clamped",
    )


def member_node_names(model: PhysicsModel) -> tuple[str, ...]:
    """Names of the member node poses the native adapter publishes after the neutral bodies in
    `PhysicsOutputs.bodies`: each lumped member in neutral order, its chain bodies root to tip, `<member>.node<k>`
    (k from 0; a pinned root's spring-free pin segment is node 0, so a pinned member has segments + 1 nodes). Each
    pose is the segment body's frame: origin at its joint on the member axis, x along the member."""
    names: list[str] = []
    for member in model.lumped_members:
        count = int(member.segments)
        if member.root == "pinned":
            count += 1
        names.extend(f"{member.name}.node{k}" for k in range(count))
    return tuple(names)


def _member(
    member: LumpedMember,
    index: Mapping[str, int],
    joint_names: Mapping[str, str],
    h: float,
    report: list[Approximation],
    scheme: Scheme,
    substeps: int,
) -> dict[str, Any]:
    section = member.section
    ends = _ends(member)
    flexural = float(section.elastic_modulus) * float(section.second_moment_of_area)
    mass_per_length = float(section.density) * float(section.area)
    beta = 1.875104
    if ends == "simply_supported":
        beta = math.pi
    if ends == "clamped":
        beta = 4.730041
    omega = (beta / float(section.length)) ** 2 * math.sqrt(flexural / mass_per_length)
    x = omega * h
    title = member_title(member)
    report.append(
        Approximation(
            f"lumped member '{member.name}': {member.segments} segments, {ends}; first mode "
            f"{omega / (2 * math.pi):.6g} Hz {scheme.integrates()}: {scheme.mode(x)} ({scheme.source()})",
            mode_plain(FLEXIBLE, title, x, scheme, substeps, damped=float(member.node_damping) > 0.0),
        )
    )
    report.append(
        Approximation(
            f"lumped member '{member.name}': bends in one plane only, about its frame z; out-of-plane bending and "
            "torsion are rigid (ruling 65)",
            Plain(
                "bending is simulated in one plane, twist and bending sideways are not and read as none. If a load "
                "pushes sideways or twists, check that by hand.",
                FLEXIBLE,
                ((title, ""),),
            ),
        )
    )
    if len(member.carries) > 0:
        carried = ", ".join(f"'{name}'" for name in member.carries)
        detail = (
            f"lumped member '{member.name}': carries {carried} by load-path coupling (ENG-052, ruling 63): their "
            "in-plane transverse force and bending moment reach the parent through the member's nodes, one step "
            "lagged: the force by the lever rule between the load nodes, the moment by its share between the "
            "stations (the supports and the segment midpoints), with the lumping error second order in the segment "
            "length (brief M4-E16); the carried bodies move with the parent and do not ride the deflected member, a "
            "position error equal to the member's deflection at each carried body; their mass (each carried body "
            "and its tree descendants) loads the member's inertia at the foot point for its deflection motion, no "
            "added weight and no rotary inertia (brief M3-E7d, ruling 70 b), its momentum carried as a carriage "
            "travels (brief M3-E7e), so the member rings below the unloaded "
            "first mode stated above; the lag is checked at load "
            "against its stability boundary (refused above it, ruling 67); the run's largest deflection and the lag's "
            "ratio and per-step factor are recorded after the run"
        )
        # The run's last line on the member says the same with the number: one printed line (`report_lines`).
        report.append(Approximation(detail, Plain(BENT_UNDER_LOAD, FLEXIBLE, ((title, ""),))))
    entry: dict[str, Any] = {
        "parent": index.get(member.parent, -1),
        "position": _floats(member.position),
        "orientation": _floats(member.orientation),
        "youngs_modulus": float(section.elastic_modulus),
        "area_moment": float(section.second_moment_of_area),
        "density": float(section.density),
        "area": float(section.area),
        "length": float(section.length),
        "segments": int(member.segments),
        "node_damping": float(member.node_damping),
        "ends": ends,
        "roller_mass_fraction": float(member.roller_mass_fraction),
    }
    if len(member.carries) > 0:
        entry["carried"] = [index[name] for name in member.carries]
        entry["name"] = title
        entry["carried_joints"] = [joint_names[name] for name in member.carries]
    return entry


def _rope(
    rope: Rope,
    index: Mapping[str, int],
    model: PhysicsModel,
    h: float,
    report: list[Approximation],
    scheme: Scheme,
    substeps: int,
) -> dict[str, Any]:
    gravity = _gravity(model)
    length = float(rope.rest_length)
    swing = math.sqrt(gravity / length) * h
    report.append(
        Approximation(
            f"rope '{rope.name}': lumped chain of {rope.segments} segments (ADR 0016); swing mode omega = sqrt(g / L), "
            f"{scheme.mode(swing)} ({scheme.source()}); the neutral rope carries no attachment damping or friction: 0",
            mode_plain("Rope", rope.name, swing, scheme, substeps, "swing"),
        )
    )
    if scheme.tier:
        detail = (
            f"rope '{rope.name}' on the second-order tier: segments taut throughout are smooth (second order), the "
            "smooth step iterated to convergence at its end (Newton, ENG-055 U37: within ADR 0017's elastic energy "
            "class, 1e-9 of E_0, when a light node turns within a step; round 7 ruling 21), an iteration that does not "
            "converge within its cap and a segment changing class (slack to taut or back) each end the run naming the "
            "rope (invariant 7)"
        )
        text = (
            "`integrator: generalized_alpha` follows a rope only while taut: if a piece goes slack the run ends and "
            "says so. For a rope that must go slack leave `integrator` out of the case."
        )
        report.append(Approximation(detail, Plain(text, "Rope", ((rope.name, ""),))))
    if rope.to_body != WORLD and not scheme.tier:
        load = next(body.mass for body in model.bodies if body.name == rope.to_body)
        snatch = math.sqrt(float(rope.axial_stiffness) / (length * float(load))) * h
        if snatch > SNATCH_LIMIT:
            # The product goes as the step.
            again, count = advice(math.ceil(substeps * snatch / SNATCH_LIMIT))
            # Ruling 22's 15 percent is of a rope between stiff ends. On the arm of ACC-056 the pull was 45 percent low,
            # and still 37 percent at the count this line needs: so the largest that any line names.
            head = (
                "after slack the first pull reads too low, by 15 % on a stiff machine and far more on one that gives."
            )
            ending = (
                "If that happens, take the most `substeps` a line names, at least `physics: {substeps: {substeps}}`."
            )
            if again == TAKES_MORE:
                ending = "If that happens, a right pull takes about {substeps} `substeps` or more."
            most, finest = f"{_sentence(THE_MOST_IS)}.", f"{AS_FINE_AS_IT_GOES}."
            report.append(
                Approximation(
                    f"rope '{rope.name}': snatch omega_s h = {snatch:.3g} above {SNATCH_LIMIT}: the first snatch peak "
                    "reads about 15 percent low between stiff ends (ruling 22) and far lower where they give",
                    advised(head, ending, most, finest, count, "Rope", ((rope.name, ""),)),
                )
            )
    breaking: float | None = None
    if rope.breaking_tension is not None:
        breaking = float(rope.breaking_tension)
    out: dict[str, Any] = {
        "name": rope.name,
        "from_body": index.get(rope.from_body, -1),
        "from_point": _floats(rope.from_point),
        "to_body": index.get(rope.to_body, -1),
        "to_point": _floats(rope.to_point),
        "segments": int(rope.segments),
        "axial_rigidity": float(rope.axial_stiffness),
        "damping": float(rope.damping),
        "mass_per_length": float(rope.mass_per_length),
        "rest_length": length,
        "breaking_tension": breaking,
        "attachment_damping": 0.0,
        "attachment_friction": 0.0,
    }
    if rope.drag_coefficient is not None and rope.diameter is not None:
        out["drag_coefficient"] = float(rope.drag_coefficient)
        out["diameter"] = float(rope.diameter)
    return out


def _gravity(model: PhysicsModel) -> float:
    return math.sqrt(sum(float(value) ** 2 for value in model.gravity))


def _rotate(q: Sequence[float], v: Sequence[float]) -> tuple[float, float, float]:
    w, x, y, z = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    )


def _static_load(model: PhysicsModel, driven: Body) -> float | None:
    """The weight the driven joint carries in the reference configuration, N: for a prismatic joint the subtree mass
    times gravity along the joint axis in world axes; None for a revolute output (its load torque depends on the
    pose) or a joint without an axis."""
    joint = driven.joint
    if joint is None or joint.type != "prismatic" or joint.axis is None:
        return None
    axis = _floats(joint.axis)
    norm = math.sqrt(sum(value * value for value in axis))
    axis = [value / norm for value in axis]
    body: Body | None = driven
    while body is not None and body.joint is not None:
        axis = list(_rotate(_floats(body.joint.orientation), axis))
        body = next((item for item in model.bodies if item.name == body.parent), None)
    along = sum(float(g) * a for g, a in zip(model.gravity, axis, strict=True))
    return abs(along) * driven_mass(model, driven.name)


def _creep_line(transmission: Any, model: PhysicsModel, driven: Body) -> str | None:
    """The regularised efficiency switch (ruling 47, PHY-031, ruling 44): None at efficiency one; for a self-locking
    screw the path-dependent sag band of the lock row (ruling 48)."""
    eta = float(transmission.efficiency)
    if eta >= 1.0:
        return None
    n = abs(output_per_input(transmission))
    text = (
        f"transmission '{transmission.name}': efficiency switch regularised below the shaft speed omega_s = "
        f"{SLIP_VELOCITY} rad/s (ruling 47): a shaft held by a drive K, D_d against an output force F sags exactly "
        f"n F / K, approached as a creep with tau = (n F (1 / eta - 1) / omega_s + D_d) / K driving the load and "
        f"(n F (1 - eta) / omega_s + D_d) / K back-driven, n = {n:.6g}, eta = {eta:.6g}"
    )
    load = _static_load(model, driven)
    if load is not None and load > 0.0:
        forward = n * load * (1.0 / eta - 1.0) / SLIP_VELOCITY
        backward = n * load * (1.0 - eta) / SLIP_VELOCITY
        text += (
            f"; at the static load F = {load:.6g} N: sag {n * load:.6g} / K, tau = ({forward:.6g} + D_d) / K driving, "
            f"({backward:.6g} + D_d) / K back-driven"
        )
    if isinstance(transmission, LeadScrew) and bool(transmission.self_locking):
        band = "n F / K"
        if load is not None and load > 0.0:
            band = f"{n * load:.6g} / K"
        text += (
            f"; self-locking: a one-sided row on the shaft holds it (ruling 48), so under a spring drive the sag is "
            f"path-dependent in [0, {band}]"
        )
    return text


def carried_member_lines(model: PhysicsModel, values: Sequence[tuple[float, ...]]) -> tuple[Approximation, ...]:
    """One line per carrying member at the end of a native run (ENG-052, PHY-035): the run's largest deflection at a
    carried joint (the position error the carried bodies ignore) and the lag's stability at load, (deflection, r,
    omega h, factor, ...) per member in document order (`CarriedRecord.values()`)."""
    lines: list[Approximation] = []
    for member, value in zip(model.lumped_members, values, strict=True):
        if len(member.carries) == 0:
            continue
        deflection, ratio, omega_h, factor = value[0], value[1], value[2], value[3]
        lag = "parent fixed across the member, the lagged load is feed-forward"
        if factor > 0.0:
            boundary = 0.5 * (1.0 + omega_h * omega_h)
            lag = (
                f"lag ratio r {ratio:.6g} against its boundary (1 + x^2) / 2 = {boundary:.6g} at omega h "
                f"{omega_h:.6g}, largest per-step factor {factor:.9g}"
            )
        lines.append(
            Approximation(
                f"lumped member '{member.name}': largest deflection at a carried joint over the run {deflection:.6g} "
                f"m, the position error load-path coupling ignores; {lag} (ENG-052, PHY-035)",
                Plain(BENT_UNDER_LOAD, FLEXIBLE, ((member_title(member), length_text(deflection)),)),
            )
        )
    return tuple(lines)


def carried_validity_lines(model: PhysicsModel, values: Sequence[tuple[float, ...]]) -> tuple[Approximation, ...]:
    """Per carrying member at the end of a native run (ENG-052, PHY-035, brief M3-E7c, ruling 69): the pair's net work
    on the member and the largest dynamic ratio against the limit with what it was formed from, and, when the engine
    flagged the member, a line that the one-way carried-load result is not valid for it from the flagged time and why.
    `CarriedRecord.values()` per member in document order: (..., work J, largest force N, largest quasi-static
    deflection m, largest ratio, unresolved, unresolved from s, at the largest ratio: foot position m, floor m, window
    peak m, largest nodal deflection relative to the own-weight shape m)."""
    lines: list[Approximation] = []
    for member, value in zip(model.lumped_members, values, strict=True):
        if len(member.carries) == 0:
            continue
        work, force, quasi_static, ratio = value[4], value[5], value[6], value[7]
        unresolved, since = bool(value[8]), value[9]
        position, floor, window, sample = value[10], value[11], value[12], value[13]
        plain = _shaken_plain(member_title(member), float(ratio), unresolved, float(since))
        detail = (
            f"lumped member '{member.name}': the carried load-path pair did {work:.6g} J of net work on the member "
            f"over the run (energy the carried bodies never lose: they do not ride the deflection); largest rerouted "
            f"force {force:.6g} N, largest quasi-static deflection {quasi_static:.6g} m, largest dynamic ratio "
            f"from the evaluation start (the member's largest nodal deflection relative to its own-weight shape, over "
            f"the larger of the carried loads' largest nodal quasi-static deflection within the window of the "
            f"member's first loaded mode and the carried weight's worst-case static deflection over its travel) "
            f"{ratio:.6g} against the limit {CARRIED_RATIO_LIMIT:.6g}, at that step the foot at {position:.6g} m, "
            f"the largest nodal relative deflection {sample:.6g} m, the window peak {window:.6g} m and the floor "
            f"{floor:.6g} m; no flag bounds only this: from the evaluation start the member's largest deflection "
            f"relative to its own-weight shape stayed within {CARRIED_RATIO_LIMIT:.6g} times that base (ENG-052, "
            f"PHY-035, rulings 74, 76, 77)"
        )
        lines.append(Approximation(detail, plain))
        if unresolved:
            detail = (
                f"lumped member '{member.name}': the one-way carried-load result is not valid from t = {since:.6g} s: "
                f"relative to its own-weight shape the member deflects somewhere more than {CARRIED_RATIO_LIMIT:.6g} "
                f"times the larger of the largest nodal quasi-static deflection of its carried loads within the "
                f"window and the carried weight's worst-case static deflection over its travel, more than a load "
                f"applied no faster than suddenly causes, so the carried system drives it near its own frequency, "
                f"where the missing back-reaction of the one-way coupling matters; full coupling is milestone 4 "
                f"(ruling 69, ENG-052)"
            )
            text = STRESS_UNKNOWN
            if _turned_at_its_wall(model, member):
                text = STRESS_BY_HAND
            lines.append(Approximation(detail, Plain(text, FLEXIBLE, ((member_title(member), ""),))))
    return tuple(lines)


def _turned_at_its_wall(model: PhysicsModel, member: LumpedMember) -> bool:
    """Whether the member is a cantilever clamped to its body where the joint of that body turns it, in the plane it
    bends in, and nothing else hangs on that body: the moment of that joint is then the member's at its wall, and that
    of the body's own mass. With a counterweight on the body it would be less."""
    joint = next(body.joint for body in model.bodies if body.name == member.parent)
    if joint is None or joint.type != "revolute" or member.root != "clamped" or member.end != "free":
        return False
    if any(float(value) != 0.0 for value in member.position):
        return False
    axis = [float(value) for value in joint.axis]
    across = _rotate([float(value) for value in member.orientation], (0.0, 0.0, 1.0))
    along = sum(a * b for a, b in zip(axis, across, strict=True)) / math.hypot(*axis)
    if abs(along) < 1.0 - 1e-9:
        return False
    others = [body.name for body in model.bodies if body.parent == member.parent and body.name not in member.carries]
    others += [other.name for other in model.lumped_members if other.parent == member.parent and other != member]
    others += [rope.name for rope in model.ropes if member.parent in (rope.from_body, rope.to_body)]
    others += [loop.name for loop in model.constraints if member.parent in (loop.body_a, loop.body_b)]
    return len(others) == 0


def _shaken_plain(name: str, ratio: float, unresolved: bool, since: float) -> Plain:
    """What the dynamic ratio (ENG-052) says to a reader: how far a body that carries a load was bent, in times of how
    far the hardest pull of that load, held steady, would bend it. The load acts on the body and does not swing with
    it, so a blow lets the body ring alone, up to twice as far, where a real one swings with its load: the bending can
    be too high as well as too low."""
    subject = ((name, f"{ratio:.3g}"),)
    if unresolved:
        subject = ((name, ""),)
        text = (
            f"from {since:.4g} s on the body rang far more than the load explains, up to {ratio:.3g} times as far as a "
            "steady pull bends it. Bending and stress are not valid after that, and nothing judges them."
        )
    elif ratio > SHAKEN:
        text = (
            "the body rang and bent the number in brackets times as far as the load's pull, held steady, would. Take "
            "bending and stress as right to that factor at best, too high or too low."
        )
    elif ratio > 0.0:
        text = (
            "the body bent at most the number in brackets times as far as the load's hardest pull, held steady, would "
            f"bend it; up to {SHAKEN:g} the body hardly rang alone. Nothing to do."
        )
    else:
        subject = ((name, ""),)
        text = (
            "this run judged no bending under a load, so it does not say whether the load shakes the body. If the run "
            "ended in an error, repair that first."
        )
    return Plain(text, FLEXIBLE, subject)


def driven_mode_lines(
    model: PhysicsModel,
    decays: Sequence[tuple[int, float]],
    scheme: Scheme | None = None,
    substeps: int = 1,
    undamped: Collection[str] = (),
) -> tuple[Approximation, ...]:
    """One line per driven joint from the largest scheme decay pi x the engine published over the run (rulings 44,
    45): the drive stiffness is the controller's, so the driven mode is known only at run time; on the tier x = decay
    / pi takes the tier's amplification (PHY-039). `undamped` names the joints of motors that state no damping."""
    if scheme is None:
        scheme = Scheme()
    lines: list[Approximation] = []
    loose = {item.shaft_joint: item.name for item in model.transmissions if not float(item.damping) > 0.0}
    for joint, decay in decays:
        name = model.bodies[joint].name
        found = model.bodies[joint].joint
        if found is not None:
            name = found.name
        own = scheme
        if name in _joints_with_backlash(model):
            own = Scheme()
        x = float(decay) / math.pi
        lines.append(
            Approximation(
                f"driven joint '{name}': drive mode at run time, largest over the run "
                f"{own.mode(x)} ({_scheme_label(own)}, {_driven_source(own)})",
                mode_plain(
                    _drive_kind(model, name),
                    name,
                    x,
                    own,
                    substeps,
                    "drive",
                    name not in undamped,
                    loose.get(name, ""),
                ),
            )
        )
    return tuple(lines)


def _drive_kind(model: PhysicsModel, joint: str) -> str:
    if any(transmission.shaft_joint == joint for transmission in model.transmissions):
        return "Motor shaft"
    return "Driven joint"


def _joints_with_backlash(model: PhysicsModel) -> frozenset[str]:
    return frozenset(
        body.joint.name
        for body in model.bodies
        if body.joint is not None and any(dof.backlash != 0.0 for dof in _dofs(body))
    )


def _backlash_lines(model: PhysicsModel, drivable: set[str], scheme: Scheme) -> list[Approximation]:
    """One line per joint DOF with a backlash (ENG-015, PHY-040): what it acts in series with, or that nothing drives or
    holds the joint and it has no effect. A joint drive acts on a joint's first DOF only."""
    driven = {transmission.driven_joint: transmission for transmission in model.transmissions}
    shafts = {transmission.shaft_joint for transmission in model.transmissions}
    lines: list[Approximation] = []
    for body in model.bodies:
        joint = body.joint
        if joint is None:
            continue
        for index, dof in enumerate(_dofs(body)):
            if dof.backlash == 0.0:
                continue
            unit = "rad"
            if isinstance(dof, LinearDof):
                unit = "m"
            play = float(dof.backlash)
            label = f"joint '{joint.name}' DOF {index}: backlash {play:.6g} {unit}"
            shown = _play_text(play, unit)
            subject = ((joint.name, shown),)
            transmission = driven.get(joint.name)
            if transmission is not None:
                band = float(transmission.backlash)
                detail = (
                    f"{label} in series with transmission '{transmission.name}' (its own dead band {band:.6g} {unit}): "
                    f"one dead band of {band + play:.6g} {unit} at the joint, the part between them without mass "
                    "(ENG-015)"
                )
                text = (
                    f"this play and that of '{transmission.name}' work as one gap of {_play_text(band + play, unit)}. "
                    "Nothing to do."
                )
                lines.append(Approximation(detail, Plain(text, "Joint", subject)))
            elif joint.name in drivable and index == 0:
                flanks = "contact read at the step's start, the push at its end (backward Euler)"
                if scheme.tier:
                    flanks = "each flank a unilateral row of the second-order tier, first order in contact"
                where = ""
                text = (
                    "inside the play, in brackets, nothing pushes the part; leaving a side fast, the part runs ahead "
                    "of the real one. Nothing to do unless the moves are as small as the play."
                )
                if joint.name in shafts:
                    text = (
                        "this play, in brackets, lies between the motor and the motor's own shaft, not between shaft "
                        "and load. Give play in a gear or belt to that part or to the joint that moves."
                    )
                    where = (
                        "; a transmission's reaction acts on the shaft body itself, so a play between the shaft and "
                        "its load belongs on the transmission or the driven joint"
                    )
                detail = (
                    f"{label} between the joint's drive and its body: no force while the body is within "
                    f"{0.5 * play:.6g} {unit} of the drive's rest, beyond it the drive's spring and damper from the "
                    "flank while they push the body, 0 where they would pull it; the driving part without mass and, "
                    f"once the flank lets go, taken as settled at the rest, {flanks}. Exact while a flank pushes; "
                    "after it lets go at a speed v the body runs ahead of the real one by up to about D |v| / K, "
                    f"which matters when that is not small against {play:.6g} {unit} "
                    f"(ENG-015){where}"
                )
                lines.append(Approximation(detail, Plain(text, "Joint", subject)))
            else:
                detail = (
                    f"{label} has no effect: nothing drives or holds the joint, and its own spring, damping, friction "
                    "and limits act on the body directly (ENG-015)"
                )
                text = (
                    "this play, in brackets, changes nothing, for no motor, gear or belt moves the joint. Take the "
                    "play out, or give one to the joint that is moved."
                )
                lines.append(Approximation(detail, Plain(text, "Joint", subject)))
    return lines


def _play_text(play: float, unit: str) -> str:
    if unit == "rad":
        return f"{math.degrees(play):.3g} degrees"
    return f"{1e3 * play:.3g} mm"


def _driven_source(scheme: Scheme) -> str:
    if scheme.tier:
        return "ADR 0017, PHY-039"
    return "rulings 44, 45"


def tier_lines(
    values: tuple[str, float, int, int, int, float, float, float, float, bool], substeps: int = 1
) -> tuple[Approximation, ...]:
    """The tier's run lines (PHY-039 (3), (4)) from `NativeAdapter.tier_record().values()`: (integrator, rho_inf,
    engine steps, summed class changes, summed restarts, gravity mode omega_b at the start pose (rad/s), largest
    neutral joint angular rate over the run (rad/s), engine step h (s), the refusal bound on x_b, balanced start). The
    bias line for
    each part whose loss per period exceeds `BIAS_LOSS_LIMIT`; the class-change line when any step changed class;
    none on backward Euler."""
    integrator, rho_inf, steps, class_changes, _restarts, gravity, rate, h, _bound, _balanced = values
    if integrator != GENERALIZED_ALPHA:
        return ()
    lines: list[Approximation] = []
    for part, omega in (("gravity mode at the start pose", gravity), ("largest joint angular rate", rate)):
        x = float(omega) * float(h)
        loss = tier_bias_loss(x, float(rho_inf))
        if loss > BIAS_LOSS_LIMIT:
            # The loss goes as the step cubed.
            again, count = advice(math.ceil(substeps * (loss / BIAS_LOSS_LIMIT) ** (1.0 / 3.0)))
            motion = "The machine swings so fast under its own weight that this time step takes"
            if part != "gravity mode at the start pose":
                motion = "A joint turns so fast that this time step takes"
            head = f"{motion} {share_text(loss)} off a swing of that pace."
            most, finest = f"If that matters, {MOST_THAT_RUNS}.", f"{AS_FINE_AS_IT_GOES}."
            detail = (
                f"bias without a Jacobian on the second-order tier ({part}): omega_b = {float(omega):.6g} rad/s, "
                f"x_b = {x:.3g}, loss per period pi [(1 - alpha_f) beta + ((1 - rho_inf) / (1 + rho_inf))^3] x_b^3 = "
                f"{loss:.3g}, above {BIAS_LOSS_LIMIT:g} (ADR 0017, PHY-039)"
            )
            lines.append(Approximation(detail, advised(head, f"If that matters, {again}.", most, finest, count)))
    if int(class_changes) > 0:
        share = int(class_changes) / max(int(steps), 1)
        text = (
            f"In {share_text(share)} of the time steps something let go or stopped, a rope's piece or a shaft; those "
            "steps are no finer with `integrator: generalized_alpha` than without it. Nothing to do."
        )
        detail = (
            f"second-order tier: {int(class_changes)} of {int(steps)} engine steps ({share:.3g}) changed an element's "
            "class (a slack chain, a stopping lossy shaft) and took the start rule's acceleration, first order on "
            "those steps (ENG-055, round 7 ruling 17, PHY-039)"
        )
        lines.append(Approximation(detail, Plain(text)))
    return tuple(lines)


RopeReport = tuple[int, float, float, float, float, int, float]
RopeValues = tuple[int, float, float, Sequence[RopeReport]]


def held_tensions(values: RopeValues) -> list[float]:
    """Per rope, from `NativeAdapter.rope_record().values()`: the engine's `held_tension`, N, the largest force over the
    breaking tension that a step begun before the evaluation start applied along a segment, 0 without one (PHY-036)."""
    return [float(report[6]) for report in values[3]]


def rope_lines(model: PhysicsModel, values: RopeValues, substeps: int = 1) -> tuple[Approximation, ...]:
    """The run's rope lines (PHY-041) from `NativeAdapter.rope_record().values()`: (engine steps, engine step h (s),
    limit of the share, per rope in model order (steps its taut set came back in, start of the first (s), largest share
    of the energy of its own motion and stretch one step made from nothing, start of that step (s), most a segment that
    pulled turned in it (rad), steps above the limit, held tension (N))). One line per rope whose set came back, then
    one per rope with a step above the limit; none otherwise. The engine ends a run that does both (ENG-047).
    `substeps` are the run's."""
    steps, h, limit, reports = values
    returned: list[Approximation] = []
    over: list[Approximation] = []
    for rope, report in zip(model.ropes, reports, strict=True):
        count, first, share, at, turn, above, _held = report
        if int(count) > 0:
            detail = (
                f"rope '{rope.name}': taut segments settled by the stretch their pull is made of, not by their length "
                f"at the step's end, where the two do not agree: in {int(count)} of {int(steps)} engine steps, the "
                f"first at {float(first):.6g} s (at most {100.0 * float(share):.3g} % of the energy of the rope's own "
                f"motion and stretch made from nothing in one step, limit {100.0 * float(limit):.3g} %); a segment may "
                "then be off its rest length by the arc its end moves on, which falls with the step squared (ENG-047, "
                "PHY-041)"
            )
            subject = (rope.name, share_text(float(share)))
            plain: Plain = advised(
                "pieces go slack and taut within one time step: up to the share in brackets of the rope's energy came "
                "from nothing.",
                f"If swing or pull matters, raise `substeps` until that is {share_text(0.0)}.",
                f"{_sentence(THE_MOST_IS)}.",
                f"{AS_FINE_AS_IT_GOES}.",
                0,
                "Rope",
                (subject,),
                raised_until(substeps),
            )
            if share_text(float(share)) == share_text(0.0):
                text = (
                    "pieces go slack and taut within one time step, and the share in brackets of the rope's energy at "
                    "most came from nothing. Nothing to do."
                )
                plain = Plain(text, "Rope", (subject,))
            returned.append(Approximation(detail, plain))
        if int(above) > 0:
            again, needed = advice(TOO_FAST_FACTOR * substeps)
            detail = (
                f"rope '{rope.name}': the step of {float(h):.6g} s is too long for how fast it moves: more than "
                f"{100.0 * float(limit):.3g} % of the energy of the rope's own motion and stretch made from nothing in "
                f"{int(above)} of {int(steps)} engine steps, the worst at {float(at):.6g} s "
                f"({100.0 * float(share):.3g} %, a segment turning by {float(turn):.3g} rad); its motion and tension "
                "are not to be relied on from there: use a smaller physics step (more substeps) or "
                "fewer segments (ENG-047, PHY-041)"
            )
            if again == TAKES_MORE:
                again = "right ones take about {substeps} `substeps`"
            subject = (rope.name, f"{share_text(float(share))} at {float(at):.3g} s")
            plain = advised(
                "too fast for this time step: one made the share in brackets of the rope's energy from nothing.",
                f"Swing and pull are wrong after that: {again}.",
                f"Swing and pull go wrong there; {THE_MOST_IS}.",
                "Swing and pull go wrong there; more `substeps` can end the run: take fewer `segments`.",
                needed,
                "Rope",
                (subject,),
                short="one time step made the share in brackets of the rope's energy from nothing.",
            )
            over.append(Approximation(detail, plain))
    return (*returned, *over)


EFFICIENCY_LOSS_ERROR_LIMIT = 0.05


def static_start_lines(
    values: tuple[bool, bool, int, float, str, float, Sequence[str]], model: PhysicsModel
) -> tuple[Approximation, ...]:
    """The run report's static start note from `NativeAdapter.static_start_record().values()` (ENG-054, PHY-038):
    one line when the second step applied a static start (the first is held at the start pose): solves, the largest
    coordinate change in m or rad with the engine's label of that coordinate, the largest residual generalized force,
    and every transmission shaft that had no drive in the solve ("static start: <joint> had no drive: solved free");
    none otherwise. Its plain text (SCO-013) names what moved most as the design does, with its own unit."""
    _requested, applied, solves, change, coordinate, residual, undriven = values
    if not applied:
        return ()
    moved = "no coordinate moved"
    if coordinate != "":
        moved = f"largest coordinate change {change:.6g} m or rad ({coordinate})"
    free = "".join(f"; static start: {joint} had no drive: solved free" for joint in undriven)
    detail = (
        f"static start (ENG-054): the second step started from the static equilibrium of the start pose after "
        f"{solves} solves, {moved}, largest residual {residual:.3g} N or N m{free}"
    )
    return (Approximation(detail, _static_start_plain(model, float(change), coordinate, undriven)),)


def _static_start_plain(model: PhysicsModel, change: float, coordinate: str, undriven: Sequence[str]) -> Plain:
    text = "As `static_start` asks, the machine is at rest from the start"
    ending = "Nothing to do."
    moved = _moved(model, coordinate)
    if coordinate == "":
        text += ", which is where the case puts it"
    elif moved is not None:
        part, unit = moved
        text += f": for that {part} moved most from where the case puts it, by {number_text(change)} {unit}"
        if part.startswith("'"):
            ending = "If an encoder reads that, it counts it at once: let your firmware allow for it."
    if len(undriven) > 0:
        listed = ", ".join(f"'{joint}'" for joint in undriven)
        if len(undriven) > 2:
            listed = f"'{undriven[0]}' and {len(undriven) - 1} more"
        text += f"; no motor or brake held {listed} yet"
    return Plain(f"{text}. {ending}")


_COORDINATE = re.compile(r"body (?P<body>\d+) \((?P<name>.*)\) dof (?P<dof>\d+) \(")


def _moved(model: PhysicsModel, coordinate: str) -> tuple[str, str] | None:
    """What the engine's label of a coordinate (`MultibodyProvider::coordinate_label`) is in the design, and the unit
    it moves in; None for a label of nothing the document has. The engine numbers the document's bodies first, then
    every member's chain in turn (a pin at a pinned root, the segments, a roller where the end is held), then the
    ropes' nodes, which it names."""
    found = _COORDINATE.match(coordinate)
    if found is None:
        return None
    body, dof = int(found["body"]), int(found["dof"])
    if body < len(model.bodies):
        joint = model.bodies[body].joint
        # The engine's order in a joint of both: planar x, y, angle; free three angles, then x, y, z.
        lengths: dict[str, tuple[int, ...]] = {"prismatic": (0,), "planar": (0, 1), "free": (3, 4, 5)}
        unit = "rad"
        if joint is not None and dof in lengths.get(joint.type, ()):
            unit = "m"
        return f"'{model.bodies[body].name}'", unit
    rope = re.match(r"rope (\d+) node ", found["name"])
    if rope is not None:
        return f"a piece of rope '{model.ropes[int(rope[1])].name}'", "m"
    first = len(model.bodies)
    if any(WORLD in (constraint.body_a, constraint.body_b) for constraint in model.constraints):
        first += 1
    for member in model.lumped_members:
        count = int(member.segments)
        if member.root == "pinned":
            count += 1
        held = _ends(member) != "cantilever"
        if held:
            count += 1
        if body < first + count:
            if held and body == first + count - 1:
                return f"the far end of '{member_title(member)}'", "m"
            return f"a piece of '{member_title(member)}'", "rad"
        first += count
    return None


def efficiency_damping_lines(
    model: PhysicsModel, values: Sequence[tuple[int, float, float]], substeps: int = 1
) -> tuple[Approximation, ...]:
    """One line per transmission in `NativeAdapter.efficiency_damping_record()` whose summed loss-energy bound B
    exceeds `EFFICIENCY_LOSS_ERROR_LIMIT` times the loss energy E applied, both from the case's evaluation start (E9,
    ENG-056, brief M4-E10; engine transmission.hpp (iv)): the engine takes the loss at the step's start coupling force,
    so B bounds how wrong the loss energy can be."""
    lines: list[Approximation] = []
    for index, error, energy in values:
        if not float(error) > EFFICIENCY_LOSS_ERROR_LIMIT * float(energy):
            continue
        name = model.transmissions[int(index)].name
        share = "unbounded"
        shown = "without a bound"
        if float(energy) > 0.0:
            share = f"{float(error) / float(energy):.4g} of it"
            shown = share_text(float(error) / float(energy))
        plain = advised(
            "what the `efficiency` takes may be wrong by the share in brackets or more at this time step.",
            "If the motor's torque matters, raise `substeps` until this line is gone.",
            f"If the motor's torque matters, {MOST_THAT_RUNS}.",
            f"{AS_FINE_AS_IT_GOES}.",
            0,
            transmission_kind(model.transmissions[int(index)]),
            ((name, shown),),
            raised_until(substeps),
            short="what the `efficiency` takes may be wrong by the share in brackets or more.",
        )
        detail = (
            f"transmission '{name}': efficiency loss taken at each step's start coupling force: loss energy "
            f"{float(energy):.6g} J from the evaluation start, wrong by at most {float(error):.6g} J ({share}; "
            f"stated above {EFFICIENCY_LOSS_ERROR_LIMIT:g}; ENG-056, PHY-031)"
        )
        lines.append(Approximation(detail, plain))
    return tuple(lines)


def _transmission(
    transmission: Any,
    model: PhysicsModel,
    joints: Mapping[str, int],
    h: float,
    report: list[Approximation],
    scheme: Scheme,
    substeps: int,
) -> dict[str, Any]:
    ratio = 0.0
    reverses = False
    self_locking = False
    if isinstance(transmission, BeltPulley):
        ratio = float(transmission.pulley_radius)
    elif isinstance(transmission, LeadScrew):
        ratio = float(transmission.lead)
        self_locking = bool(transmission.self_locking)
    elif isinstance(transmission, GearPair):
        ratio = abs(float(transmission.ratio))
        reverses = float(transmission.ratio) < 0.0
    else:
        raise UnmappableElementError(f"transmission {transmission!r}", "unknown transmission type")
    driven = model.bodies[joints[transmission.driven_joint]]
    stiffness = float(transmission.stiffness)
    damping = float(transmission.damping)
    loss = "no damping (ruling 10)"
    if damping > 0.0:
        loss = f"damping {damping:.6g} at the output (ruling 78)"
    if isinstance(transmission, GearPair):
        inertia = driven_inertia(model, driven.name)
        omega = math.sqrt(stiffness / inertia)
        mode = (
            f"omega = sqrt(k / I) = {omega:.6g} rad/s on the output inertia I = {inertia:.6g} kg m^2 about the driven "
            f"joint's axis, the shaft held: {scheme.mode(omega * h)}"
        )
        if damping > 0.0:
            loss += (
                f", zeta = D / (2 sqrt(k I)) = {damping / (2.0 * math.sqrt(stiffness * inertia)):.6g} on that inertia "
                f"(its subtree at the reference configuration), time constant 2 I / D = {2.0 * inertia / damping:.6g} s"
            )
    else:
        mass = driven_mass(model, driven.name)
        omega = math.sqrt(stiffness / mass)
        mode = f"omega = sqrt(k / m) = {omega:.6g} rad/s on the driven mass: {scheme.mode(omega * h)}"
        if damping > 0.0:
            loss += (
                f", zeta = D / (2 sqrt(k m)) = {damping / (2.0 * math.sqrt(stiffness * mass)):.6g} on the "
                f"driven mass m = {mass:.6g} kg (its bodies and member chains), time constant 2 m / D = "
                f"{2.0 * mass / damping:.6g} s"
            )
    kind = transmission_kind(transmission)
    detail = (
        f"transmission '{transmission.name}': compliant, stiffness {stiffness:.6g} at the output, {loss}; "
        f"efficiency {float(transmission.efficiency):.6g} both directions; mode on {mode} "
        f"({_scheme_label(scheme)}, {scheme.source()})"
    )
    report.append(
        Approximation(detail, mode_plain(kind, transmission.name, omega * h, scheme, substeps, damped=damping > 0.0))
    )
    creep = _creep_line(transmission, model, driven)
    if creep is not None:
        text = (
            "the `efficiency` acts only in motion: a load that is held creeps onto the exact place, where a real one "
            "may stick just short of that. Nothing to do."
        )
        if self_locking:
            text = (
                "a screw that holds a load by itself comes to rest where the way there leaves it, off by no more than "
                "the motor gives under the load. Nothing to do."
            )
        report.append(Approximation(creep, Plain(text, kind, ((transmission.name, ""),), always=True)))
    return {
        "type": transmission.type,
        "input_body": joints[transmission.shaft_joint],
        "output_body": joints[transmission.driven_joint],
        "ratio": ratio,
        "reverses": reverses,
        "efficiency": float(transmission.efficiency),
        "back_efficiency": float(transmission.efficiency),
        "self_locking": self_locking,
        "stiffness": stiffness,
        "damping": damping,
        "backlash": float(transmission.backlash),
        "slip": float(transmission.slip),
    }


def _scheme_label(scheme: Scheme) -> str:
    if scheme.tier:
        return "second-order tier"
    return "backward Euler"


def output_per_input(transmission: Any) -> float:
    """Driven travel per shaft radian, the engine's n (`output_per_input`): r, lead / 2 pi, 1 / ratio (signed)."""
    if isinstance(transmission, BeltPulley):
        return float(transmission.pulley_radius)
    if isinstance(transmission, LeadScrew):
        return float(transmission.lead) / (2.0 * math.pi)
    return 1.0 / float(transmission.ratio)


def _shaft_starts(model: PhysicsModel, starts: dict[str, float]) -> dict[str, float]:
    """A shaft starts where its driven joint does, theta = x / n, so the coupling starts unstretched (a shaft left at
    zero under a driven start of 0.1 m would stretch a belt by 0.1 m); an explicit shaft start is kept."""
    for transmission in model.transmissions:
        if transmission.driven_joint in starts and transmission.shaft_joint not in starts:
            starts[transmission.shaft_joint] = starts[transmission.driven_joint] / output_per_input(transmission)
    return starts


# ===== Loop closures ====================================================


@dataclass(frozen=True)
class ClosureGap:
    """How far a loop constraint is open: the distance of its two points, m, and on a hinge the angle between its two
    axes, rad (zero on a point), both as the engine measures drift (ENG-024)."""

    name: str
    body_a: str
    body_b: str
    distance: float
    angle: float


def _started(body: Body, starts: Mapping[str, float]) -> Body:
    """`body` with its joint's placement moved to the joint's start coordinate."""
    joint = body.joint
    if joint is None or joint.name not in starts:
        return body
    value = float(starts[joint.name])
    axis = [float(component) for component in joint.axis]
    norm = math.sqrt(sum(component * component for component in axis))
    unit = [component / norm for component in axis]
    if joint.type == "prismatic":
        step = _rotate(joint.orientation, [value * component for component in unit])
        position = tuple(float(joint.position[k]) + step[k] for k in range(3))
        return body.model_copy(update={"joint": joint.model_copy(update={"position": position})})
    half = 0.5 * value
    turn = (math.cos(half), *(math.sin(half) * component for component in unit))
    moved = joint.model_copy(update={"orientation": multiply(joint.orientation, turn)})
    return body.model_copy(update={"joint": moved})


def closure_gaps(model: PhysicsModel, starts: Mapping[str, float]) -> tuple[ClosureGap, ...]:
    """Each loop constraint's gap at the start pose: single-DOF joints at `starts`, every other joint at zero."""
    placed = model.model_copy(update={"bodies": tuple(_started(body, starts) for body in model.bodies)})
    poses = reference_poses(placed)
    poses[WORLD] = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    gaps: list[ClosureGap] = []
    for constraint in model.constraints:
        position_a, turn_a = poses[constraint.body_a]
        position_b, turn_b = poses[constraint.body_b]
        point_a = _rotate(turn_a, _floats(constraint.anchor_a))
        point_b = _rotate(turn_b, _floats(constraint.anchor_b))
        apart = [position_a[k] + point_a[k] - position_b[k] - point_b[k] for k in range(3)]
        angle = 0.0
        if isinstance(constraint, HingeConstraint):
            a = _rotate(turn_a, _floats(constraint.axis_a))
            b = _rotate(turn_b, _floats(constraint.axis_b))
            cross = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
            angle = math.atan2(math.hypot(*cross), a[0] * b[0] + a[1] * b[1] + a[2] * b[2])
        gaps.append(ClosureGap(constraint.name, constraint.body_a, constraint.body_b, math.hypot(*apart), angle))
    return tuple(gaps)


def _check_closed(model: PhysicsModel, starts: Mapping[str, float]) -> None:
    """A start pose that leaves a loop open is refused (invariant 7): the engine's position projection would close it
    in the first step by moving every body of the loop, with no word of it. The limit is the run's drift threshold."""
    distance_limit = float(model.run.drift_threshold_linear)
    angle_limit = float(model.run.drift_threshold_angular)
    problems: list[str] = []
    for gap in closure_gaps(model, starts):
        found: list[str] = []
        if gap.distance > distance_limit:
            found.append(f"its points are {gap.distance:.6g} m apart (at most {distance_limit:g} m)")
        if gap.angle > angle_limit:
            found.append(f"its axes are {gap.angle:.6g} rad apart (at most {angle_limit:g} rad)")
        if len(found) > 0:
            problems.append(f"closure '{gap.name}' between '{gap.body_a}' and '{gap.body_b}': {' and '.join(found)}")
    if len(problems) > 0:
        raise StartStateError(
            "the start pose leaves a loop open: "
            + "; ".join(problems)
            + "; start every joint of the loop at a coordinate that closes it (BLD-004, DES-056)"
        )


def _closure_line(constraint: Any, model: PhysicsModel) -> Approximation:
    held = "two axis rows"
    if not isinstance(constraint, HingeConstraint):
        held = "no axis row"
    text = (
        "the load is recorded, but no check of strength reads it; the checks that the machine stands and that parts "
        "keep clear also try poses the loop forbids. Check the joint by hand."
    )
    detail = (
        f"closure '{constraint.name}' ({constraint.type}) between '{constraint.body_a}' and '{constraint.body_b}': "
        f"three point rows and {held} per step, then {int(model.run.projection_iterations)} position projections "
        f"(ENG-012, drift at most {float(model.run.drift_threshold_linear):g} m, ENG-024); a direction the tree's "
        "joints already hold carries no force here, so an overconstrained loop's load in that direction is read at the "
        "tree's joints alone; its force is recorded (physics/constraints/force) and enters every joint reaction, and "
        "no integrity check reads or rates the closure itself; the load case export has no entry for it, so the load "
        "set of a body it holds lacks its force (INT-032); the tip_over and clearance rules sample each joint over its "
        "own range, poses the loop cannot reach included (INT-016, INT-018); driven-mass and damping-ratio figures and "
        "a brake's inverse inertia count the tree only, not the bodies coupled through the loop (BLD-004)"
    )
    return Approximation(detail, Plain(text, "Loop joint", ((constraint.name, ""),)))


# ===== Model ============================================================


def translate(
    model: PhysicsModel,
    step: float | None = None,
    payloads: Mapping[str, str] | None = None,
    starts: Mapping[str, float] | None = None,
    substeps: int = 1,
    evaluation_start: float = 0.0,
    static_start: bool = False,
    integrator: str = BACKWARD_EULER,
    rho_inf: float | None = None,
) -> Translation:
    """The engine model document and the approximation report (SCO-013); `step` (s) is the run's physics step when
    it is not the model's, `payloads` maps payload bodies to carriers, `starts` single-DOF joints to coordinates,
    `substeps` the engine steps per adapter step (written when above one; every line then uses h / substeps),
    `evaluation_start` (s) the time from which the carried-load validity flag is evaluated and a rope may snap (both
    keys written when above zero; ENG-052, PHY-035, ruling 74; ENG-047, PHY-036, ruling 75), `static_start` the
    run's request for a static start (ENG-054, PHY-038: `static_start` written only when true, so an unrequested
    document keeps its bytes), `integrator` and `rho_inf` the run's integrator tier (TST-051, PHY-038: `integrator` and
    `rho_inf` written only on the tier, rho_inf 0.5 when not given; the approximation lines then state the tier's
    scheme, PHY-039)."""
    if integrator not in (BACKWARD_EULER, GENERALIZED_ALPHA):
        raise UnmappableElementError(f"integrator {integrator!r}", f"not {BACKWARD_EULER} or {GENERALIZED_ALPHA}")
    if integrator == GENERALIZED_ALPHA and rho_inf is None:
        rho_inf = 0.5
    scheme = Scheme(integrator, rho_inf)
    if substeps < 1:
        raise UnmappableElementError(f"substeps {substeps}", "at least one engine step per adapter step")
    if not (math.isfinite(evaluation_start) and evaluation_start >= 0.0):
        raise UnmappableElementError(f"evaluation start {evaluation_start}", "a finite time in seconds, at least 0")
    h = float(model.run.step)
    if step is not None:
        h = float(step)
    h /= substeps
    detail = (
        f"native adapter: own engine, backward Euler on springs, dampers and contact (SemiImplicitEuler, ADR 0013) "
        f"at {h:.6g} s"
    )
    if scheme.tier:
        detail = (
            f"native adapter: own engine, second-order tier (generalized-alpha, rho_inf {rho_inf:g}, ADR 0017) on the "
            f"smooth forces and bilateral rows, backward Euler on the unilateral elements, at {h:.6g} s"
        )
    comparison = COMPARISON_FACTOR * substeps
    head = f"Time goes in steps of {1e3 * h:.3g} ms, and what is quicker than a few of them comes out smoothed."
    pace: Plain = advised(
        head,
        "To see whether a number depends on it, raise `substeps` as a line above says, or to {substeps} if none does.",
        f"To see whether a number depends on it, {MOST_THAT_RUNS}.",
        "More `substeps` can end the run: to see whether a number depends on the step, compare with a run at fewer.",
        comparison,
        always=True,
    )
    if comparison > LARGEST_ADVISED:
        pace = Plain(f"{head} Nothing to do unless a line above says so.", always=True)
    report: list[Approximation] = [Approximation(detail, pace)]
    index = {body.name: position for position, body in enumerate(model.bodies)}
    joints = {body.joint.name: position for position, body in enumerate(model.bodies) if body.joint is not None}
    bodies = [_body(body, index.get(body.parent, -1)) for body in model.bodies]
    anchor = -1
    if any(WORLD in (constraint.body_a, constraint.body_b) for constraint in model.constraints):
        anchor = len(bodies)
        bodies.append(_anchor())
    index_world = dict(index)
    index_world[WORLD] = anchor
    constraints: list[dict[str, Any]] = []
    for constraint in model.constraints:
        entry: dict[str, Any] = {
            "type": constraint.type,
            "body_a": index_world[constraint.body_a],
            "body_b": index_world[constraint.body_b],
            "point_a": _floats(constraint.anchor_a),
            "point_b": _floats(constraint.anchor_b),
        }
        if isinstance(constraint, HingeConstraint):
            entry["axis_a"] = _floats(constraint.axis_a)
            entry["axis_b"] = _floats(constraint.axis_b)
        constraints.append(entry)
        report.append(_closure_line(constraint, model))
    for body in model.bodies:
        joint = body.joint
        if joint is None:
            continue
        dofs = _dofs(body)
        for dof in dofs:
            if dof.friction > 0.0:
                creep = FRICTION_CREEP["rad"]
                if isinstance(dof, LinearDof):
                    creep = FRICTION_CREEP["m"]
                report.append(
                    Approximation(
                        f"joint '{joint.name}': Coulomb friction F = {float(dof.friction):.6g} regularised below v_s = "
                        f"{SLIP_VELOCITY} m/s or rad/s (ENG-014, ruling 38): a load L below F creeps at v_s L / F = "
                        f"{SLIP_VELOCITY / float(dof.friction):.3g} L, never faster than v_s",
                        Plain(
                            "friction does not hold perfectly still: a push too weak to overcome it still makes the "
                            f"joint creep, by at most {creep} each second. Nothing to do unless the joint must "
                            "hold for minutes.",
                            "Joint",
                            ((joint.name, ""),),
                        ),
                    )
                )
        if any(dof.lower is not None or dof.upper is not None for dof in dofs):
            report.append(
                Approximation(
                    f"joint '{joint.name}': limits as the engine's one-sided velocity rows (ENG-013, ruling 43): the "
                    "crossing step lands on the bound, zero restitution, no penetration",
                    Plain(
                        "driven to the end of travel, a joint stops dead, with no bounce and no give. Nothing to do "
                        "as long as the machine stays off those ends.",
                        "Joint",
                        ((joint.name, ""),),
                        always=True,
                    ),
                )
            )
    drivable = [transmission.shaft_joint for transmission in model.transmissions] + list(model.signals.drive_joints)
    free_play = _joints_with_backlash(model)
    for name in dict.fromkeys(drivable):
        plain = Plain(
            "a motor or brake holds a joint as a spring with a damper would. Nothing to do: where one rang in this "
            "run, a line above says how.",
            _drive_kind(model, name),
            ((name, ""),),
            always=True,
        )
        if scheme.tier and name in free_play:
            detail = (
                f"joint drive on '{name}': the engine's additive spring-damper through the joint's backlash, its "
                "flanks unilateral rows on the second-order tier (ENG-015, ENG-055), first order and L-stable as on "
                "backward Euler; x = omega h from the engine's per-step scheme decay pi x on a flank (ruling 44): "
                "amplitude kept per period (1 + x^2)^(-pi / atan x), frequency ratio atan(x) / x, unresolved above "
                f"x = 0.2 (h = {h:.6g} s; K is the controller's, so x is known only at run time; ruling 45)"
            )
            report.append(Approximation(detail, plain))
            continue
        if scheme.tier:
            detail = (
                f"joint drive on '{name}': the engine's additive implicit spring-damper, a smooth force on the "
                "second-order tier (PHY-034, ruling 42); x = omega h from the engine's per-step scheme decay pi x on "
                "the driven DOF (ruling 44): amplitude kept per period and frequency ratio from the tier's "
                f"amplification matrix, unresolved below {TIER_RESOLUTION} in either (h = {h:.6g} s; K is the "
                "controller's, so x is known only at run time; ADR 0017, PHY-039)"
            )
            report.append(Approximation(detail, plain))
            continue
        detail = (
            f"joint drive on '{name}': the engine's additive implicit spring-damper (backward Euler, no stability "
            "limit, PHY-034, ruling 42); x = omega h from the engine's per-step scheme decay pi x on the driven DOF "
            "(ruling 44: total stiffness over effective inertia, a compliant transmission's lower root): amplitude "
            "kept per period (1 + x^2)^(-pi / atan x), frequency ratio atan(x) / x, unresolved above x = 0.2 "
            f"(h = {h:.6g} s; K is the controller's, so x is known only at run time; ruling 45)"
        )
        report.append(Approximation(detail, plain))
    report += _backlash_lines(model, set(drivable), scheme)
    joint_names = {body.name: body.joint.name for body in model.bodies if body.joint is not None}
    members = [_member(member, index, joint_names, h, report, scheme, substeps) for member in model.lumped_members]
    ropes = [_rope(rope, index, model, h, report, scheme, substeps) for rope in model.ropes]
    transmissions = [_transmission(item, model, joints, h, report, scheme, substeps) for item in model.transmissions]
    contact = _contact(model, index, report, h, scheme)
    payload_entries: list[dict[str, int]] = []
    for payload, carrier in sorted((payloads or {}).items()):
        if payload not in index or carrier not in index or payload == carrier:
            raise UnmappableElementError(f"payload '{payload}'", f"carrier '{carrier}' is not another body")
        body = model.bodies[index[payload]]
        if body.joint is None or body.joint.type != "free" or body.parent != WORLD:
            raise UnmappableElementError(f"payload '{payload}'", "not a free body under world")
        payload_entries.append({"body": index[payload], "carrier": index[carrier]})
        sag = _gravity(model) / (2 * math.pi * WELD_FREQUENCY) ** 2
        report.append(
            Approximation(
                f"payload '{payload}': weld as an implicit 6-DOF spring-damper critically damped at "
                f"{WELD_FREQUENCY:.0f} Hz (ruling 23), static sag g / w^2 = {sag:.3g} m",
                Plain(
                    "a very stiff spring holds the payload to the machine, lower by the length in brackets than a "
                    "bolt would. Nothing to do.",
                    "Payload",
                    ((payload, length_text(sag)),),
                    always=True,
                ),
            )
        )
    welded = {entry["body"] for entry in payload_entries}
    rope_payloads: list[int] = []
    for rope in model.ropes:
        if not rope.payload:
            continue
        body = model.bodies[index[rope.to_body]]
        if body.joint is None or body.joint.type != "free" or body.parent != WORLD:
            raise UnmappableElementError(
                f"rope '{rope.name}'", f"payload '{rope.to_body}' is not a free body under world"
            )
        if index[rope.to_body] in welded:
            raise UnmappableElementError(f"rope '{rope.name}'", f"payload '{rope.to_body}' is also welded to a carrier")
        if index[rope.to_body] not in rope_payloads:
            rope_payloads.append(index[rope.to_body])
    start_entries: list[dict[str, Any]] = []
    chosen = _shaft_starts(model, dict(starts or {}))
    for name in sorted(chosen):
        if name not in joints:
            raise StartStateError(f"joint '{name}': no such joint in the physics model")
        body = model.bodies[joints[name]]
        if body.joint is None or body.joint.type not in ("revolute", "prismatic"):
            kind = "?"
            if body.joint is not None:
                kind = body.joint.type
            raise StartStateError(f"joint '{name}': a {kind} joint takes no single start coordinate")
        start_entries.append({"body": joints[name], "value": float(chosen[name])})
    if len(model.constraints) > 0:
        _check_closed(model, chosen)
    run = model.run
    document: dict[str, Any] = {
        "format": FORMAT,
        "elements": list(element_kinds(model)),
        "gravity": _floats(model.gravity),
        "config": {
            "iteration_cap": int(run.iteration_cap),
            "velocity_tolerance": min(float(run.velocity_tolerance_linear), float(run.velocity_tolerance_angular)),
            "projection_iterations": int(run.projection_iterations),
            "drift_threshold_m": float(run.drift_threshold_linear),
            "drift_threshold_rad": float(run.drift_threshold_angular),
            "unit_tolerance": float(run.unit_quaternion_tolerance),
            "symmetry_tolerance": float(run.symmetry_tolerance),
        },
        "bodies": bodies,
        "neutral_bodies": len(model.bodies),
        "constraints": constraints,
        "members": members,
        "ropes": ropes,
        "transmissions": transmissions,
        "contact": contact,
        "payloads": payload_entries,
        "rope_payloads": sorted(rope_payloads),
        "starts": start_entries,
    }
    if model.air_density is not None:
        document["air_density"] = float(model.air_density)
        document["wind"] = _floats(model.wind)
        report += _drag_lines(model)
    if substeps > 1:
        document["substeps"] = substeps
    if static_start:
        document["static_start"] = True
    if scheme.tier and rho_inf is not None:
        document["integrator"] = GENERALIZED_ALPHA
        document["rho_inf"] = float(rho_inf)
    if evaluation_start > 0.0:
        document["carried_evaluation_start"] = float(evaluation_start)
        document["rope_snap_evaluation_start"] = float(evaluation_start)
    for kind in document["elements"]:
        if kind not in SUPPORTED_ELEMENTS:
            raise UnmappableElementError(kind, "not mapped by the native adapter (PHY-019)")
    return Translation(document, tuple(report))
