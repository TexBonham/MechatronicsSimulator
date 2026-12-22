"""Beam theory on recorded member end-loads (member frame, round 5 rulings 24 and 25) and the deflection from the
recorded node poses (ruling 28), shared by the checks."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from mechsim.integrity.plugin import (
    BodyPoses,
    CarriedLoad,
    FloatArray,
    IntegrityError,
    MemberInputs,
    SectionProperties,
    Wrenches,
)

END_TOLERANCE = 1e-9

# First-mode eigenvalue lambda (f = lambda^2 / (2 pi L^2) sqrt(E I / (rho A))) and effective length factor K
# (P_cr = pi^2 E I / (K L)^2) by (start, end) condition; roller counts as pinned for bending.
_LAMBDA = {
    ("clamped", "free"): 1.8751040687119611,
    ("free", "clamped"): 1.8751040687119611,
    ("pinned", "pinned"): math.pi,
    ("clamped", "clamped"): 4.730040744862704,
    ("clamped", "pinned"): 3.926602312047919,
    ("pinned", "clamped"): 3.926602312047919,
}
_K = {
    ("clamped", "free"): 2.0,
    ("free", "clamped"): 2.0,
    ("pinned", "pinned"): 1.0,
    ("clamped", "clamped"): 0.5,
    ("clamped", "pinned"): math.pi / 4.493409457909064,
    ("pinned", "clamped"): math.pi / 4.493409457909064,
}


# ===== Stress from end loads ================================================
def axial(loads: Wrenches) -> FloatArray:
    """Internal axial force (rows, 2) at the start and end, tension positive."""
    return np.stack((-loads.start_force[:, 0], loads.end_force[:, 0]), axis=1)


def normal_stress(loads: Wrenches, section: SectionProperties) -> FloatArray:
    """Peak normal stress (rows, 2) at each end: |N| / A + |M_y| c_z / I_y + |M_z| c_y / I_z (ruling 25)."""
    columns = []
    for force, moment in ((loads.start_force, loads.start_moment), (loads.end_force, loads.end_moment)):
        value = np.abs(force[:, 0]) / section.area
        value = value + np.abs(moment[:, 1]) * section.c_z / section.i_y
        value = value + np.abs(moment[:, 2]) * section.c_y / section.i_z
        columns.append(value)
    return np.stack(columns, axis=1)


def shear_stress(loads: Wrenches, section: SectionProperties) -> FloatArray:
    """Average transverse shear stress (rows, 2) at each end: sqrt(V_y^2 + V_z^2) / A."""
    columns = []
    for force in (loads.start_force, loads.end_force):
        columns.append(np.hypot(force[:, 1], force[:, 2]) / section.area)
    return np.stack(columns, axis=1)


def fibre_histories(loads: Wrenches, section: SectionProperties) -> list[FloatArray]:
    """Signed normal stress at the four section corners of each end, N / A +- M_y c_z / I_y +- M_z c_y / I_z: the
    eight histories a cycle count runs on."""
    out: list[FloatArray] = []
    ends = ((-loads.start_force[:, 0], loads.start_moment), (loads.end_force[:, 0], loads.end_moment))
    for normal, moment in ends:
        for sign_y in (1.0, -1.0):
            for sign_z in (1.0, -1.0):
                value = normal / section.area
                value = value + sign_y * moment[:, 1] * section.c_z / section.i_y
                value = value + sign_z * moment[:, 2] * section.c_y / section.i_z
                out.append(value)
    return out


# ===== End conditions and frequency =========================================
def end_conditions(member: MemberInputs) -> tuple[str, str]:
    """(start, end) condition: the support at 0 and at L (roller as pinned), `free` without one; an interior support
    is an error for the closed forms that need end conditions."""
    length = member.section.length
    start = "free"
    end = "free"
    for at, condition in member.supports:
        kind = condition
        if kind == "roller":
            kind = "pinned"
        if abs(at) <= END_TOLERANCE * length:
            start = kind
        elif abs(at - length) <= END_TOLERANCE * length:
            end = kind
        else:
            raise IntegrityError(f"member {member.name!r}: support at {at} m is interior; no closed form")
    return start, end


def effective_length_factor(member: MemberInputs) -> float:
    conditions = end_conditions(member)
    if conditions not in _K:
        raise IntegrityError(f"member {member.name!r}: no effective length for ends {conditions}")
    return _K[conditions]


def first_frequency(member: MemberInputs) -> float:
    """First bending frequency (Hz) about the weaker axis from the section and the end conditions."""
    conditions = end_conditions(member)
    if conditions not in _LAMBDA:
        raise IntegrityError(f"member {member.name!r}: no natural frequency for ends {conditions}")
    section = member.section
    lam = _LAMBDA[conditions]
    stiffness = section.elastic_modulus * section.i_min() / (section.density * section.area)
    return lam * lam / (2.0 * math.pi * section.length**2) * math.sqrt(stiffness)


# ===== Quaternions and node deflection ======================================
def _rotate(q: FloatArray, v: FloatArray) -> FloatArray:
    """Rotate v (rows, 3) by unit quaternions q (rows, 4), w first."""
    w = q[:, :1]
    u = q[:, 1:]
    t = 2.0 * np.cross(u, v)
    result: FloatArray = v + w * t + np.cross(u, t)
    return result


def _multiply(a: FloatArray, b: FloatArray) -> FloatArray:
    aw, ax, ay, az = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    bw, bx, by, bz = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    return np.stack(
        (
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ),
        axis=1,
    )


def node_deflection(member: MemberInputs, bodies: BodyPoses) -> FloatArray:
    """Deflection (rows,) from the recorded node poses (round 5 ruling 28, INT-006): the largest perpendicular distance
    of the chain's node origins and its far end (the last node's origin plus l / 2 along its x) from the member's
    reference line. A clamped root's line is the root tangent: the parent's recorded pose times the member placement,
    through the root point along its x (for a cantilever the chord through both ends is not the undeformed axis; a
    clamped-clamped member's far end lies on that line too). A pinned root's line is the chord from the pin (node 0)
    to the far end. Frame-free: a distance, so the member frame of ruling 24 needs no rotation."""
    chain = member.nodes
    if chain is None:
        raise IntegrityError(f"member {member.name!r}: built rigid, no node poses; deflection not evaluated")
    total = bodies.positions.shape[1]
    if chain.first_body + chain.count > total:
        raise IntegrityError(
            f"member {member.name!r}: nodes {chain.first_body} + {chain.count} outside the {total} recorded bodies"
        )
    rows = bodies.positions.shape[0]
    nodes = bodies.positions[:, chain.first_body : chain.first_body + chain.count, :]
    last = bodies.orientations[:, chain.first_body + chain.count - 1, :]
    reach = np.tile(np.asarray([0.5 * chain.segment_length, 0.0, 0.0], dtype=np.float64), (rows, 1))
    tip = nodes[:, -1, :] + _rotate(last, reach)
    unit_x = np.tile(np.asarray([1.0, 0.0, 0.0], dtype=np.float64), (rows, 1))
    if chain.root == "pinned":
        origin = nodes[:, 0, :]
        chord = tip - origin
        length = np.linalg.norm(chord, axis=1)
        if np.any(length <= 0.0):
            raise IntegrityError(f"member {member.name!r}: its end nodes coincide; no chord")
        direction = chord / length[:, None]
    else:
        parent_position = np.zeros((rows, 3), dtype=np.float64)
        parent_orientation = np.tile(np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (rows, 1))
        if chain.parent_body is not None:
            parent_position = bodies.positions[:, chain.parent_body, :]
            parent_orientation = bodies.orientations[:, chain.parent_body, :]
        placement = np.tile(np.asarray(chain.position, dtype=np.float64), (rows, 1))
        turn = np.tile(np.asarray(chain.orientation, dtype=np.float64), (rows, 1))
        origin = parent_position + _rotate(parent_orientation, placement)
        direction = _rotate(_multiply(parent_orientation, turn), unit_x)
    points = np.concatenate((nodes, tip[:, None, :]), axis=1) - origin[:, None, :]
    along = np.einsum("rkj,rj->rk", points, direction)
    off = points - along[:, :, None] * direction[:, None, :]
    result: FloatArray = np.max(np.linalg.norm(off, axis=2), axis=1)
    return result


def _conjugate(q: FloatArray) -> FloatArray:
    result: FloatArray = q * np.asarray([1.0, -1.0, -1.0, -1.0], dtype=np.float64)
    return result


def _bending_angle(previous: FloatArray, current: FloatArray) -> FloatArray:
    """Rotation (rows,) of `current` relative to `previous` about their common z (the chain's bending axis): the
    relative quaternion r = conj(previous) current taken in its w >= 0 half, 2 atan2(r_z, r_w)."""
    relative = _multiply(_conjugate(previous), current)
    sign = np.where(relative[:, 0] < 0.0, -1.0, 1.0)
    # Not numpy's arctan2: its AVX-512 loop rounds unlike the C library's, so the angle would follow the CPU (INV-023).
    halves = map(math.atan2, (sign * relative[:, 3]).tolist(), (sign * relative[:, 0]).tolist())
    result: FloatArray = 2.0 * np.array(list(halves), dtype=np.float64)
    return result


# ===== Node moments =========================================================
def node_moments(
    member: MemberInputs, bodies: BodyPoses, offsets: FloatArray | None = None
) -> tuple[FloatArray, FloatArray]:
    """Bending moment about member z at every node spring from the recorded node poses (INT-005, INT-023): k times the
    rotation of each node body relative to the one before it (the root frame, the parent's pose times the member
    placement, before a clamped root's node 0; a pinned root's node 0 is the spring-free pin segment), k = E I / l the
    chain's node stiffness. `offsets` (rows, N), rad: each spring's permanent rest offset in effect at the row (the
    tier 2 yield, INT-028, ruling 35); the spring carries k times its elastic rotation, the total minus the offset,
    k the member's `spring_stiffness` in effect at the row where it is set (the tier 2 buckling collapse, INT-029).
    Returns the moments (rows, N) in the spring's sense and the springs' positions along the member (N,),
    x_j = (j + 1/2) l."""
    chain = member.nodes
    if chain is None:
        raise IntegrityError(f"member {member.name!r}: built rigid, no node poses; no node moments")
    total = bodies.orientations.shape[1]
    if chain.first_body + chain.count > total:
        raise IntegrityError(
            f"member {member.name!r}: nodes {chain.first_body} + {chain.count} outside the {total} recorded bodies"
        )
    rows = bodies.orientations.shape[0]
    nodes = bodies.orientations[:, chain.first_body : chain.first_body + chain.count, :]
    columns: list[FloatArray] = []
    if chain.root == "pinned":
        previous = nodes[:, 0, :]
        first = 1
    else:
        parent = np.tile(np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (rows, 1))
        if chain.parent_body is not None:
            parent = bodies.orientations[:, chain.parent_body, :]
        turn = np.tile(np.asarray(chain.orientation, dtype=np.float64), (rows, 1))
        previous = _multiply(parent, turn)
        first = 0
    for k in range(first, chain.count):
        columns.append(_bending_angle(previous, nodes[:, k, :]))
        previous = nodes[:, k, :]
    springs = len(columns)
    where = (np.arange(springs, dtype=np.float64) + 0.5) * chain.segment_length
    if springs == 0:
        return np.zeros((rows, 0), dtype=np.float64), where
    rotation = np.stack(columns, axis=1)
    if offsets is not None:
        if offsets.shape != rotation.shape:
            raise IntegrityError(
                f"member {member.name!r}: spring offsets {offsets.shape} against {rotation.shape} spring rotations"
            )
        rotation = rotation - offsets
    stiffness = np.full(rotation.shape, float(chain.stiffness), dtype=np.float64)
    if member.spring_stiffness is not None:
        if member.spring_stiffness.shape != rotation.shape:
            raise IntegrityError(
                f"member {member.name!r}: spring stiffness {member.spring_stiffness.shape} against {rotation.shape} "
                "spring rotations"
            )
        changed = ~np.isnan(member.spring_stiffness)
        stiffness[changed] = member.spring_stiffness[changed]
    result: FloatArray = stiffness * rotation
    return result, where


# ===== Moment under a carried load (rulings 71, 75) =====================
#
# Samples. The moment about member z is known at N + 2 points x_0 .. x_{N+1}: the start x_0 = 0 and the end
# x_{N+1} = L from the recorded end wrenches, M(0) = -M_z0 and M(L) = M_z1, and every node spring x_{j+1} =
# (j + 1/2) l from its relative rotation (spring sense, `node_moments`). These are the engine's lever nodes
# (`core/engine/.../member_loads.hpp`, lever rule; `load_nodes`): node 0 is a clamped root's parent or a pinned root's
# pin segment at x = 0, node i >= 1 at a spring is the node body that starts there (the body to the spring's right),
# node N + 1 the last body's tip. A carried joint at s in [x_k, x_{k+1}] (k the largest with x_k <= s, at most N)
# puts w_k F at x_k and w_{k+1} F at x_{k+1}, w_k = (x_{k+1} - s) / l_k, w_k + w_{k+1} = 1 (the lever rule), and its
# couple by the station share (brief M4-E16, the engine's "The couple's share"): with the stations X_0 = 0,
# X_m = (x_m + x_{m+1}) / 2 = m l (the segments' midpoints, the edges of the springs' tributaries) and X_N = L, and c
# the largest with X_c <= s (at most N - 1), v_c C on station c's body and (1 - v_c) C on station c + 1's,
# v_c = (X_{c+1} - s) / (X_{c+1} - X_c); station m's body is load node m's (F = F . y, C = M_p . z about the foot
# point, ENG-052).
#
# Which samples are clean (equal the moment of a force F and a couple C at s). A sample at x_i is the moment at the
# cut x_i, from the loads on one side. The force: its two shares are statically equivalent to F at s, and every sample
# is a load node, never inside (x_k, x_{k+1}), so every sample sees the point force's moment exactly (a share at the
# cut has no arm). The couple: station m's body (node m's) lies right of the cut x_i exactly when m >= i. The cut at
# x_i <= x_c has both shares on its right, like C at s >= X_c > x_c; the cut at x_i >= x_{c+2} has both on its left,
# like C at s <= X_{c+1} < x_{c+2}; the cut at x_{c+1}, the hinge whose tributary [X_c, X_{c+1}] holds s, has v_c C on
# its left where the point couple puts all of C (s < x_{c+1}) or none (s > x_{c+1}): off by (1/2 - abs(s - x_{c+1}) /
# l) C, zero at the stations, C / 2 at the hinge itself. So every sample but o = c + 1 is clean. In terms of k: o =
# k + 1 when s lies in the upper half [X_k, x_{k+1}) of its segment (the E7 rule's off sample, so nothing moves there),
# o = k in its lower half [x_k, X_k) (k >= 1; X_N = L, so o = N for k = N). A couple at or below the floor counts as
# none: o = k + 1, every sample clean for the force, the E7 choice. The end samples are the support reactions: clean at
# a pinned or roller end (the shares at x = 0 or L go straight into the support), a free tip (zero) and a clamped far
# end (the chain's own statics, its clamp moment within the chain's row; station N is the last segment, on the
# member); a clamped root's x = 0 is the member's side of the clamp and misses what the engine leaves on the parent
# (node 0 and station 0 are the parent): the force's share w_0 F when k = 0 and the couple's v_0 C when c = 0, so it is
# clean only when o >= 2.
#
# The rule. Where no other load acts, the moment is linear each side of s with a jump C at s. Line A through the clean
# samples o - 2 and o - 1, evaluated at s, is the moment just left of the load, A(s) = M(s-); line B through the clean
# samples o + 1 and o + 2 gives B(s) = M(s+); M(s+) - M(s-) = -C in the spring sense (a weight P offset by +e along
# the member gives C = -P e and a step +P e, brief M3-I5c's closure test). The peak under the load is the larger
# magnitude of the two: exact for a force and a couple, no bound, nothing needed but s and whether C is above the
# floor. Against the continuum: on a statically determinate span (pinned-roller, cantilever) the clean samples are the
# continuum's moments at those points by statics, so the reads are its M(s-) and M(s+) exactly, lumping error zero; on
# an indeterminate one (a clamped end) they are the chain's own moments exactly, whose redundants carry the chain's
# second-order lumping error (its springs are the tributary averages of the couple's moment and the point values of
# the force's, ENG-052). Fewer than two samples on a side:
#   left, o = 1 (k = 0, or a couple in [x_1, X_1)): a pinned root's start line (value M(0) = 0, slope the pin's
#     reaction F_y0; the pin's reactions are the continuum's whatever the share), clean; a clamped root's stub (o = 1:
#     sample 0 misses the parent's share) has no clean left line (bounded below);
#   right, o + 2 > N + 1: the end's line (value M(L) = M_z1, slope -F_y1), clean at every end condition (above).
# s is the carried body's origin projected on the member axis of the root frame (the parent's pose times the member
# placement, `_root_frame`) at the step's start, the state the engine placed the pair at: the previous row's poses
# and the reaction recorded by the previous row (the engine applies the reaction of the step before; the first row,
# and the first row of an evaluation window, use their own). Tier 1 does the same with the carried bodies and joints
# its limits table lists (`core/integrity`, `carried_reads`).
#
# Clusters. Loads whose off samples lie within two of each other share samples (a load's line B would reach the next
# load's off sample or past it) and are read together. Taken in order of s, a load starts a new cluster when every load
# from it on has o at least 3 above the largest o of the cluster so far: for forces o = k + 1 rises with s and this is
# the E7 grouping by k, but a couple in the lower half of a segment has o = k, one below a force before it in the same
# segment, hence the look at the rest. A cluster with off samples o_min .. o_max reads line A through o_min - 2,
# o_min - 1 at its first s_1 and line B through o_max + 1, o_max + 2 at its last s_m: every load's o is in between,
# x_{o_min - 1} <= x_{o_1 - 1} <= s_1 and x_{o_max + 1} >= x_{o_m + 1} > s_m (x_{c + 2} > X_{c + 1} >= s, x_c < X_c <= s
# for a couple, x_k <= s < x_{k + 2} for a force), and the next cluster's o_min - 2 is at least this one's o_max + 1, so
# neighbouring clusters' lines are clean and lie between them. Two forces without couples are exact: between them the
# moment is linear (no load between), the chord from A(s_1) to B(s_2), so the peak over the cluster is the larger of the
# two magnitudes, whatever their signs or whether they share a segment. Not resolved, a bound U added to the row
# (conservative, with a line): a couple in a cluster of two or more, three or more loads, and a clamped root's stub.
# With a = x_{o_min - 1} and b = x_{o_max + 1} (L when beyond the end), the nearest clean samples bracketing the cluster
# (a = x_{k_1}, b = x_{k_m + 2} for forces), the true moment on [a, b] is the chord between M(a) and M(b), at most the
# read of the two samples, plus each load's moment on a simply supported span [a, b]: abs(F_i) u (b - a - u) / (b - a)
# <= abs(F_i) (b - a) / 4 for a force and at most abs(C_i) for a couple; so U = sum abs(F_i) (b - a) / 4 + sum abs(C_i).
# In the stub (o = 1 on a clamped root, a = 0) the sample at a misses what the parent keeps: the couple's v_0 C <=
# abs(C) (c = 0) and, for k = 0, the force's w_0 F at x = 0 with w_0 s <= l / 8 for s in [0, l / 2]; abs(F) l / 8 +
# abs(C) is added for each load there. A couple below 1e-9 abs(F) L counts as none for the two-force rule and the choice
# of o (rounding of a joint on the member axis; o = k + 1 leaves it off by at most half of it). F and C are rebuilt from
# the recorded reaction like s.
#
# Own weight within the loaded span: the member's weight w per length makes the moment between the samples a parabola,
# not a line, so the extrapolated lines miss its curvature: a secant of a parabola extended by d beyond its chord of
# length l departs from it by (w / 2) d (d + l). For a force (o = k + 1) A reaches s from x_k (at most l) and B from
# x_{k+2} (at most 2 l): up to w l^2 for A and 3 w l^2 for B; for a couple's lines (o = c + 1) both reach s from at
# most 3 l / 2 (x_{c} and x_{c+2} against s in [X_c, X_{c+1}]): up to 15 w l^2 / 8 < 3 w l^2, so 3 w l^2 stays the
# bound of record. The line lies on the outside of the curvature: above a sagging moment (an
# over-read, conservative) and, in a hogging region (a clamped end's), below it by the same at most 3 w l^2. The reads
# stay the rule's values (exact without own weight); the peak a check takes is the largest magnitude over the ends,
# every spring and the reads (`member_normal_stress`, tier 1 the same), so it is never below a plain sample (brief
# M3-I5c). A hogging under-read can then matter only where the moment at s exceeds every sample in magnitude, which
# needs a hogging extremum strictly between samples: under own weight (M'' = -w, concave) and downward forces
# (concave kinks) the hogging peak lies at an end, a clean sample; only a carried couple's jump can put it at s, and
# there the read is low by at most 3 w l^2. A member carrying nothing has no candidate and stays unchanged to the
# last bit. Never silently low (ruling 79): wherever a carried couple is applied at a foot point inside the stretch
# where the member's own weight moment hogs (`hogging_intervals`), the run carries one line per member with the bound
# 3 w l^2 (w = rho A abs(g), the full weight per length, conservative) in N m and as a fraction of the largest read in
# those rows; the bound is static, node inertia adds while the member rings. A curvature term from three clean samples
# a side would remove the under-read (milestone 4).

COUPLE_FLOOR = 1e-9

# Where a uniform own weight's moment hogs (has the sign of a clamp's), as fractions of L, by (start, end) condition
# (ruling 79). Clamped-clamped: M = w (6 L x - 6 x^2 - L^2) / 12, zero at x / L = (3 -+ sqrt(3)) / 6. Clamped root,
# pinned end: the pin's reaction 3 w L / 8 gives M = (3 w L / 8) (L - x) - w (L - x)^2 / 2, zero at x = L / 4. A
# cantilever hogs everywhere, a pinned span nowhere; any other support layout is taken to hog everywhere.
_HOG = (3.0 - math.sqrt(3.0)) / 6.0
_HOGGING: dict[tuple[str, str], tuple[tuple[float, float], ...]] = {
    ("pinned", "pinned"): (),
    ("clamped", "clamped"): ((0.0, _HOG), (1.0 - _HOG, 1.0)),
    ("clamped", "pinned"): ((0.0, 0.25),),
    ("pinned", "clamped"): ((0.75, 1.0),),
    ("clamped", "free"): ((0.0, 1.0),),
    ("free", "clamped"): ((0.0, 1.0),),
}
HOGGING_FACTOR = 3.0


def hogging_intervals(member: MemberInputs) -> tuple[tuple[float, float], ...]:
    """The stretches of the member (m) where its own weight's moment hogs (table above; ruling 79)."""
    length = member.section.length
    whole = ((0.0, length),)
    try:
        conditions = end_conditions(member)
    except IntegrityError:
        return whole
    if conditions not in _HOGGING:
        return whole
    return tuple((lo * length, hi * length) for lo, hi in _HOGGING[conditions])


def own_weight_bound(member: MemberInputs, gravity: float) -> float:
    """3 w l^2 (N m), w = rho A abs(g): the most the rule's line B can read low under own weight (header above)."""
    chain = member.nodes
    if chain is None:
        return 0.0
    weight = member.section.density * member.section.area * abs(gravity)
    return HOGGING_FACTOR * weight * chain.segment_length**2


def hogging_rows(member: MemberInputs, bodies: BodyPoses) -> FloatArray:
    """(rows,) True where a carried couple (above the couple floor) is applied at a foot point inside a hogging
    stretch: the rows where the rule's read can be low by up to `own_weight_bound` (ruling 79)."""
    rows = bodies.positions.shape[0]
    out = np.zeros(rows, dtype=bool)
    stretches = hogging_intervals(member)
    if len(member.carried) == 0 or len(stretches) == 0:
        return out
    s, force, couple = carried_at(member, bodies)
    coupled = np.abs(couple) > COUPLE_FLOOR * np.abs(force) * member.section.length
    inside = np.zeros(s.shape, dtype=bool)
    for lo, hi in stretches:
        inside = inside | ((s >= lo) & (s <= hi))
    out[:] = np.any(coupled & inside, axis=1)
    return out


@dataclass(frozen=True)
class CarriedReads:
    """The rule's reads per row: `values` (rows, 2 n) the moments just left of each cluster's first load and just right
    of its last (spring sense), `positions` (rows, 2 n) where (m), `found` (rows, 2 n) which entries are reads, `bound`
    (rows,) N m the largest U of a cluster the rule does not resolve (0 elsewhere), `causes` the kinds of those."""

    values: FloatArray
    positions: FloatArray
    found: FloatArray
    bound: FloatArray
    causes: tuple[str, ...]


STUB = (
    "a carried load by a clamped root, a force in its half-segment stub or a couple within its first segment length "
    "(no clean sample left of it)"
)
CROWDED = "three or more carried loads within two segments of each other"
COUPLED = "a carried couple among several loads within two segments of each other"


def _root_frame(member: MemberInputs, bodies: BodyPoses) -> tuple[FloatArray, FloatArray, FloatArray, FloatArray]:
    chain = member.nodes
    assert chain is not None
    rows = bodies.positions.shape[0]
    parent_position = np.zeros((rows, 3), dtype=np.float64)
    parent_orientation = np.tile(np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (rows, 1))
    if chain.parent_body is not None:
        parent_position = bodies.positions[:, chain.parent_body, :]
        parent_orientation = bodies.orientations[:, chain.parent_body, :]
    placement = np.tile(np.asarray(chain.position, dtype=np.float64), (rows, 1))
    turn = _multiply(parent_orientation, np.tile(np.asarray(chain.orientation, dtype=np.float64), (rows, 1)))
    axes = []
    for axis in np.eye(3):
        axes.append(_rotate(turn, np.tile(axis, (rows, 1))))
    return parent_position + _rotate(parent_orientation, placement), axes[0], axes[1], axes[2]


def carried_couples(member: MemberInputs, bodies: BodyPoses, item: CarriedLoad) -> tuple[FloatArray, ...]:
    """(s, F . y, C) per row of one carried joint from that row's poses and recorded reaction (header above)."""
    origin, x, y, z = _root_frame(member, bodies)
    child = bodies.positions[:, item.body, :]
    s = np.einsum("rj,rj->r", child - origin, x)
    foot = origin + s[:, None] * x
    moment = item.moment + np.cross(child - foot, item.force)
    return s, np.einsum("rj,rj->r", item.force, y), np.einsum("rj,rj->r", moment, z)


def carried_at(member: MemberInputs, bodies: BodyPoses) -> tuple[FloatArray, FloatArray, FloatArray]:
    """(s, F . y, C) (rows, n) of each carried joint as the engine applied it in each row's step: from the previous
    row's poses and reaction, the first row from its own (header above)."""
    rows = bodies.positions.shape[0]
    count = len(member.carried)
    s = np.zeros((rows, count), dtype=np.float64)
    force = np.zeros((rows, count), dtype=np.float64)
    couple = np.zeros((rows, count), dtype=np.float64)
    source = np.maximum(np.arange(rows) - 1, 0)
    for column, item in enumerate(member.carried):
        at, f, c = carried_couples(member, bodies, item)
        s[:, column] = at[source]
        force[:, column] = f[source]
        couple[:, column] = c[source]
    return s, force, couple


def _line(x: FloatArray, m: FloatArray, first: int) -> tuple[float, float, float]:
    return float(x[first + 1]), float(m[first + 1]), float((m[first + 1] - m[first]) / (x[first + 1] - x[first]))


def _at(line: tuple[float, float, float], s: float) -> float:
    return line[1] + line[2] * (s - line[0])


def _off_sample(x: FloatArray, at: float, k: int, force: float, couple: float) -> int:
    """o of the header: c + 1, the sample the couple's station share leaves off (c the engine's station interval:
    stations x_0, the midpoints of x_m and x_{m+1}, x_{N+1}); k + 1 without a couple above the floor."""
    last = x.size - 1
    length = float(x[last])
    if not abs(couple) > COUPLE_FLOOR * abs(force) * length:
        return k + 1
    c = 0
    while c + 2 < last and _station(x, c + 1) <= at:
        c += 1
    return c + 1


def _station(x: FloatArray, m: int) -> float:
    last = x.size - 1
    if m == 0:
        return float(x[0])
    if m + 1 == last:
        return float(x[last])
    return 0.5 * (float(x[m]) + float(x[m + 1]))


def row_reads(
    x: FloatArray,
    m: FloatArray,
    start_slope: float,
    end_slope: float,
    pinned_root: bool,
    segment: float,
    loads: list[tuple[float, float, float]],
) -> tuple[list[tuple[float, float]], float, set[str]]:
    """One row of the rule (header above): samples `x`, `m` (N + 2), the start line's slope F_y0 and the end line's
    -F_y1, and the carried loads (s, F, C). Returns the reads (moment, position), the bound U (N m) and its causes."""
    last = x.size - 1
    length = float(x[last])
    placed: list[tuple[float, int, float, float]] = []
    for s, f, c in loads:
        at = min(max(s, 0.0), length)
        k = 0
        while k + 1 < last and x[k + 1] <= at:
            k += 1
        placed.append((at, _off_sample(x, at, k, f, c), f, c))
    placed.sort(key=lambda item: item[0])
    rest = [0] * len(placed)
    lowest = last + 3
    for index in range(len(placed) - 1, -1, -1):
        lowest = min(lowest, placed[index][1])
        rest[index] = lowest
    clusters: list[list[tuple[float, int, float, float]]] = []
    for index, item in enumerate(placed):
        if len(clusters) > 0 and rest[index] < max(o for _, o, _, _ in clusters[-1]) + 3:
            clusters[-1].append(item)
        else:
            clusters.append([item])
    reads: list[tuple[float, float]] = []
    bound = 0.0
    causes: set[str] = set()
    for cluster in clusters:
        first, final = cluster[0], cluster[-1]
        low = min(o for _, o, _, _ in cluster)
        high = max(o for _, o, _, _ in cluster)
        left: tuple[float, float, float] | None = None
        if low >= 2:
            left = _line(x, m, low - 2)
        elif pinned_root:
            left = (0.0, float(m[0]), start_slope)
        right = (length, float(m[last]), end_slope)
        if high + 2 <= last:
            right = _line(x, m, high + 1)
        if left is not None:
            reads.append((_at(left, first[0]), first[0]))
        reads.append((_at(right, final[0]), final[0]))
        coupled = any(abs(c) > COUPLE_FLOOR * abs(f) * length for _, _, f, c in cluster)
        if left is not None and (len(cluster) == 1 or (len(cluster) == 2 and not coupled)):
            continue
        a = float(x[low - 1])
        b = float(x[min(high + 1, last)])
        value = sum(abs(f) for _, _, f, _ in cluster) * (b - a) / 4.0 + sum(abs(c) for _, _, _, c in cluster)
        if left is None:
            value = value + sum(abs(f) * segment / 8.0 + abs(c) for _, o, f, c in cluster if o == 1)
            causes.add(STUB)
        elif len(cluster) > 2:
            causes.add(CROWDED)
        else:
            causes.add(COUPLED)
        bound = max(bound, value)
    return reads, bound, causes


def carried_reads(
    member: MemberInputs, loads: Wrenches, moments: FloatArray, bodies: BodyPoses, factor: float = 1.0
) -> CarriedReads:
    """The rule over every row (header above): `loads` and `moments` (rows, N) already at the design load (`factor`),
    the carried loads from `carried_at` scaled by it for the bound."""
    chain = member.nodes
    if chain is None:
        raise IntegrityError(f"member {member.name!r}: built rigid, no node poses; no carried moments")
    rows, springs = moments.shape
    count = len(member.carried)
    values = np.zeros((rows, 2 * count), dtype=np.float64)
    positions = np.zeros((rows, 2 * count), dtype=np.float64)
    found = np.zeros((rows, 2 * count), dtype=bool)
    bound = np.zeros(rows, dtype=np.float64)
    causes: set[str] = set()
    if count == 0 or rows == 0:
        return CarriedReads(values, positions, found, bound, ())
    length = member.section.length
    x = np.concatenate(
        (np.zeros(1), (np.arange(springs, dtype=np.float64) + 0.5) * chain.segment_length, np.full(1, length))
    )
    m = np.concatenate((-loads.start_moment[:, 2:3], moments, loads.end_moment[:, 2:3]), axis=1)
    s, force, couple = carried_at(member, bodies)
    pinned = chain.root == "pinned"
    for row in range(rows):
        items = [
            (float(s[row, j]), factor * float(force[row, j]), factor * float(couple[row, j])) for j in range(count)
        ]
        start, end = float(loads.start_force[row, 1]), float(-loads.end_force[row, 1])
        reads, value, kinds = row_reads(x, m[row], start, end, pinned, chain.segment_length, items)
        bound[row] = value
        causes.update(kinds)
        for column, (value, position) in enumerate(reads):
            values[row, column] = value
            positions[row, column] = position
            found[row, column] = True
    return CarriedReads(values, positions, found, bound, tuple(sorted(causes)))


# ===== Member stress and sections ===========================================
def member_normal_stress(
    loads: Wrenches,
    section: SectionProperties,
    member: MemberInputs,
    bodies: BodyPoses | None,
    factor: float = 1.0,
    offsets: FloatArray | None = None,
) -> FloatArray:
    """Normal stress (rows, 2 + N, + N + 1 on a carrying member) along the member (INT-005): the two ends by
    `normal_stress`, then each node spring with abs(N) the larger end value, abs(M_z) its spring moment
    (`node_moments`, elastic part under `offsets`) over I_z / c_y, and abs(M_y) the out-of-plane moment interpolated
    linearly between the end moments (the chain is rigid out of its bending plane, ruling 65) over I_y / c_z; on a
    member that carries a joint also the moments just left and right of its carried loads (`carried_reads`, rulings
    71, 75), 0 where a row has fewer reads. A member without node poses has its two ends only. `loads` are already
    scaled by `factor`; node moments scale with it (linear elasticity)."""
    ends = normal_stress(loads, section)
    if member.nodes is None or bodies is None:
        return ends
    moments, where = node_moments(member, bodies, offsets)
    moments = moments * factor
    axial = np.maximum(np.abs(loads.start_force[:, 0]), np.abs(loads.end_force[:, 0])) / section.area

    def interior(values: FloatArray, share: FloatArray) -> FloatArray:
        moment_y = loads.start_moment[:, 1:2] * (1.0 - share) - loads.end_moment[:, 1:2] * share
        stress: FloatArray = axial[:, None] + np.abs(moment_y) * section.c_z / section.i_y
        stress = stress + np.abs(values) * section.c_y / section.i_z
        return stress

    springs = interior(moments, np.broadcast_to(where / section.length, moments.shape))
    if not member.nodes.carries:
        return np.concatenate((ends, springs), axis=1)
    reads = carried_reads(member, loads, moments, bodies, factor)
    under = np.where(reads.found, interior(reads.values, reads.positions / section.length), 0.0)
    return np.concatenate((ends, springs, under), axis=1)


@dataclass(frozen=True)
class SectionHistory:
    """One section along a member (INT-008): `index` in the order of `member_normal_stress` (0 start, 1 end, 2 + j
    spring j, then the reads under a carried load), `position` (m; NaN for a read under a carried load, which moves
    with it), `corners` the signed normal stress at its four corners (eight end corners for a member without node
    poses), `present` (rows,) the rows that have a value (a read under a carried load exists only in the rows whose
    clusters give one)."""

    index: int
    position: float
    corners: list[FloatArray]
    present: FloatArray


def _corners(
    normal: FloatArray, moment_y: FloatArray, moment_z: FloatArray, section: SectionProperties
) -> list[FloatArray]:
    out: list[FloatArray] = []
    for sign_y in (1.0, -1.0):
        for sign_z in (1.0, -1.0):
            value = normal / section.area
            value = value + sign_y * moment_y * section.c_z / section.i_y
            value = value + sign_z * moment_z * section.c_y / section.i_z
            out.append(value)
    return out


def member_sections(
    loads: Wrenches,
    section: SectionProperties,
    member: MemberInputs,
    bodies: BodyPoses | None,
    factor: float = 1.0,
    offsets: FloatArray | None = None,
) -> list[SectionHistory]:
    """Every section of `member_normal_stress` with the signed normal stress at its four corners (INT-008, INT-011,
    rulings 72, 75): N / A +- M_y c_z / I_y +- M_z c_y / I_z with the section's signed moments (a spring's or a read's
    axial force the end value of the larger magnitude, the start's on a tie; M_y interpolated between the ends). A
    member without node poses (or no rows) has one section, index -1, the eight end-corner histories of
    `fibre_histories`.
    `loads` are already scaled by `factor`; node moments scale with it."""
    rows = loads.start_force.shape[0]
    if member.nodes is None or bodies is None or rows == 0:
        return [SectionHistory(-1, math.nan, fibre_histories(loads, section), np.ones(rows, dtype=bool))]
    everywhere = np.ones(rows, dtype=bool)
    start_normal = -loads.start_force[:, 0]
    end_normal = loads.end_force[:, 0]
    out = [
        SectionHistory(
            0, 0.0, _corners(start_normal, loads.start_moment[:, 1], loads.start_moment[:, 2], section), everywhere
        ),
        SectionHistory(
            1, section.length, _corners(end_normal, loads.end_moment[:, 1], loads.end_moment[:, 2], section), everywhere
        ),
    ]
    normal = np.where(np.abs(start_normal) >= np.abs(end_normal), start_normal, end_normal)
    moments, where = node_moments(member, bodies, offsets)
    moments = moments * factor

    def interior(moment_z: FloatArray, share: FloatArray) -> list[FloatArray]:
        moment_y = loads.start_moment[:, 1] * (1.0 - share) - loads.end_moment[:, 1] * share
        return _corners(normal, moment_y, moment_z, section)

    springs = moments.shape[1]
    for j in range(springs):
        share = np.full(rows, where[j] / section.length)
        out.append(SectionHistory(2 + j, float(where[j]), interior(moments[:, j], share), everywhere))
    if not member.nodes.carries:
        return out
    reads = carried_reads(member, loads, moments, bodies, factor)
    for column in range(reads.values.shape[1]):
        present = reads.found[:, column].astype(bool)
        share = reads.positions[:, column] / section.length
        out.append(SectionHistory(2 + springs + column, math.nan, interior(reads.values[:, column], share), present))
    return out


# ===== Peak and mount stress ================================================
def peak(values: FloatArray, times: FloatArray) -> tuple[float, float]:
    """Largest value of a (rows,) or (rows, k) array and the time of its row (the first on a tie); (0, t0) when
    empty."""
    if values.size == 0:
        if times.size == 0:
            return 0.0, 0.0
        return 0.0, float(times[0])
    flat = values.reshape(values.shape[0], -1).max(axis=1)
    index = int(np.argmax(flat))
    return float(flat[index]), float(times[index])


def mount_stress(force: FloatArray, moment: FloatArray, section: SectionProperties) -> FloatArray:
    """Conservative stress (rows,) in the held member's section at a mount from the joint's world-aligned reaction:
    |F| / A + |M| max(c_y, c_z) / min(I_y, I_z), every component treated as the worst axis."""
    fibre = max(section.c_y, section.c_z)
    result: FloatArray = np.linalg.norm(force, axis=1) / section.area + (
        np.linalg.norm(moment, axis=1) * fibre / section.i_min()
    )
    return result
