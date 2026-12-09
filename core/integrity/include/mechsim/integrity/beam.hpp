#pragma once

#include <optional>
#include <span>
#include <vector>

#include "mechsim/integrity/limits.hpp"
#include "mechsim/kernel/physics_types.hpp"

namespace mechsim::integrity {

// Beam theory on one tick's member end-loads, the formulas of mechsim/integrity/beam.py (ruling 25, ruling 28).

// Bending moment about member z at every node spring from the published node poses (INT-005, INT-023): k times the
// rotation of each node body relative to the one before it (before a clamped root's node 0 the root frame, the parent
// pose times the member placement; a pinned root's node 0 is the spring-free pin segment), in the spring's sense, root
// to tip, spring j at x = (j + 1/2) l. `offsets` (empty, or one per spring, rad): each spring's permanent rest offset
// (the yield offset, INT-028); the spring carries k times its elastic rotation, the total minus the offset. Throws
// LimitsError without nodes, with nodes outside the published bodies or with another offset count.
[[nodiscard]] std::vector<double> node_moments(std::span<const kernel::BodyState> bodies, const MemberLimits& member,
                                               std::span<const double> offsets = {});

// A carried joint's load as the engine applies it in a step (ENG-052): its foot point s along the member (m), the
// in-plane force F = F . y (N) and the couple about the foot point C = M_p . z (N m), member frame.
struct CarriedAt {
    double position = 0.0;
    double force = 0.0;
    double couple = 0.0;
};

// (s, F . y, C) of each joint the chain lists in `carried`, from one tick's poses and joint reactions: the load is the
// negated reaction (parent on child, world-aligned, about the child origin r_c), s = (r_c - o) . x in the root frame
// (o, x, y, z: the parent's pose times the member placement), C = (-M + (r_c - p) x (-R)) . z, p = o + s x. The engine
// places the pair at the step's start, so the party passes the previous tick's outputs. Throws LimitsError for a body
// or joint outside the published ones, or a chain without nodes.
[[nodiscard]] std::vector<CarriedAt> carried_at(std::span<const kernel::BodyState> bodies,
                                                std::span<const kernel::JointForce> joints, const MemberLimits& member);

// A couple below couple_floor abs(F) L counts as none (rounding of a joint on the member axis; beam.py COUPLE_FLOOR).
inline constexpr double couple_floor = 1e-9;

// A moment read at a carried load: value N m (spring sense), position m along the member.
struct CarriedMoment {
    double value = 0.0;
    double position = 0.0;
};

// The rule of rulings 71 and 75 (derivation and end conditions: mechsim/integrity/beam.py, section "Moment under a
// carried load"; the same algorithm as its `row_reads`). Each load has one sample that is not clean, o: the engine
// splits the couple between the stations X_0 = 0, X_m = (x_m + x_{m+1}) / 2, X_N = L (brief M4-E16), so for c the
// largest with X_c <= s (at most N - 1) the spring at x_{c+1}, whose tributary [X_c, X_{c+1}] holds s, carries v_c C of
// a couple the point load puts wholly on one side of it: o = c + 1 (k + 1 in the upper half [X_k, x_{k+1}) of the lever
// segment, k in its lower half), and o = k + 1 for a force alone (a couple at or below couple_floor abs(F) L), whose
// shares leave every sample clean. Loads sorted by s; a load starts a new cluster when every load from it on has o at
// least 3 above the cluster's largest (o is not monotone in s: a couple in a segment's lower half sits one below a
// force before it). Per cluster, with o_min .. o_max its off samples, the moment just left of its first load (line A
// through the clean samples o_min - 2 and o_min - 1, or a pinned root's start line) and just right of its last (line B
// through o_max + 1 and o_max + 2, or the end's line); exact on a statically determinate span against the continuum,
// the chain's own moments on an indeterminate one. `bound` the largest U of a cluster the rule does not resolve (a
// couple among several loads, three or more loads, a clamped root's stub: o_min = 1, where x = 0 misses the parent's
// share), over [x_{o_min - 1}, x_{o_max + 1}], 0 when every cluster is exact.
struct CarriedReads {
    std::vector<CarriedMoment> reads;
    double bound = 0.0;
};
[[nodiscard]] CarriedReads carried_reads(const kernel::MemberEndLoads& loads, std::span<const double> moments,
                                         const MemberLimits& member, std::span<const CarriedAt> carried);

// Ruling 79 (mechsim/integrity/beam.py `hogging_rows`): true when the chain has a positive own-weight bound and a
// carried couple above couple_floor abs(F) L is applied at a foot point inside one of its hogging stretches (ends
// included), where the reads can be low by up to the bound.
[[nodiscard]] bool hogs(const MemberLimits& member, std::span<const CarriedAt> carried);

// abs(N) / A + abs(M_y) c_z / I_y + abs(M_z) c_y / I_z at the start and the end and, for a member with nodes, at each
// node spring: abs(N) the larger end value, M_z the spring's moment (`node_moments` under `offsets`), M_y
// interpolated linearly between the end moments (the chain is rigid out of its bending plane, ruling 65); on a member
// whose chain carries a joint also at each `carried_reads` read of the `carried` loads; the largest of them, plus the
// reads' bound times c_y / I_z (conservative, ruling 75). The formula of mechsim/integrity/beam.py
// `member_normal_stress` with the strength check's bound.
[[nodiscard]] double peak_normal_stress(const kernel::MemberEndLoads& loads, std::span<const kernel::BodyState> bodies,
                                        const MemberLimits& member, std::span<const double> offsets = {},
                                        std::span<const CarriedAt> carried = {});

// abs(N) / A + abs(M_y) c_z / I_y + abs(M_z) c_y / I_z at one end.
[[nodiscard]] double end_stress(const kernel::Wrench& wrench, const MemberLimits& member);

// Largest compressive axial force over the two ends (>= 0): max(F_start.x, -F_end.x, 0).
[[nodiscard]] double compression(const kernel::MemberEndLoads& loads);

// pi^2 E min(I_y, I_z) / (K L)^2.
[[nodiscard]] double critical_load(const MemberLimits& member);

// Deflection from the published node poses (ruling 28, INT-006): the largest perpendicular distance of the chain's node
// origins and its far end (the last node plus l / 2 along its x) from the reference line. A clamped root's line is
// the root tangent (the parent pose times the member placement, x); a pinned root's the chord from the pin (node 0)
// to the far end. Throws LimitsError without nodes or with nodes outside the published bodies.
[[nodiscard]] double node_deflection(std::span<const kernel::BodyState> bodies, const MemberLimits& member);

// The moment the node spring nearest an end carries, by statics over the half segment between the end and the spring
// (its inertia neglected, ruling 35): start -M_z + (l / 2) F_y, end M_z + (l / 2) F_y, the spring's own sense.
[[nodiscard]] double start_node_moment(const kernel::Wrench& start, double segment_length);
[[nodiscard]] double end_node_moment(const kernel::Wrench& end, double segment_length);

}  // namespace mechsim::integrity
