#include "mechsim/structure/constrained.hpp"

#include <Eigen/Core>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using Eigen::Index;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using mechsim::structure::constrained_deflection;
using mechsim::structure::constrained_lowest_eigenvalue;

namespace {

// Tolerance of every closed-form comparison below. The chain's reduced stiffness in an orthonormal basis has a
// condition number below 10 (K = k I on the springs; a pinned root's zero pin stiffness restricted to the roller's
// allowed angles leaves the eigenvalues 1 and (a_0 / |a|)^2 >= 3 / (N + 3) times k), and the mass matrices here are
// at most 2 x 2 or diagonal-dominant sums of 17 terms; a backward-stable solve or symmetric eigensolve then errs by
// at most a small multiple of n cond eps = 17 * 10 * 2.2e-16 = 3.8e-14 relative. 1e-12 bounds it with margin.
constexpr double tolerance = 1e-12;

enum class FarEnd : std::uint8_t { Free, Roller, Clamped };

// The chain as `mechsim.builder.structure` lays it out (`chain_layout`) and assembles it (`_matrices`,
// `_member_system`): N segments of l = L / N, spring hinges E I / l at (j + 1/2) l, spans node to node with a last half
// span, each a rod of mass mu s and inertia mu s^3 / 12 turning with every hinge up to its own; a pinned root adds a
// free pin at 0 and a body [0, l/2]; a roller holds the deflection at L, a clamped end that and the slope.
struct Chain {
    MatrixXd stiffness;
    MatrixXd mass;
    MatrixXd constraints;
    std::vector<double> hinges;

    [[nodiscard]] VectorXd influence(double x) const {
        VectorXd values(static_cast<Index>(hinges.size()));
        for (Index j = 0; j < values.size(); ++j) {
            values(j) = std::max(x - hinges[static_cast<std::size_t>(j)], 0.0);
        }
        return values;
    }
};

Chain chain(bool pinned, int segments, double length, FarEnd end, double rigidity, double per_length) {
    const double segment = length / segments;
    std::vector<double> hinges;
    std::vector<bool> springs;
    std::vector<double> spans;
    double start = segment / 2.0;
    if (pinned) {
        hinges.push_back(0.0);
        springs.push_back(false);
        spans.push_back(segment / 2.0);
        start = 0.0;
    }
    for (int j = 0; j < segments; ++j) {
        hinges.push_back((j + 0.5) * segment);
        springs.push_back(true);
        if (j < segments - 1) {
            spans.push_back(segment);
        } else {
            spans.push_back(segment / 2.0);
        }
    }
    const auto count = static_cast<Index>(hinges.size());
    Chain result{MatrixXd::Zero(count, count), MatrixXd::Zero(count, count), MatrixXd(0, count), hinges};
    for (Index j = 0; j < count; ++j) {
        if (springs[static_cast<std::size_t>(j)]) {
            result.stiffness(j, j) = rigidity / segment;
        }
    }
    for (Index body = 0; body < count; ++body) {
        const double span = spans[static_cast<std::size_t>(body)];
        const double centre = start + (0.5 * span);
        const double body_mass = per_length * span;
        for (Index row = 0; row <= body; ++row) {
            for (Index column = 0; column <= body; ++column) {
                const double lever_row = centre - hinges[static_cast<std::size_t>(row)];
                const double lever_column = centre - hinges[static_cast<std::size_t>(column)];
                result.mass(row, column) += (body_mass * (lever_row * lever_column)) + (body_mass * span * span / 12.0);
            }
        }
        start += span;
    }
    if (end == FarEnd::Roller) {
        result.constraints = result.influence(length).transpose();
    }
    if (end == FarEnd::Clamped) {
        result.constraints = MatrixXd::Ones(2, count);
        result.constraints.row(0) = result.influence(length).transpose();
    }
    return result;
}

// A deflection the test has REQUIREd present; NaN otherwise, which no closed-form check accepts.
double present(const std::optional<double>& value) {
    return value.value_or(std::numeric_limits<double>::quiet_NaN());
}

std::optional<double> deflection(const Chain& beam, double load, double at) {
    return constrained_deflection(beam.stiffness, beam.constraints, beam.influence(at), load);
}

double frequency(const Chain& beam, double carried, double at) {
    const VectorXd lever = beam.influence(at);
    const MatrixXd mass = beam.mass + (carried * lever * lever.transpose());
    return std::sqrt(std::max(constrained_lowest_eigenvalue(beam.stiffness, mass, beam.constraints), 0.0));
}

}  // namespace

// Derivations (midpoint rule of the hinge springs): a hinge at x_j carries theta_j = M(x_j) l / E I, so by virtual work
// the deflection at the load is (l / E I) sum_j M(x_j) m(x_j), m the unit load's moment.
// Cantilever, tip load P: M = P (L - x_j), L - x_j = (k - 1/2) l for k = 1..N, sum (k - 1/2)^2 = N (4 N^2 - 1) / 12,
// so delta = P L^3 / (3 E I) (1 - 1 / (4 N^2)).
TEST_CASE("constrained: a cantilever chain's tip deflection is P L^3 / (3 E I) (1 - 1 / (4 N^2))", "[BLD-019]") {
    const double length = 2.0;
    const double rigidity = 3.0;
    const double load = 5.0;
    for (int segments = 1; segments <= 16; ++segments) {
        const std::optional<double> tip =
            deflection(chain(false, segments, length, FarEnd::Free, rigidity, 1.0), load, length);
        REQUIRE(tip.has_value());
        const double expected =
            load * length * length * length / (3.0 * rigidity) * (1.0 - (1.0 / (4.0 * segments * segments)));
        CHECK_THAT(present(tip), WithinRel(expected, tolerance));
    }
}

// Simply supported (pinned root, roller end), midspan load, N even: M = P x / 2 left of midspan, symmetric; the
// hinges' x_k = (k - 1/2) l, k = 1..N/2 on each side give delta = P L^3 / (48 E I) (1 - 1 / N^2).
// Clamped at both ends: the end moment from sum theta_j = 0 is P L / 8 as on the beam, and with the simply supported
// unit moment delta = P L^3 / (192 E I) (1 - 4 / N^2) (BLD-018's -4 / N^2).
TEST_CASE("constrained: simply supported and clamped-clamped midspan deflections match their closed forms",
          "[BLD-019]") {
    const double length = 2.0;
    const double rigidity = 3.0;
    const double load = 5.0;
    const double cube = length * length * length;
    for (int segments = 2; segments <= 16; segments += 2) {
        const double n2 = static_cast<double>(segments) * segments;
        const std::optional<double> simple =
            deflection(chain(true, segments, length, FarEnd::Roller, rigidity, 1.0), load, 0.5 * length);
        REQUIRE(simple.has_value());
        CHECK_THAT(present(simple), WithinRel(load * cube / (48.0 * rigidity) * (1.0 - (1.0 / n2)), tolerance));
        if (segments > 2) {
            const std::optional<double> clamped =
                deflection(chain(false, segments, length, FarEnd::Clamped, rigidity, 1.0), load, 0.5 * length);
            REQUIRE(clamped.has_value());
            CHECK_THAT(present(clamped), WithinRel(load * cube / (192.0 * rigidity) * (1.0 - (4.0 / n2)), tolerance));
        }
    }
}

TEST_CASE("constrained: a roller end holds its deflection, and constraints that hold every angle leave none",
          "[BLD-019]") {
    const Chain simple = chain(true, 8, 2.0, FarEnd::Roller, 3.0, 1.0);
    const std::optional<double> middle = deflection(simple, 5.0, 1.0);
    const std::optional<double> end = deflection(simple, 5.0, 2.0);
    REQUIRE(middle.has_value());
    REQUIRE(end.has_value());
    CHECK_THAT(present(end), WithinAbs(0.0, tolerance * present(middle)));
    const Chain one = chain(false, 1, 2.0, FarEnd::Roller, 3.0, 1.0);
    CHECK(deflection(one, 5.0, 1.0) == std::optional<double>(0.0));
    CHECK(deflection(chain(false, 2, 2.0, FarEnd::Clamped, 3.0, 1.0), 5.0, 1.0) == std::optional<double>(0.0));
    CHECK_THROWS_AS(frequency(one, 0.0, 0.0), std::invalid_argument);
}

// A pinned root with a free end turns freely on its pin: K = k diag(0, 1, ..., 1) holds no angle combination with
// only the pin turning, so there is no static solution and the lowest mode is that rigid turn, lambda = 0.
TEST_CASE("constrained: a pinned root with a free end is a mechanism: no static deflection, a zero first mode",
          "[BLD-019][BLD-040]") {
    const Chain loose = chain(true, 8, 2.0, FarEnd::Free, 3.0, 1.0);
    CHECK_FALSE(deflection(loose, 5.0, 2.0).has_value());
    CHECK(frequency(loose, 0.0, 0.0) == 0.0);
    CHECK(deflection(chain(true, 8, 2.0, FarEnd::Roller, 3.0, 1.0), 5.0, 1.0).has_value());
}

// Calibration (BLD-019) scales the mass by (omega / target)^2 and expects the scaled chain's first mode on the target,
// so lambda(K, M / c) = c lambda(K, M) must hold to the solver's accuracy. Computed as 1 / mu_max of L^-1 M L^-T with
// K = L L^T (K = k I on a clamped root's allowed angles), mu_max carries a few n eps relative, 17 * 4 * 2.2e-16 =
// 1.5e-14 per solve; 1e-13 bounds the ratio of two. The smallest eigenvalue of L_M^-1 K L_M^-T would carry eps times
// the 16-segment clamped-clamped chain's eigenvalue spread instead, about 1e-11 (the gantry's 50 Hz member, brief
// M6-D1). c = 1.7 is not a power of two, so the scaling itself rounds.
TEST_CASE("constrained: the lowest eigenvalue scales with the mass to the solver's accuracy", "[BLD-019][BLD-040]") {
    const double scale = 1.7;
    for (const FarEnd end : {FarEnd::Free, FarEnd::Roller, FarEnd::Clamped}) {
        const Chain beam = chain(false, 16, 1.5, end, 3.0, 2.0);
        const double base = constrained_lowest_eigenvalue(beam.stiffness, beam.mass, beam.constraints);
        const MatrixXd lighter = beam.mass / scale;
        CHECK_THAT(constrained_lowest_eigenvalue(beam.stiffness, lighter, beam.constraints),
                   WithinRel(scale * base, 1e-13));
    }
    const Chain simple = chain(true, 16, 1.5, FarEnd::Roller, 3.0, 2.0);
    const double base = constrained_lowest_eigenvalue(simple.stiffness, simple.mass, simple.constraints);
    const MatrixXd lighter = simple.mass / scale;
    CHECK_THAT(constrained_lowest_eigenvalue(simple.stiffness, lighter, simple.constraints),
               WithinRel(scale * base, 1e-13));
}

// One segment: a body [l/2, l] on one hinge at l/2, inertia about it mu (l/2) (l/4)^2 + mu (l/2)^3 / 12 = mu l^3 / 24,
// so omega^2 = (E I / l) / (mu l^3 / 24) = 24 E I / (mu l^4); a carried mass at x moves with the influence
// max(x - l/2, 0): at the tip it adds m_c l^2 / 4, at l/4 nothing.
// Two segments of l: M = mu l^3 [[9/8, 1/6], [1/6, 1/24]] (the bodies [l/2, 3l/2] and [3l/2, 2l]), K = (E I / l) I;
// det(I - s M / (mu l^3)) = 1 - 7 s / 6 + 11 s^2 / 576 = 0 has the lower root s = (336 - 12 sqrt(740)) / 11, and
// omega^2 = s E I / (mu l^4).
TEST_CASE("constrained: one- and two-segment cantilever first frequencies match their closed forms",
          "[BLD-019][BLD-040]") {
    const double segment = 0.7;
    const double rigidity = 3.0;
    const double per_length = 2.0;
    const double carried = 0.3;
    const double l4 = segment * segment * segment * segment;
    const Chain one = chain(false, 1, segment, FarEnd::Free, rigidity, per_length);
    const double bare = 24.0 * rigidity / (per_length * l4);
    CHECK_THAT(std::pow(frequency(one, 0.0, 0.0), 2), WithinRel(bare, tolerance));
    const double tip = (rigidity / segment) /
                       ((per_length * segment * segment * segment / 24.0) + (carried * segment * segment / 4.0));
    CHECK_THAT(std::pow(frequency(one, carried, segment), 2), WithinRel(tip, tolerance));
    CHECK_THAT(std::pow(frequency(one, carried, 0.25 * segment), 2), WithinRel(bare, tolerance));
    const double s = (336.0 - (12.0 * std::sqrt(740.0))) / 11.0;
    const Chain two = chain(false, 2, 2.0 * segment, FarEnd::Free, rigidity, per_length);
    CHECK_THAT(std::pow(frequency(two, 0.0, 0.0), 2), WithinRel(s * rigidity / (per_length * l4), tolerance));
}

// Courant's minimax: holding the end deflection, then the end slope too, restricts the admissible angles, so the first
// eigenvalue cannot fall: free <= roller <= clamped on one layout. A carried mass at a held point (the clamped end,
// x = L) does not move: the allowed angles give it no deflection.
TEST_CASE("constrained: added end constraints raise the first frequency, and a mass at a held point changes nothing",
          "[BLD-019][BLD-040]") {
    const double free = frequency(chain(false, 16, 1.5, FarEnd::Free, 3.0, 2.0), 0.0, 0.0);
    const double roller = frequency(chain(false, 16, 1.5, FarEnd::Roller, 3.0, 2.0), 0.0, 0.0);
    const Chain clamped = chain(false, 16, 1.5, FarEnd::Clamped, 3.0, 2.0);
    const double held = frequency(clamped, 0.0, 0.0);
    CHECK(free < roller);
    CHECK(roller < held);
    CHECK_THAT(frequency(clamped, 5.0, 1.5), WithinRel(held, tolerance));
    CHECK(frequency(clamped, 5.0, 0.75) < held);
}

TEST_CASE("constrained: mismatched sizes, no angle and a mass that is not positive definite are refused",
          "[BLD-019]") {
    const Chain beam = chain(false, 4, 1.0, FarEnd::Roller, 1.0, 1.0);
    const VectorXd lever = beam.influence(1.0);
    CHECK_THROWS_AS(constrained_deflection(MatrixXd(0, 0), MatrixXd(0, 0), VectorXd(0), 1.0), std::invalid_argument);
    CHECK_THROWS_AS(constrained_deflection(MatrixXd::Identity(4, 3), beam.constraints, lever, 1.0),
                    std::invalid_argument);
    CHECK_THROWS_AS(constrained_deflection(beam.stiffness, MatrixXd::Ones(1, 3), lever, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(constrained_deflection(beam.stiffness, beam.constraints, VectorXd::Ones(3), 1.0),
                    std::invalid_argument);
    CHECK_THROWS_AS(constrained_lowest_eigenvalue(beam.stiffness, MatrixXd::Identity(3, 3), beam.constraints),
                    std::invalid_argument);
    CHECK_THROWS_AS(constrained_lowest_eigenvalue(beam.stiffness, MatrixXd::Zero(4, 4), beam.constraints),
                    std::invalid_argument);
    CHECK_THROWS_AS(constrained_lowest_eigenvalue(beam.stiffness, beam.mass, MatrixXd::Ones(4, 4)),
                    std::invalid_argument);
}

// Householder QR without pivoting spans C's null space only for independent rows: rows [a, 2a] would leave a basis of
// the wrong size and a wrong deflection, and more rows than angles are always dependent, so both are refused.
TEST_CASE("constrained: linearly dependent constraint rows are refused", "[BLD-019]") {
    const Chain beam = chain(false, 4, 1.0, FarEnd::Roller, 1.0, 1.0);
    MatrixXd doubled(2, 4);
    doubled.row(0) = beam.constraints.row(0);
    doubled.row(1) = 2.0 * beam.constraints.row(0);
    CHECK_THROWS_AS(constrained_deflection(beam.stiffness, doubled, beam.influence(0.5), 1.0), std::invalid_argument);
    CHECK_THROWS_AS(constrained_lowest_eigenvalue(beam.stiffness, beam.mass, doubled), std::invalid_argument);
    const Chain two = chain(false, 2, 1.0, FarEnd::Roller, 1.0, 1.0);
    MatrixXd square(2, 2);
    square.row(0) = two.constraints.row(0);
    square.row(1) = 2.0 * two.constraints.row(0);
    CHECK_THROWS_AS(constrained_deflection(two.stiffness, square, two.influence(0.5), 1.0), std::invalid_argument);
    MatrixXd tall = MatrixXd::Ones(3, 2);
    tall.row(0) = two.constraints.row(0);
    CHECK_THROWS_AS(constrained_deflection(two.stiffness, tall, two.influence(0.5), 1.0), std::invalid_argument);
    CHECK_THROWS_AS(constrained_deflection(two.stiffness, MatrixXd::Zero(1, 2), two.influence(0.5), 1.0),
                    std::invalid_argument);
    const Chain held = chain(false, 2, 1.0, FarEnd::Clamped, 1.0, 1.0);
    CHECK(constrained_deflection(held.stiffness, held.constraints, held.influence(0.5), 1.0) ==
          std::optional<double>(0.0));
}
