#include <Eigen/Core>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "carried_helpers.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"

using namespace mechsim::engine;
using namespace mechsim::engine::test;

// Second-order tier, carried joints (ENG-052, ENG-055, ADR 0017; brief M4-E12b2 Part D). E16's rigs
// (carried_helpers.hpp): a steel bar of 1 m, 8 segments, a 1 kg carriage on a world prismatic joint along the member,
// gravity -y across it. Tolerances in docs/spec/eng.md, oracles U34 to U36.

namespace {

std::unique_ptr<Integrator> integrator_for(bool tier, const MultibodyProvider& provider, double h) {
    StepConfig config;
    config.h = h;
    if (tier) {
        config.scheme = IntegratorScheme::GeneralizedAlpha;
    }
    return make_integrator(config, provider);
}

// The member's own coordinates (every velocity index but the carriage's).
double member_gap(const MultibodyProvider& provider, Eigen::Index carriage, const Eigen::VectorXd& a,
                  const Eigen::VectorXd& b) {
    const Eigen::Index slot = provider.position_offset(carriage);
    double gap = 0.0;
    for (Eigen::Index i = 0; i < a.size(); ++i) {
        if (i != slot) {
            gap = std::max(gap, std::abs(a[i] - b[i]));
        }
    }
    return gap;
}

double member_scale(const MultibodyProvider& provider, Eigen::Index carriage, const Eigen::VectorXd& a) {
    return member_gap(provider, carriage, a, Eigen::VectorXd::Zero(a.size()));
}

}  // namespace

TEST_CASE("carried on the tier: a carriage at rest deflects the member to the default tier's statics", "[ENG-055][ENG-052]") {
    // U34 (D1). Static equilibrium is f - c = 0 at a = 0, the same equations on both tiers (the lagged load at rest is
    // the carriage's weight on both), so each tier's settled state is the same equilibrium to round-off. The rigs at
    // carried_helpers' critical node damping settle in settling_steps (40 beta / h: the slowest mode's transient
    // below e^-20 of the start deflection); the tier's damping is the same physical damping (its high-frequency
    // spectral radius 0.5 only adds loss). Asserted: the member's coordinates on the tier within 1e-12 of the default
    // tier's largest member coordinate, cantilever (carriage at 0.5 L) and pinned-pinned (0.25 L).
    for (const BeamEnds ends : {BeamEnds::Cantilever, BeamEnds::SimplySupported}) {
        const CarriedRig rig = carried_rig(ends, 8, 1.0, 0.0, true);
        double position = 0.25;
        if (ends == BeamEnds::Cantilever) {
            position = 0.5;
        }
        std::vector<Eigen::VectorXd> settled;
        for (const bool tier : {false, true}) {
            MultibodyProvider provider(rig.model);
            const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider, 1e-3);
            State state = start_state(provider, rig.carriage, position);
            for (int n = 0; n < settling_steps(rig); ++n) {
                static_cast<void>(provider.step(*integrator, state));
            }
            settled.push_back(state.q);
        }
        const MultibodyProvider probe(rig.model);
        const double gap = member_gap(probe, rig.carriage, settled[0], settled[1]);
        const double scale = member_scale(probe, rig.carriage, settled[0]);
        std::printf("carried statics %d: tier minus default %.3e against the largest member coordinate %.6e (%.3e)\n",
                    static_cast<int>(ends == BeamEnds::Cantilever), gap, scale, gap / scale);
        CHECK(gap <= 1e-12 * scale);
    }
}

namespace {

// The gate's pinned-pinned rig of test_carried_validity.cpp (node damping 0.1 of the critical setting), settled with
// the carriage at L / 4 for 10 s on the default tier (one start for every run), then coasting at
// 0.25 m/s; the midspan height sampled every millisecond over the coast, at step h on one tier.
struct Coast {
    CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 1.0, 0.0, true, ParentKind::World, 0.1);
    State start;
};

Coast coast_rig() {
    Coast out;
    MultibodyProvider provider(out.rig.model);
    out.start = start_state(provider, out.rig.carriage, 0.25);
    const std::unique_ptr<Integrator> integrator = integrator_for(false, provider, 1e-3);
    for (int n = 0; n < 10000; ++n) {
        static_cast<void>(provider.step(*integrator, out.start));
    }
    out.start.t = 0.0;
    out.start.v[provider.velocity_offset(out.rig.carriage)] = 0.25;
    return out;
}

std::vector<double> coast_history(const Coast& coast, bool tier, double h, double duration) {
    MultibodyProvider provider(coast.rig.model);
    const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider, h);
    State state = coast.start;
    const auto per_sample = static_cast<int>(std::lround(1e-3 / h));
    const auto samples = static_cast<int>(std::lround(duration / 1e-3));
    std::vector<double> out;
    for (int k = 0; k < samples; ++k) {
        for (int n = 0; n < per_sample; ++n) {
            static_cast<void>(provider.step(*integrator, state));
        }
        out.push_back(point_height(provider, state, 0.5));
    }
    return out;
}

double largest_gap(const std::vector<double>& a, const std::vector<double>& b) {
    double gap = 0.0;
    for (std::size_t k = 0; k < a.size(); ++k) {
        gap = std::max(gap, std::abs(a[k] - b[k]));
    }
    return gap;
}

}  // namespace

TEST_CASE("carried on the tier: a coasting carriage's deflection history is second order and inside the default "
          "tier's own error",
          "[ENG-055][ENG-052]") {
    // U35 (D2). The coast from L / 4 at c = 0.25 m/s for 1 s (to L / 2). The default tier's own error at 1 ms, from
    // its first order: y_h - y_{h/4} = (3 / 4) e_h, so e_h is measured by (4 / 3) max abs(y_h - y_{h/4}) and stated.
    // Asserted: the tier at 1 ms nearer the default tier's quarter-step history than the default tier at 1 ms is,
    // max abs(y_tier,h - y_{h/4}) <= max abs(y_h - y_{h/4}) (= (3 / 4) e_h; met when the tier's own error is below
    // e_h / 2, since y_{h/4} is off by e_h / 4); and the tier's self-convergence: e(h) = max abs(y_h - y_{h/8}) on the
    // tier at h = 1, 0.5, 0.25 ms falling by at least 3.5 per halving (second order against an h / 8 reference reads
    // 63 / 15 = 4.2 and 15 / 3 = 5).
    const Coast coast = coast_rig();
    const double duration = 1.0;
    const std::vector<double> fine = coast_history(coast, false, 2.5e-4, duration);
    const std::vector<double> coarse = coast_history(coast, false, 1e-3, duration);
    const std::vector<double> tier = coast_history(coast, true, 1e-3, duration);
    const double own = largest_gap(coarse, fine);
    const double tier_gap = largest_gap(tier, fine);
    std::printf("coast: default tier's own error at 1 ms %.6e m (4/3 of %.6e), tier at 1 ms against the default's "
                "quarter step %.6e m\n",
                own * 4.0 / 3.0, own, tier_gap);
    CHECK(tier_gap <= own);
    const std::vector<double> reference = coast_history(coast, true, 1.25e-4, duration);
    std::vector<double> errors;
    for (const double h : {1e-3, 5e-4, 2.5e-4}) {
        errors.push_back(largest_gap(coast_history(coast, true, h, duration), reference));
    }
    std::printf("coast tier: errors %.6e %.6e %.6e m, ratios %.4f %.4f\n", errors[0], errors[1], errors[2],
                errors[0] / errors[1], errors[1] / errors[2]);
    CHECK(errors[0] / errors[1] >= 3.5);
    CHECK(errors[1] / errors[2] >= 3.5);
}
