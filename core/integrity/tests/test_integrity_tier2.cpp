#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mechsim/integrity/beam.hpp"
#include "mechsim/integrity/integrity_party.hpp"
#include "mechsim/integrity/limits.hpp"
#include "mechsim/integrity/validity.hpp"
#include "mechsim/kernel/cosim_kernel.hpp"
#include "mechsim/kernel/coupling.hpp"
#include "mechsim/kernel/kernel.hpp"
#include "mechsim/kernel/memory_recorder_sink.hpp"
#include "mechsim/kernel/party.hpp"
#include "mechsim/kernel/physics_adapter.hpp"
#include "mechsim/kernel/physics_party.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/kernel/run_config.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/physics/native/native_adapter.hpp"

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
namespace integrity = mechsim::integrity;
namespace kernel = mechsim::kernel;

// ===== Fixtures ==========================================================

namespace {

constexpr double h = 1e-3;

const std::string config_json =
    R"("config": {"iteration_cap": 50, "velocity_tolerance": 1e-9, "projection_iterations": 3, )"
    R"("drift_threshold_m": 1e-6, "drift_threshold_rad": 1e-6, "unit_tolerance": 1e-12, "symmetry_tolerance": 1e-12})";

std::string body_json(const std::string& name, const std::string& type, double mass) {
    return R"({"name": ")" + name + R"(", "parent": -1, "mass": )" + std::to_string(mass) +
           R"(, "com": [0, 0, 0], "inertia": [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01], "joint": {"type": ")" + type +
           R"(", "position": [0, 0, 0], "orientation": [1, 0, 0, 0], "axis": [0, 0, 1], "stiffness": [], )"
           R"("damping": [], "rest": [], "friction": [], "lower": [], "upper": []}})";
}

// A party that publishes physics inputs from a closed form of the tick time t (applied in the step from t).
class Loads final : public kernel::Party {
public:
    explicit Loads(std::function<std::vector<kernel::BodyWrench>(double)> load) : load_(std::move(load)) {}
    [[nodiscard]] std::string_view name() const override {
        return "load";
    }
    [[nodiscard]] kernel::Rate nominal_rate() const override {
        return kernel::Rate(1000);
    }
    [[nodiscard]] std::span<const std::string> published() const override {
        return published_;
    }
    [[nodiscard]] std::span<const std::string> consumed() const override {
        return {};
    }
    void start(const kernel::Rate& /*base_rate*/) override {}
    void step(kernel::SimTime t, kernel::Duration /*dt*/) override {
        inputs_.body_wrenches = load_(static_cast<double>(t.count()) * h);
    }
    void write_outputs(kernel::CouplingWriter& outputs) override {
        outputs.set(published_[0], kernel::make_payload(inputs_, std::string(kernel::physics_inputs_kind)));
    }
    void on_fault(const kernel::PartyFault& /*fault*/) noexcept override {}

private:
    std::function<std::vector<kernel::BodyWrench>(double)> load_;
    std::vector<std::string> published_{"load.inputs"};
    kernel::PhysicsInputs inputs_;
};

// Publishes physics.outputs from a closed form of the state's time (t + dt), as the physics party would.
class OutputSource final : public kernel::Party {
public:
    explicit OutputSource(std::function<kernel::PhysicsOutputs(double)> load) : load_(std::move(load)) {}
    [[nodiscard]] std::string_view name() const override {
        return "physics";
    }
    [[nodiscard]] kernel::Rate nominal_rate() const override {
        return kernel::Rate(1000);
    }
    [[nodiscard]] kernel::PartyRole role() const override {
        return kernel::PartyRole::physics;
    }
    [[nodiscard]] std::span<const std::string> published() const override {
        return published_;
    }
    [[nodiscard]] std::span<const std::string> consumed() const override {
        return {};
    }
    void start(const kernel::Rate& /*base_rate*/) override {}
    void step(kernel::SimTime t, kernel::Duration dt) override {
        outputs_ = load_(static_cast<double>((t + dt).count()) * h);
    }
    void write_outputs(kernel::CouplingWriter& outputs) override {
        outputs.set(published_[0], kernel::make_payload(outputs_, std::string(kernel::physics_outputs_kind)));
    }
    void on_fault(const kernel::PartyFault& /*fault*/) noexcept override {}

private:
    std::function<kernel::PhysicsOutputs(double)> load_;
    std::vector<std::string> published_{"physics.outputs"};
    kernel::PhysicsOutputs outputs_;
};

class AlwaysFlagged final : public integrity::ValiditySource {
public:
    [[nodiscard]] bool not_valid(std::size_t /*member*/) const override {
        return true;
    }
};

struct Result {
    std::vector<kernel::TickRecord> rows;
    std::shared_ptr<integrity::IntegrityTrace> trace;
    kernel::RunReport report;
};

Result run_native(const std::string& doc, integrity::Limits limits,
                  std::function<std::vector<kernel::BodyWrench>(double)> load, int ticks,
                  kernel::SimTime evaluate_from = kernel::SimTime{0},
                  std::shared_ptr<const integrity::ValiditySource> validity = nullptr) {
    auto adapter = std::make_unique<mechsim::physics::native::NativeAdapter>();
    adapter->load(kernel::PreparedModel{doc, "", "1.0.0"}, kernel::Rate(1000));
    kernel::PhysicsPartyConfig physics;
    physics.rate = kernel::Rate(1000);
    physics.inputs = {"load.inputs"};
    Result out;
    out.trace = std::make_shared<integrity::IntegrityTrace>();
    integrity::IntegrityPartyConfig config;
    config.evaluate_from = evaluate_from;
    auto party = std::make_unique<integrity::IntegrityParty>(std::move(limits), config, out.trace);
    if (!party->published().empty()) {
        physics.model_requests = "integrity.model_requests";
    }
    kernel::CoSimKernel k{kernel::RunConfig{}};
    k.register_party(std::make_unique<kernel::PhysicsParty>(std::move(adapter), physics));
    if (validity) {
        party->watch_validity(std::move(validity));
    }
    k.register_party(std::move(party));
    k.register_party(std::make_unique<Loads>(std::move(load)));
    kernel::InMemoryRecorderSink sink;
    out.report = k.run(kernel::EndCondition{kernel::Seconds(ticks, 1000), {}}, sink);
    out.rows = sink.drain();
    return out;
}

std::vector<std::string> model_changes(const Result& r) {
    std::vector<std::string> out;
    for (const kernel::TickRecord& row : r.rows) {
        for (const kernel::RecordedEvent& event : row.events) {
            if (event.kind == "model_change") {
                out.push_back(std::to_string(row.time.count()) + " " + event.detail);
            }
        }
    }
    return out;
}

}  // namespace

// ===== Buckling collapse (INT-029) =======================================

namespace {

// Pinned-pinned steel column along world x on a fixed base, N = 8 (l = 0.125 m), E I = 2000 N m^2, no gravity.
// Published bodies: the base (0), the pin segment (1) and the eight segments (2 to 9); node springs 0 to 7.
// P_cr = pi^2 E I / (K L)^2 with K = 1 (pinned-pinned), the party's own formula: 19739.2 N.
constexpr double ei = 2e11 * 1e-8;
constexpr double column = 1.0;
constexpr double segment = column / 8.0;
constexpr double node_k = ei / segment;
// Node damping c = 2 k / omega_1 (omega_1 = pi^2 sqrt(E I / (rho A)) / L^2 = 500 rad/s) damps the first mode
// critically and every higher one more; after a collapse to r k (r = 0.5) the slowest decay rate is still above
// 140 1/s, so 1.3 s of settling leaves below e^-180 of the transient: the final pose is the static equilibrium.
constexpr double node_c = 64.0;
constexpr double residual = 0.5;
const double p_cr = std::numbers::pi * std::numbers::pi * ei / (column * column);
// The axial ramp P(t) = P_cr t / t_c, t_c = 0.5005 s, crosses P_cr halfway between ticks 500 and 501 (margin 1e-3 of
// P_cr either side, far above rounding); it is removed from t_off on, the lateral load from t_lat on.
constexpr double t_c = 0.5005;
constexpr double t_off = 0.55;
constexpr double t_lat = 0.7;
constexpr double lateral = 0.1;
constexpr int column_ticks = 2000;

std::string column_doc() {
    const std::string member =
        R"({"parent": 0, "position": [0, 0, 0], "orientation": [1, 0, 0, 0], "youngs_modulus": 2e11, )"
        R"("area_moment": 1e-8, "density": 7800, "area": 1e-4, "length": 1.0, "segments": 8, "node_damping": )" +
        std::to_string(node_c) + R"(, "ends": "simply_supported", "roller_mass_fraction": 0.001})";
    return R"({"format": "mechsim-native-1", "elements": ["body", "joint.fixed", "lumped_member"], )"
           R"("gravity": [0, 0, 0], )" +
           config_json + R"(, "bodies": [)" + body_json("base", "fixed", 1.0) +
           R"(], "neutral_bodies": 1, "constraints": [], "members": [)" + member +
           R"(], "transmissions": [], "ropes": [], "contact": null, "payloads": [], )"
           R"("rope_payloads": [], "starts": []})";
}

integrity::Limits column_limits(std::optional<double> collapse) {
    integrity::Limits out;
    out.buckling_collapse = collapse;
    out.bodies = 10;
    integrity::MemberLimits m;
    m.name = "column";
    m.area = 1e-4;
    m.i_y = 1e-8;
    m.i_z = 1e-8;
    m.c_y = 0.01;
    m.c_z = 0.01;
    m.length = column;
    m.elastic_modulus = 2e11;
    m.effective_length_factor = 1.0;
    m.allowable_stress = 1e12;
    m.yield_strength = 1e12;
    m.supports = {integrity::Support{0.0, integrity::SupportCondition::pinned},
                  integrity::Support{column, integrity::SupportCondition::pinned}};
    m.first_spring = 0;
    m.segments = 8;
    m.segment_length = segment;
    m.node_stiffness = node_k;
    integrity::NodeChain chain;
    chain.first_body = 1;
    chain.count = 9;
    chain.root = integrity::SupportCondition::pinned;
    chain.parent_body = 0;
    m.nodes = chain;
    out.members.push_back(m);
    return out;
}

std::vector<kernel::BodyWrench> column_load(double t) {
    std::vector<kernel::BodyWrench> out;
    if (t < t_off) {
        out.push_back(kernel::BodyWrench{9, kernel::Wrench{{0.0, 0.0, 0.0}, {-p_cr * t / t_c, 0.0, 0.0}}});
    }
    if (t >= t_lat) {
        out.push_back(kernel::BodyWrench{5, kernel::Wrench{{0.0, 0.0, 0.0}, {0.0, -lateral, 0.0}}});
    }
    return out;
}

}  // namespace

TEST_CASE("a column whose compression passes P_cr collapses every node spring to r k, once",
          "[INT-029][ENG-032][PHY-008]") {
    // The column is straight and loaded along its axis, so the recorded compression max(F_start.x, -F_end.x) is the
    // applied ramp value of the step (the inextensible chain carries it to the pin). The load party, registered after
    // physics, publishes P(n h) at tick n after physics has read its inputs, so the value reaches physics at the next
    // sync point and acts in the step from (n + 1) h, whose row is stamped (n + 2) h (KER-009 order). P(0.500) < P_cr <
    // P(0.501), so the first row past P_cr is 503 ms, and the request goes out in that row's tick.
    const Result r = run_native(column_doc(), column_limits(residual), column_load, column_ticks);
    REQUIRE(r.report.outcome == kernel::RunOutcome::end_condition_met);
    std::int64_t first_over = -1;
    for (const kernel::TickRecord& row : r.rows) {
        if (integrity::compression(row.physics.members.at(0)) > p_cr && first_over < 0) {
            first_over = row.time.count();
        }
    }
    std::cout << "buckling collapse: P_cr " << p_cr << " N, first recorded compression past it at " << first_over
              << " ms\n";
    CHECK(first_over == 503);
    REQUIRE(r.trace->requests.size() == 8);
    for (std::size_t j = 0; j < 8; ++j) {
        CHECK(r.trace->requests[j].kind == kernel::ModelChangeKind::SpringStiffness);
        CHECK(r.trace->requests[j].index == j);
        CHECK(r.trace->requests[j].value == residual * node_k);
        CHECK(r.trace->request_times[j].count() == first_over);
    }
    // Physics applies the list before its next step and lists each change once, in the next row (ruling 26).
    const std::vector<std::string> changes = model_changes(r);
    REQUIRE(changes.size() == 8);
    for (const std::string& change : changes) {
        CHECK(change.starts_with(std::to_string(first_over + 1) + " spring_stiffness spring "));
    }
}

TEST_CASE("a collapsed column deflects 1 / r times as far under the same lateral load", "[INT-029][ENG-032]") {
    // Static equilibrium of the chain is k theta = M(geometry): linear in k, so scaling every spring by r scales every
    // node displacement by 1 / r. The lateral load 0.1 N gives a midspan deflection of about F L^3 / (48 E I) = 1e-6 m
    // (rotations about 3e-6 rad): the geometric nonlinearity is of order theta^2 = 1e-11, rounding about 1e-16 / 1e-6,
    // and the settled transient below e^-180 (fixture), so the ratio holds to 1e-9.
    const Result collapsed = run_native(column_doc(), column_limits(residual), column_load, column_ticks);
    const Result intact = run_native(column_doc(), column_limits(std::nullopt), column_load, column_ticks);
    CHECK(intact.trace->requests.empty());
    const double y_collapsed = collapsed.rows.back().physics.bodies.at(5).position[1];
    const double y_intact = intact.rows.back().physics.bodies.at(5).position[1];
    std::cout << "buckling collapse: midspan deflection " << y_collapsed << " m against " << y_intact
              << " m intact, ratio " << y_collapsed / y_intact << " (closed form " << 1.0 / residual << ")\n";
    CHECK(y_intact < 0.0);
    CHECK_THAT(y_collapsed / y_intact, WithinRel(1.0 / residual, 1e-9));
}

TEST_CASE("an imperfect column bows between the chain's critical load and Euler's and collapses at Euler's",
          "[INT-029][ENG-042]") {
    // The N = 8 pinned chain loses stability at P_chain = (2 N / L)^2 E I sin^2(pi / (2 N)) = 0.98721 P_cr (ENG-042),
    // below the collapse rule's P_cr. A small lateral imperfection, 0.01 N at the midspan body from t = 0, deflects
    // the unloaded chain by delta_0 = F L^3 / (48 E I) (1 - 1 / N^2) (the chain's lever-rule value, lumped_beam.hpp).
    // Under axial P every modal share at the loaded point is positive and amplified by 1 / (1 - P / P_i), P_i >=
    // P_chain, so a quasi-static midspan deflection lies in [delta_0, delta_0 / (1 - P / P_chain)]; at and past
    // P_chain the chain has no stable straight equilibrium and the bow grows each row. The tier 1 strength check
    // reads abs(N) / A + abs(M) c / I at every node spring, so a bowed column's peak stress exceeds the axial P / A.
    // The collapse still fires at the first row whose compression passes P_cr, 503 ms as for the straight column
    // (same ramp), never in the window. The run stops at 505 ms: past the collapse r P_chain < P and the chain folds.
    constexpr double imperfection = 0.01;
    const double p_chain = 256.0 * ei * std::pow(std::sin(std::numbers::pi / 16.0), 2.0) / (column * column);
    const double delta_0 = imperfection * column * column * column / (48.0 * ei) * (1.0 - 1.0 / 64.0);
    auto load = [](double t) {
        std::vector<kernel::BodyWrench> out;
        out.push_back(kernel::BodyWrench{9, kernel::Wrench{{0.0, 0.0, 0.0}, {-p_cr * t / t_c, 0.0, 0.0}}});
        out.push_back(kernel::BodyWrench{5, kernel::Wrench{{0.0, 0.0, 0.0}, {0.0, -imperfection, 0.0}}});
        return out;
    };
    integrity::Limits limits = column_limits(residual);
    limits.stress = true;
    const Result r = run_native(column_doc(), limits, load, 505);
    REQUIRE(r.report.outcome == kernel::RunOutcome::end_condition_met);
    std::int64_t first_chain = -1;
    std::int64_t first_over = -1;
    double previous = 0.0;
    bool growing = true;
    for (const kernel::TickRecord& row : r.rows) {
        const double p = integrity::compression(row.physics.members.at(0));
        const double y = -row.physics.bodies.at(5).position[1];
        if (row.time.count() == 250) {
            std::cout << "imperfect column at 250 ms: P / P_chain " << p / p_chain << ", midspan " << y << " m in ["
                      << delta_0 << ", " << delta_0 / (1.0 - p / p_chain) << "]\n";
            CHECK(y >= delta_0);
            CHECK(y <= delta_0 / (1.0 - p / p_chain));
        }
        if (p >= p_chain && first_chain < 0) {
            first_chain = row.time.count();
        }
        if (first_chain >= 0 && first_over < 0 && row.time.count() > first_chain) {
            growing = growing && y > previous;
        }
        if (p > p_cr && first_over < 0) {
            first_over = row.time.count();
            std::cout << "imperfect column: window " << first_chain << " to " << first_over << " ms, midspan "
                      << previous << " m at the last row before the collapse (" << previous / delta_0 << " delta_0)\n";
        }
        previous = y;
    }
    CHECK(p_chain / p_cr == Catch::Approx(0.9872148307666581).epsilon(1e-12));
    CHECK(first_chain > 0);
    CHECK(first_chain < first_over);
    CHECK(growing);
    CHECK(first_over == 503);
    REQUIRE(r.trace->requests.size() == 8);
    for (std::size_t j = 0; j < 8; ++j) {
        CHECK(r.trace->request_times[j].count() == 503);
    }
    std::cout << "imperfect column: peak stress " << r.trace->peak_stress[0] << " Pa against P_cr / A " << p_cr / 1e-4
              << " Pa\n";
    CHECK(r.trace->peak_stress[0] > p_cr / 1e-4);
}

TEST_CASE("no collapse before the evaluation start, for a flagged member or without the entry", "[INT-029][TST-044]") {
    SECTION("the crossing before the evaluation start issues nothing (ruling 72)") {
        const Result r = run_native(column_doc(), column_limits(residual), column_load, 800, kernel::SimTime{600});
        CHECK(r.trace->requests.empty());
        CHECK(model_changes(r).empty());
    }
    SECTION("a member the engine flags not valid issues nothing (ruling 75)") {
        const Result r = run_native(column_doc(), column_limits(residual), column_load, 800, kernel::SimTime{0},
                                    std::make_shared<AlwaysFlagged>());
        CHECK(r.trace->requests.empty());
        CHECK(model_changes(r).empty());
    }
    SECTION("without the entry the party publishes no requests") {
        const integrity::IntegrityParty party(column_limits(std::nullopt), integrity::IntegrityPartyConfig{});
        CHECK(party.published().empty());
        const integrity::IntegrityParty on(column_limits(residual), integrity::IntegrityPartyConfig{});
        REQUIRE(on.published().size() == 1);
        CHECK(on.published()[0] == "integrity.model_requests");
    }
}

TEST_CASE("tension never collapses a member and compression equal to P_cr does not", "[INT-029]") {
    integrity::Limits limits = column_limits(residual);
    limits.members[0].nodes.reset();
    limits.bodies.reset();
    const double critical = integrity::critical_load(limits.members[0]);
    auto with_axial = [](double start_x) {
        return [start_x](double /*t*/) {
            kernel::PhysicsOutputs out;
            kernel::MemberEndLoads loads;
            loads.start.force = {start_x, 0.0, 0.0};
            loads.end.force = {-start_x, 0.0, 0.0};
            out.members.push_back(loads);
            return out;
        };
    };
    auto requests = [&](std::function<kernel::PhysicsOutputs(double)> load) {
        kernel::CoSimKernel k{kernel::RunConfig{}};
        k.register_party(std::make_unique<OutputSource>(std::move(load)));
        auto trace = std::make_shared<integrity::IntegrityTrace>();
        k.register_party(std::make_unique<integrity::IntegrityParty>(limits, integrity::IntegrityPartyConfig{}, trace));
        kernel::InMemoryRecorderSink sink;
        static_cast<void>(k.run(kernel::EndCondition{kernel::Seconds(10, 1000), {}}, sink));
        return trace->requests.size();
    };
    CHECK(requests(with_axial(-10.0 * critical)) == 0);
    CHECK(requests(with_axial(critical)) == 0);
    CHECK(requests(with_axial(std::nextafter(critical, 2.0 * critical))) == 8);
}

// ===== Fastener break (INT-030) ==========================================

namespace {

// A 2 kg block welded to a fixed post (the payload weld, critically damped at 1 kHz: k = m w^2, w = 2 pi 1000), gravity
// -y, pulled along +x by F(t) = F_c t / t_b (held at F(t_hold) from t_hold on). Breaking load B = 100 N; the load is
// the weld force magnitude, sqrt(F^2 + (m g)^2) at rest, so B is reached at F_c = sqrt(B^2 - (m g)^2).
constexpr double block = 2.0;
constexpr double g = 9.81;
constexpr double breaking = 100.0;
const double f_c = std::sqrt(breaking * breaking - (block * g) * (block * g));
// The applied pull crosses F_c halfway between ticks 400 and 401 (margin 1.2e-3 of B either side).
constexpr double t_b = 0.4005;
constexpr double t_hold = 0.41;
const double w = 2.0 * std::numbers::pi * 1000.0;

std::string block_doc() {
    return R"({"format": "mechsim-native-1", "elements": ["body", "joint.fixed", "joint.free"], )"
           R"("gravity": [0, -9.81, 0], )" +
           config_json + R"(, "bodies": [)" + body_json("post", "fixed", 1.0) + ", " +
           body_json("block", "free", block) +
           R"(], "neutral_bodies": 2, "constraints": [], "members": [], "transmissions": [], "ropes": [], )"
           R"("contact": null, "payloads": [{"body": 1, "carrier": 0}], "rope_payloads": [], "starts": []})";
}

integrity::Limits block_limits(bool breakable) {
    integrity::Limits out;
    integrity::FasteningLimits f;
    f.name = "block_bolts";
    f.joint = 1;
    f.load_limit = 1e9;
    f.weld = 1;
    if (breakable) {
        f.breaking_load = breaking;
    }
    out.fastenings.push_back(f);
    return out;
}

std::vector<kernel::BodyWrench> pull(double t) {
    double f = f_c * t / t_b;
    if (t >= t_hold) {
        f = f_c * t_hold / t_b;
    }
    return {kernel::BodyWrench{1, kernel::Wrench{{0.0, 0.0, 0.0}, {f, 0.0, 0.0}}}};
}

double load_of(const kernel::TickRecord& row) {
    const kernel::Vec3& f = row.physics.payloads.at(0).force;
    return std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
}

}  // namespace

TEST_CASE("a breakable fastening releases its weld at the first tick its load passes the breaking load",
          "[INT-030][ENG-035][PHY-008]") {
    // Under the slow ramp the welded block's acceleration is zero once the start transient has decayed (critically
    // damped at 1 kHz, backward Euler: gone in a few ticks), so the weld force balances the step's applied pull and
    // gravity exactly. The pull published at tick n acts in the step from (n + 1) h (as for the column), and the
    // engine records the weld force at the step's start state (core/engine/CLAUDE.md: payload and contact outputs at
    // the step's start), the equilibrium of the step before: the row stamped (n + 3) h records
    // sqrt(F(n h)^2 + (m g)^2). F(0.400) < F_c < F(0.401), so the first row past B is 404 ms, and the release request
    // goes out in that row's tick.
    const Result r = run_native(block_doc(), block_limits(true), pull, 500);
    REQUIRE(r.report.outcome == kernel::RunOutcome::end_condition_met);
    std::int64_t first_over = -1;
    std::size_t release_row = 0;
    for (std::size_t n = 0; n < r.rows.size(); ++n) {
        if (load_of(r.rows[n]) > breaking && first_over < 0) {
            first_over = r.rows[n].time.count();
            release_row = n;
        }
    }
    std::cout << "fastener break: F_c " << f_c << " N, first recorded load past B at " << first_over << " ms\n";
    CHECK(first_over == 404);
    REQUIRE(r.trace->requests.size() == 1);
    CHECK(r.trace->requests[0].kind == kernel::ModelChangeKind::LoadReleased);
    CHECK(r.trace->requests[0].index == 1);
    CHECK(r.trace->request_times[0].count() == first_over);
    // The weld made at load is listed in the first row; the release once, in the row after the request (ruling 26).
    const std::vector<std::string> changes = model_changes(r);
    REQUIRE(changes.size() == 2);
    CHECK(changes[0] == "1 payload_attached payload 1 value 0");
    CHECK(changes[1] == std::to_string(first_over + 1) + " load_released payload 1 value 0");

    // Before the release the block stays within the weld's static compliance under the largest load it carried,
    // B / (m w^2) = 1.27e-6 m (the stated approximation; the critically damped weld does not overshoot).
    const kernel::Vec3 start = r.rows.front().physics.bodies.at(1).position;
    const double compliance = breaking / (block * w * w);
    for (std::size_t n = 0; n <= release_row; ++n) {
        const kernel::Vec3& p = r.rows[n].physics.bodies.at(1).position;
        const double dx = p[0] - start[0];
        const double dy = p[1] - start[1];
        const double dz = p[2] - start[2];
        CHECK(std::sqrt(dx * dx + dy * dy + dz * dz) <= compliance * (1.0 + 1e-9));
    }

    // Released and past t_hold the block is a free body under a constant pull and gravity, a = (F + m g) / m. The
    // engine's semi-implicit Euler step v' = v + h a, x' = x + h v' gives x_k = x_0 + k h v_0 + h^2 a k (k + 1) / 2.
    std::size_t n0 = 0;
    for (std::size_t n = 0; n < r.rows.size(); ++n) {
        if (r.rows[n].time.count() == 420) {
            n0 = n;
        }
    }
    REQUIRE(n0 > release_row + 1);
    const double hold = f_c * t_hold / t_b;
    const std::array<double, 3> a{hold / block, -g, 0.0};
    const kernel::BodyState& s0 = r.rows[n0].physics.bodies.at(1);
    for (int k = 1; k <= 10; ++k) {
        const kernel::BodyState& sk = r.rows[n0 + static_cast<std::size_t>(k)].physics.bodies.at(1);
        for (std::size_t i = 0; i < 3; ++i) {
            const auto steps = static_cast<double>(k);
            const double expected =
                s0.position[i] + steps * h * s0.linear_velocity[i] + h * h * a.at(i) * steps * (steps + 1.0) / 2.0;
            CHECK_THAT(sk.position[i], WithinAbs(expected, 1e-12));
        }
    }
    CHECK(r.rows.back().physics.payloads.at(0).attached == false);
}

TEST_CASE(
    "no break at the breaking load exactly, before the evaluation start, for a flagged mount or without the "
    "entry",
    "[INT-030][TST-044]") {
    auto weld_load = [](double magnitude) {
        return [magnitude](double /*t*/) {
            kernel::PhysicsOutputs out;
            kernel::PayloadState p;
            p.body = 1;
            p.carrier = 0;
            p.attached = true;
            p.force = {magnitude, 0.0, 0.0};
            out.payloads.push_back(p);
            return out;
        };
    };
    auto requests = [](integrity::Limits limits, std::function<kernel::PhysicsOutputs(double)> load,
                       kernel::SimTime from = kernel::SimTime{0}) {
        kernel::CoSimKernel k{kernel::RunConfig{}};
        k.register_party(std::make_unique<OutputSource>(std::move(load)));
        auto trace = std::make_shared<integrity::IntegrityTrace>();
        integrity::IntegrityPartyConfig config;
        config.evaluate_from = from;
        k.register_party(std::make_unique<integrity::IntegrityParty>(std::move(limits), config, trace));
        kernel::InMemoryRecorderSink sink;
        static_cast<void>(k.run(kernel::EndCondition{kernel::Seconds(10, 1000), {}}, sink));
        return trace->requests;
    };
    CHECK(requests(block_limits(true), weld_load(breaking)).empty());
    const std::vector<kernel::ModelChangeRequest> over =
        requests(block_limits(true), weld_load(std::nextafter(breaking, 2.0 * breaking)));
    REQUIRE(over.size() == 1);
    CHECK(over[0].index == 1);
    CHECK(requests(block_limits(true), weld_load(2.0 * breaking), kernel::SimTime{20}).empty());
    CHECK(requests(block_limits(false), weld_load(2.0 * breaking)).empty());
    SECTION("two breakable fastenings holding one weld release it once") {
        integrity::Limits limits = block_limits(true);
        integrity::FasteningLimits second = limits.fastenings[0];
        second.name = "block_mount";
        limits.fastenings.push_back(second);
        CHECK(requests(limits, weld_load(2.0 * breaking)).size() == 1);
    }
    SECTION("a mount holding a flagged member issues nothing (ruling 75)") {
        integrity::Limits limits = block_limits(true);
        integrity::MemberLimits m = column_limits(residual).members[0];
        m.nodes.reset();
        limits.members.push_back(m);
        limits.fastenings[0].member = 0;
        kernel::CoSimKernel k{kernel::RunConfig{}};
        k.register_party(std::make_unique<OutputSource>([&](double t) {
            kernel::PhysicsOutputs out = weld_load(2.0 * breaking)(t);
            out.members.emplace_back();
            return out;
        }));
        auto trace = std::make_shared<integrity::IntegrityTrace>();
        auto party = std::make_unique<integrity::IntegrityParty>(limits, integrity::IntegrityPartyConfig{}, trace);
        party->watch_validity(std::make_shared<AlwaysFlagged>());
        k.register_party(std::move(party));
        kernel::InMemoryRecorderSink sink;
        static_cast<void>(k.run(kernel::EndCondition{kernel::Seconds(10, 1000), {}}, sink));
        CHECK(trace->requests.empty());
    }
    SECTION("a weld the physics outputs do not hold is an error") {
        kernel::CoSimKernel k{kernel::RunConfig{}};
        k.register_party(std::make_unique<OutputSource>([](double /*t*/) { return kernel::PhysicsOutputs{}; }));
        k.register_party(
            std::make_unique<integrity::IntegrityParty>(block_limits(true), integrity::IntegrityPartyConfig{}));
        kernel::InMemoryRecorderSink sink;
        const kernel::RunReport report = k.run(kernel::EndCondition{kernel::Seconds(10, 1000), {}}, sink);
        CHECK(report.outcome != kernel::RunOutcome::end_condition_met);
        REQUIRE(report.fault.has_value());
        if (report.fault.has_value()) {
            CHECK(report.fault.value().cause().find("no weld of body 1") != std::string::npos);
        }
    }
}

// ===== Limits table (INT-029, INT-030) ===================================

namespace {

std::string table(const std::string& checks_extra, const std::string& fastening) {
    return R"({"format": "mechsim-integrity-limits-1", "minimum_safety_factor": 1.5, "checks": {"stress": false, )"
           R"("buckling": false, "deflection": false, "fastener": false, "yield_offset": false)" +
           checks_extra + R"(}, "members": [], "fastenings": [)" + fastening + "]}";
}

}  // namespace

TEST_CASE("the limits table carries buckling collapse and breakable fastenings", "[INT-029][INT-030]") {
    const integrity::Limits off = integrity::parse_limits(table("", ""));
    CHECK_FALSE(off.buckling_collapse.has_value());
    CHECK_FALSE(integrity::parse_limits(table(R"(, "buckling_collapse": null)", "")).buckling_collapse.has_value());
    CHECK(integrity::parse_limits(table(R"(, "buckling_collapse": 0.25)", "")).buckling_collapse ==
          std::optional<double>(0.25));
    CHECK_THROWS_AS(integrity::parse_limits(table(R"(, "buckling_collapse": 0)", "")), integrity::LimitsError);
    CHECK_THROWS_AS(integrity::parse_limits(table(R"(, "buckling_collapse": 1)", "")), integrity::LimitsError);
    CHECK_THROWS_AS(integrity::parse_limits(table(R"(, "buckling_collapse": true)", "")), integrity::LimitsError);

    const integrity::Limits rated =
        integrity::parse_limits(table("", R"({"name": "a", "joint": 1, "load_limit": 5, "member": null})"));
    CHECK_FALSE(rated.fastenings[0].weld.has_value());
    CHECK_FALSE(rated.fastenings[0].breaking_load.has_value());
    const integrity::Limits breakable = integrity::parse_limits(
        table("", R"({"name": "a", "joint": 1, "load_limit": null, "member": null, "weld": 1, "breaking_load": 80})"));
    CHECK(std::isinf(breakable.fastenings[0].load_limit));
    CHECK(breakable.fastenings[0].weld == std::optional<std::size_t>(1));
    CHECK(breakable.fastenings[0].breaking_load == std::optional<double>(80.0));
    CHECK_THROWS_AS(integrity::parse_limits(table(
                        "", R"({"name": "a", "joint": 1, "load_limit": 5, "member": null, "breaking_load": 80})")),
                    integrity::LimitsError);
    CHECK_THROWS_AS(
        integrity::parse_limits(table("", R"({"name": "a", "joint": 1, "load_limit": null, "member": null})")),
        integrity::LimitsError);
    CHECK_THROWS_AS(
        integrity::parse_limits(
            table("", R"({"name": "a", "joint": 1, "load_limit": 5, "member": null, "weld": 1, "breaking_load": 0})")),
        integrity::LimitsError);
}

TEST_CASE("a breaking load with no weld to release ends the run naming the fastening", "[INT-030]") {
    // parse_limits refuses the pair; a Limits built in code reaches the party, which must not skip the break silently
    // (invariant 7): the first tick past the breaking load throws LimitsError, the kernel's run error.
    integrity::Limits limits = block_limits(true);
    limits.fastenings[0].weld.reset();
    limits.fastenings[0].joint = 0;
    auto over = [](double /*t*/) {
        kernel::PhysicsOutputs out;
        kernel::JointForce joint;
        joint.reaction.force = {0.0, 2.0 * breaking, 0.0};
        out.joints.push_back(joint);
        return out;
    };
    kernel::CoSimKernel k{kernel::RunConfig{}};
    k.register_party(std::make_unique<OutputSource>(over));
    auto trace = std::make_shared<integrity::IntegrityTrace>();
    k.register_party(std::make_unique<integrity::IntegrityParty>(limits, integrity::IntegrityPartyConfig{}, trace));
    kernel::InMemoryRecorderSink sink;
    const kernel::RunReport report = k.run(kernel::EndCondition{kernel::Seconds(10, 1000), {}}, sink);
    REQUIRE(report.outcome == kernel::RunOutcome::run_error);
    std::string cause;
    if (report.fault.has_value()) {
        cause = report.fault.value().cause();
    }
    CHECK_THAT(cause, Catch::Matchers::ContainsSubstring("block_bolts"));
    CHECK(trace->requests.empty());
}
