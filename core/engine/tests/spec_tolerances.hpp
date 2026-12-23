#pragma once

// Tolerances stated in docs/spec/eng.md, one constant per value, named by requirement ID. To change one, edit the
// row's Tolerance cell and the constant here (docs/spec/README.md, "Changing a tolerance");
// tests/invariant/test_spec_tolerances.py fails while the two differ.
namespace mechsim::engine::test::spec_tolerance {

constexpr double eng_019_depth = 1e-9;               // m
constexpr double eng_019_normal = 1e-6;              // rad
constexpr double eng_019_closed_form = 1e-12;        // manifold points (m), depths (m) and weights
constexpr double eng_021_penetration = 0.01;         // relative, at rest and against a hard stop
constexpr double eng_021_rest_motion = 1e-6;         // m, after 1 s
constexpr double eng_021_slide_acceleration = 0.01;  // relative
constexpr double eng_042_critical_load = 0.05;       // relative to Euler's load

}  // namespace mechsim::engine::test::spec_tolerance
