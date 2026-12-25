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
constexpr double eng_034_event_units = 4.0;          // units of 2^-52 of 1 m times k
constexpr double eng_042_critical_load = 0.05;       // relative to Euler's load
constexpr double eng_047_release_peak = 0.02;        // relative to backward Euler's step response
constexpr double eng_047_snap_offset = 0.01;         // the limit's distance from the peak, relative
constexpr double eng_047_force = 1e-9;               // of the load's weight, or of the peak in a closed form
constexpr double eng_047_energy = 1e-12;             // J a step, a chain on the vertical
constexpr double eng_047_arc = 1e-14;                // of the ends' distance from the origin, beside their arcs
constexpr double eng_047_round_off_units = 64.0;     // units of 2^-53 of what a pull or an energy is read from
constexpr double eng_047_fall_units = 2.0;           // units of 2^-53 of a fallen end's place, a step

}  // namespace mechsim::engine::test::spec_tolerance
