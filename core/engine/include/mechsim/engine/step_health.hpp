#pragma once

namespace mechsim::engine {

struct StepHealth {
    double max_constraint_drift = 0.0;  // m or rad; max constraint error after projection, 0 without constraints
    bool converged = true;              // false never returns; non-convergence throws instead
    int iterations = 0;                 // constraint solver sweeps this step, 0 without constraints
    double time = 0.0;                  // simulated time at the end of the step, s
    double step = 0.0;                  // step length used, s
    // generalized_alpha (ENG-055): 1 when this step restarted the scheme (a state that is neither the last step's
    // end nor its start, after a first step), else 0; always 0 on backward_euler
    // (MultibodyProvider::step sums it over its rope and efficiency passes)
    int scheme_restarts = 0;
    // generalized_alpha (brief M4-E12b): coupled unilateral solves this step (0 when no unilateral element was
    // active: the smooth step stood), and the two-cycles whose rows were held with their spring alone (ruling 89)
    int unilateral_passes = 0;
    int unilateral_two_cycles = 0;
    // generalized_alpha (brief M4-E12b-fix5): the coupled solves taken after the bias correction changed the set
    // (included in unilateral_passes; 0 when the set read at the corrected end agreed)
    int unilateral_corrected_passes = 0;
    // generalized_alpha (brief M4-E12b2): 1 when the step took the start rule's a because an element changed class
    // at its start (a rope segment between the smooth class and a row), else 0; not a restart
    int class_changes = 0;
    // Brief M5-E17 (ENG-055 U37): iterations of the tier's smooth step beyond its first solve (0 without an iterated
    // smooth force).
    int smooth_iterations = 0;
    // both tiers (ENG-056, brief M4-E12b2 Part C): 1 when MultibodyProvider::step re-solved the step with E10's loss
    // torque (transmission.hpp (iv)), else 0; at most one re-solve per step
    int efficiency_resolves = 0;
};

}  // namespace mechsim::engine
