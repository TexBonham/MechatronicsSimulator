#include "mechsim/engine/joint_backlash.hpp"

namespace mechsim::engine {

DriveForce drive_force(double lead, double rate, double stiffness, double damping, double backlash) {
    const double half = 0.5 * backlash;
    DriveForce out;
    double deflection = 0.0;
    if (lead >= half) {
        deflection = lead - half;
        out.in_contact = true;
    } else if (lead <= -half) {
        deflection = lead + half;
        out.in_contact = true;
    }
    if (out.in_contact) {
        out.force = (stiffness * deflection) - (damping * rate);
    }
    return out;
}

}  // namespace mechsim::engine
