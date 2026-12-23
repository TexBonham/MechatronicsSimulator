#include "mechsim/engine/joint_backlash.hpp"

namespace mechsim::engine {

DriveFlank drive_flank(double lead, double backlash) {
    const double half = 0.5 * backlash;
    if (lead >= half) {
        return DriveFlank{1.0, lead - half};
    }
    if (lead <= -half) {
        return DriveFlank{-1.0, -lead - half};
    }
    return DriveFlank{};
}

double flank_force(const DriveFlank& flank, double rate, double stiffness, double damping) {
    if (flank.side == 0.0) {
        return 0.0;
    }
    return (stiffness * (flank.side * flank.depth)) - (damping * rate);
}

double drive_force(double lead, double rate, double stiffness, double damping, double backlash) {
    const DriveFlank flank = drive_flank(lead, backlash);
    const double force = flank_force(flank, rate, stiffness, damping);
    if (flank.side * force > 0.0) {
        return force;
    }
    return 0.0;
}

}  // namespace mechsim::engine
