#include "rovc_control/thruster_allocator.hpp"

namespace rovc {

ThrusterForces ThrusterAllocator::allocate(const Wrench& tau) const { return B_inv_ * tau; }

Wrench ThrusterAllocator::computeWrench(const ThrusterForces& F) const { return B_ * F; }

ThrusterForces ThrusterAllocator::saturate(const ThrusterForces& F) const {
    double peak = F.cwiseAbs().maxCoeff();
    if (peak > max_thrust_) {

        double scale = max_thrust_ / peak;
        return F * scale;
    }
    return F;
}
} // namespace rovc
