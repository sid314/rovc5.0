#pragma once

#include "rovc_control/types.hpp"
namespace rovc {

class ThrusterAllocator {

  private:
    AllocationMatrix B_;
    AllocationInverse B_inv_;
    double max_thrust_;

  public:
    ThrusterAllocator(const AllocationMatrix& B, const AllocationInverse& B_inv, double fmax)
        : B_(B), B_inv_(B_inv), max_thrust_(fmax) {}
    ThrusterForces allocate(const Wrench& tau) const;
    Wrench computeWrench(const ThrusterForces& F) const;
    ThrusterForces saturate(const ThrusterForces& F) const;
};
} // namespace rovc
