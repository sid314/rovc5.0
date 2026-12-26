#pragma once

#include "rovc_control/types.hpp"

namespace rovc {

class MotorModel {
  private:
    double max_thrust_;

  public:
    explicit MotorModel(double max_thrust) : max_thrust_(max_thrust) {}

    double forceToCommand(double f) const;

    MotorCommands forcesToCommands(const ThrusterForces& f) const;

    double commandToForce(double c) const;
};

} // namespace rovc
