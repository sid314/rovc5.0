#include "rovc_control/motor_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
using namespace std;

namespace rovc {

double MotorModel::forceToCommand(double f) const {
    return clamp(copysign(sqrt(abs(f) / MotorModel::max_thrust_), f), -1.0, 1.0);
}

double MotorModel::commandToForce(double c) const { return MotorModel::max_thrust_ * c * abs(c); }
MotorCommands MotorModel::forcesToCommands(const ThrusterForces& f) const {

    return f.unaryExpr([this](double x) { return forceToCommand(x); });
}

} // namespace rovc
