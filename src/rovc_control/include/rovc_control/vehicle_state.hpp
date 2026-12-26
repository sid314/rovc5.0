#pragma once

#include "rovc_control/types.hpp"

namespace rovc {

struct VehicleState {
    Vector3 position = Vector3::Zero();
    Quaternion orientation = Quaternion::Identity();
    Vector3 linear_velocity = Vector3::Zero();
    Vector3 angular_velocity = Vector3::Zero();

    double depth() const { return position.z(); }

    double depthRate() const { return (orientation * linear_velocity).z(); }
};

} // namespace rovc
