#pragma once

#include "rovc_control/types.hpp"

namespace rovc {

class AttitudeController {
  private:
    // Acually should be 3x3 matrix but since off diagonal elements are 0 so wtv
    Vector3 kp_;
    Vector3 kd_;
    Vector3 ki_;
    Vector3 kaw_;
    Vector3 integral = Vector3::Zero();
    Vector3 integral_limit_;

  public:
    AttitudeController() = default;
    AttitudeController(const Vector3& kp, const Vector3& ki, const Vector3& kd,
                       const Vector3& kaw, const Vector3& integral_limit = Vector3::Constant(1.0))
        : kp_(kp), kd_(kd), ki_(ki), kaw_(kaw), integral_limit_(integral_limit) {}
    Vector3 orientationError(const Quaternion& current, const Quaternion& desired) const;
    Vector3 update(const Quaternion& current, const Quaternion& desired,
                   const Vector3& angular_velocity, double dt);
    void applyAntiWindup(const Vector3& residual, double dt);
    void reset();
};

} // namespace rovc
