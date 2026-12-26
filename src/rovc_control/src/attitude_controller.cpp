#include "rovc_control/attitude_controller.hpp"
#include "rovc_control/types.hpp"
#include <cmath>

namespace rovc {

Vector3 AttitudeController::orientationError(const Quaternion& current,
                                             const Quaternion& desired) const {
    auto quart_error = current.inverse() * desired;
    quart_error.normalize();
    if (quart_error.w() < 0) {
        quart_error.coeffs() *= -1.0;
    }
    auto v = Vector3(quart_error.x(), quart_error.y(), quart_error.z());
    auto v_norm = v.norm();
    if (v_norm < 1e-8) {
        return 2.0 * v;
    }
    return 2.0 * atan2(v_norm, quart_error.w()) * v / v_norm;
}
Vector3 AttitudeController::update(const Quaternion& current, const Quaternion& desired,
                                   const Vector3& angular_velocity, double dt) {
    auto err = orientationError(current, desired);

    integral += err * dt;
    integral = integral.cwiseMin(integral_limit_).cwiseMax(-integral_limit_);

    auto prop_correction = err.cwiseProduct(kp_);
    auto der_correction = angular_velocity.cwiseProduct(kd_);
    auto int_correction = integral.cwiseProduct(ki_);

    return prop_correction + int_correction - der_correction;
}
void AttitudeController::reset() { integral.setZero(); }
void AttitudeController::applyAntiWindup(const Vector3& residual, double dt) {
    for (int i = 0; i < 3; ++i) {
        if (ki_(i) == 0.0) {
            continue;
        }

        integral(i) += (kaw_(i) / ki_(i)) * residual(i) * dt;
    }
    integral = integral.cwiseMin(integral_limit_).cwiseMax(-integral_limit_);
}

} // namespace rovc
