#include "rovc_control/depth_controller.hpp"
#include <algorithm>

namespace rovc {
double DepthController::update(double current_depth, double desired_depth, double depth_rate,
                               double dt) {

    auto err = desired_depth - current_depth;

    integral += err * dt;
    integral = std::clamp(integral, -integral_limit, integral_limit);

    auto prop_correction = err * kp_;
    auto der_correction = depth_rate * kd_;
    auto int_correction = integral * ki_;
    return prop_correction + int_correction - der_correction;
}
void DepthController::reset() { integral = 0.0; }
void DepthController::applyAntiWindup(double residual, double dt) {
    if (ki_ == 0) {
        return;
    }
    integral += (kaw_ / ki_) * residual * dt;
    integral = std::clamp(integral, -integral_limit, integral_limit);
}

} // namespace rovc
