#pragma once

namespace rovc {

class DepthController {
  private:
    double kp_;
    double kd_;
    double ki_;
    double kaw_;
    double integral = 0;
    double integral_limit;

  public:
    double update(double current_depth, double desired_depth, double depth_rate, double dt);
    DepthController() = default;
    DepthController(double kp, double ki, double kd, double kaw, double integral_limit = 3.0)
        : kp_(kp), kd_(kd), ki_(ki), kaw_(kaw), integral_limit(integral_limit) {}
    void applyAntiWindup(double residual, double dt);
    void reset();
};

} // namespace rovc
