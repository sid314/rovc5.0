#pragma once

namespace rovc {

class DepthController {
  private:
    double kp_;
    double kd_;
    double ki_;
    double kaw_;
    double integral = 0;
    double integral_limit = 3;

  public:
    double update(double current_depth, double desired_depth, double depth_rate, double dt);
    DepthController(double kp, double ki, double kd, double kaw)
        : kp_(kp), kd_(kd), ki_(ki), kaw_(kaw) {}
    void applyAntiWindup(double residual, double dt);
    void reset();
};

} // namespace rovc
