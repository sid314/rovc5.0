#pragma once

namespace rovc {

class DepthController {
  private:
    double kp_;
    double kd_;
    double ki_;
    double integral = 0;
    double integral_limit = 3;

  public:
    DepthController(double kp, double kd, double ki) : kp_(kp), kd_(kd), ki_(ki) {}

    double update(double current_depth, double desired_depth, double depth_rate, double dt);
    void reset();
};

} // namespace rovc
