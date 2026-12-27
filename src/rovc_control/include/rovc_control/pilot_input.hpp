#pragma once

namespace rovc {

struct PilotInput {
    double surge = 0.0;
    double sway = 0.0;
    double heave = 0.0;

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;

    bool arm = false;
    bool disarm = false;
    bool level = false;
};

} // namespace rovc
