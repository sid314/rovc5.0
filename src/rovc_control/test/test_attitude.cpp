// pure slop

#include "rovc_control/attitude_controller.hpp"
#include "rovc_control/types.hpp"

#include <cmath>
#include <iostream>
#include <string>

using namespace rovc;

constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / M_PI;

Quaternion rotation(double degrees, const Vector3& axis) {
    return Quaternion(Eigen::AngleAxisd(degrees * DEG_TO_RAD, axis));
}

bool runTest(const std::string& name, const AttitudeController& controller,
             const Quaternion& current, const Quaternion& desired, const Vector3& expected) {

    const Vector3 error = controller.orientationError(current, desired);
    const Vector3 error_deg = error * RAD_TO_DEG;

    const double difference = (error_deg - expected).norm();
    const bool passed = difference < 1e-8;

    std::cout << "Test: " << name << '\n';
    std::cout << "Expected (deg): " << expected.transpose() << '\n';
    std::cout << "Actual   (deg): " << error_deg.transpose() << '\n';
    std::cout << "Error    (rad): " << error.transpose() << '\n';
    std::cout << "Difference: " << difference << '\n';
    std::cout << "Result: " << (passed ? "PASS" : "FAIL") << "\n\n";

    return passed;
}

int main() {
    AttitudeController controller(Vector3(5.0, 5.0, 25.0), Vector3(0.0, 0.0, 5.0),
                                  Vector3(5.0, 5.0, 5.0), Vector3(1.0, 1.0, 1.0));
    const Quaternion identity = Quaternion::Identity();

    const Vector3 X = Vector3::UnitX();
    const Vector3 Y = Vector3::UnitY();
    const Vector3 Z = Vector3::UnitZ();

    int passed = 0;
    int total = 0;

    auto test = [&](const std::string& name, const Quaternion& current, const Quaternion& desired,
                    const Vector3& expected) {
        ++total;
        if (runTest(name, controller, current, desired, expected)) {
            ++passed;
        }
    };

    // Test 1: Zero orientation error
    test("Identity", identity, identity, Vector3(0, 0, 0));

    // Test 2: Correct positive roll
    test("Roll correction", rotation(30, X), identity, Vector3(-30, 0, 0));

    // Test 3: Desired pitch
    test("Positive pitch", identity, rotation(45, Y), Vector3(0, 45, 0));

    // Test 4: Desired yaw
    test("Positive yaw", identity, rotation(90, Z), Vector3(0, 0, 90));

    // Test 5: Negative roll
    test("Negative roll", identity, rotation(-60, X), Vector3(-60, 0, 0));

    // Test 6: Heading wraparound
    test("Yaw +179 to -179", rotation(179, Z), rotation(-179, Z), Vector3(0, 0, 2));

    // Test 7: Reverse heading wraparound
    test("Yaw -179 to +179", rotation(-179, Z), rotation(179, Z), Vector3(0, 0, -2));

    // Test 8: Identical nonzero orientations
    test("Identical orientations", rotation(75, Y), rotation(75, Y), Vector3::Zero());

    // Test 9: Quaternion double-cover property
    Quaternion q = rotation(45, X);
    Quaternion q_negative = q;
    q_negative.coeffs() *= -1.0;

    test("Equivalent quaternion signs", q, q_negative, Vector3::Zero());

    // Test 10: Small-angle approximation
    test("Very small rotation", identity, rotation(1e-7, X), Vector3(1e-7, 0, 0));

    // Test 11: Body-frame rotation with existing yaw
    Quaternion current = rotation(90, Z);
    Quaternion desired = current * rotation(30, X);

    test("Body-frame roll after yaw", current, desired, Vector3(30, 0, 0));

    // Test 12: Rotation about an arbitrary axis
    Vector3 axis = Vector3(1, 2, 3).normalized();

    test("Arbitrary rotation axis", identity, rotation(60, axis), 60.0 * axis);

    std::cout << "==============================\n";
    std::cout << "Passed: " << passed << "/" << total << '\n';
    std::cout << "==============================\n";

    return passed == total ? 0 : 1;
}
