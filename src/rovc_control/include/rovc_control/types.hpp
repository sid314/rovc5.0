#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace rovc {

using AllocationMatrix = Eigen::Matrix<double, 6, 8>;
using AllocationInverse = Eigen::Matrix<double, 8, 6>;
using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Quaternion = Eigen::Quaterniond;
using Wrench = Eigen::Matrix<double, 6, 1>;
using ThrusterForces = Eigen::Matrix<double, 8, 1>;
using MotorCommands = Eigen::Matrix<double, 8, 1>;

} // namespace rovc
