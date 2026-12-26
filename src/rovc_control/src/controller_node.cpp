#include "rovc_control/attitude_controller.hpp"
#include "rovc_control/depth_controller.hpp"
#include "rovc_control/motor_model.hpp"
#include "rovc_control/thruster_allocator.hpp"
#include "rovc_control/types.hpp"
#include "rovc_control/vehicle_config.hpp"
#include "rovc_control/vehicle_state.hpp"
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/float64_multi_array.hpp>
namespace rovc {

class ControllerNode : public rclcpp::Node {
  private:
    std::optional<rclcpp::Time> previous_time_;

    using Odometry = nav_msgs::msg::Odometry;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;

    using Float64MultiArray = std_msgs::msg::Float64MultiArray;
    rclcpp::Publisher<Float64MultiArray>::SharedPtr thruster_pub_;

    VehicleState state_;
    ThrusterAllocator allocator_;
    MotorModel motor_model_;

    AttitudeController attitude_controller_;
    DepthController depth_controller_;
    double desired_depth_ = 20.0;

    Quaternion desired_orientation_ = Quaternion::Identity();

    void controlUpdate(double dt) {

        Wrench tau = Wrench::Zero();
        Vector3 torque = attitude_controller_.update(state_.orientation, desired_orientation_,
                                                     state_.angular_velocity, dt);
        tau.tail<3>() = torque;
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 500,
            "Torque: [%.4f, %.4f, %.4f] Nm | Angular velocity: [%.4f, %.4f, %.4f] rad/s",
            torque.x(), torque.y(), torque.z(), state_.angular_velocity.x(),
            state_.angular_velocity.y(), state_.angular_velocity.z());

        double depth_force =
            depth_controller_.update(state_.depth(), desired_depth_, state_.depthRate(), dt);
        Vector3 world_force(0.0, 0.0, depth_force);
        Vector3 body_force = state_.orientation.conjugate() * world_force;

        tau.head<3>() = body_force;
        auto forces = allocator_.allocate(tau);
        auto sat_forces = allocator_.saturate(forces);
        Wrench allocated_tau = allocator_.computeWrench(sat_forces);
        Wrench residual = allocated_tau - tau;
        Vector3 force_residual = residual.head<3>();
        Vector3 torque_residual = residual.tail<3>();
        double depth_residual = (state_.orientation * force_residual).z();

        RCLCPP_INFO_STREAM_THROTTLE(get_logger(), *get_clock(), 500,
                                    "\nRequested: " << tau.transpose()
                                                    << "\nAllocated: " << allocated_tau.transpose()
                                                    << "\nResidual:  " << residual.transpose());

        attitude_controller_.applyAntiWindup(torque_residual, dt);
        depth_controller_.applyAntiWindup(depth_residual, dt);
        auto commands = motor_model_.forcesToCommands(sat_forces);
        publishCommands(commands);
    }

    void odometryCallback(const Odometry::ConstSharedPtr& msg) {
        const auto& pose = msg->pose.pose;
        const auto& twist = msg->twist.twist;
        state_.position = Vector3(pose.position.x, pose.position.y, pose.position.z);
        state_.orientation = Quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                                        pose.orientation.z);
        state_.orientation.normalize();
        state_.linear_velocity = Vector3(twist.linear.x, twist.linear.y, twist.linear.z);
        state_.angular_velocity = Vector3(twist.angular.x, twist.angular.y, twist.angular.z);
        const rclcpp::Time current_time(msg->header.stamp);
        if (!previous_time_) {
            previous_time_ = current_time;
            return;
        }
        const double dt = (current_time - *previous_time_).seconds();
        previous_time_ = current_time;
        if (dt <= 0.0 || dt > 0.1) {
            return;
        }
        controlUpdate(dt);
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Depth: %.3f m | Depth rate: %.3f m/s | Quaternion norm: %.6f | dt: %.6f s",
            state_.depth(), state_.depthRate(), state_.orientation.norm(), dt);
    }

    void publishCommands(const MotorCommands& commands) {
        Float64MultiArray msg;
        msg.data.assign(commands.data(), commands.data() + commands.size());
        thruster_pub_->publish(msg);
    }

  public:
    // Gains are placeholders
    ControllerNode()
        : rclcpp::Node("rovc_controller"), allocator_(config::B, config::B_inv, config::max_thrust),
          motor_model_(config::max_thrust),
          attitude_controller_(Vector3(25.0, 25.0, 25.0), Vector3(5.0, 5.0, 5.0),
                               Vector3(5.0, 5.0, 5.0), Vector3(1.0, 1.0, 1.0)),
          depth_controller_(50.0, 10.0, 50.0, 1.0) {

        odom_sub_ = create_subscription<Odometry>(
            "/rovc/odometry", rclcpp::QoS(1),
            [this](const Odometry::ConstSharedPtr& msg) { odometryCallback(msg); });

        thruster_pub_ = create_publisher<Float64MultiArray>("/rovc/thrusters", rclcpp::QoS(1));
        desired_orientation_ = Eigen::AngleAxisd(M_PI / 6.0, Vector3::UnitZ()) *
                               Eigen::AngleAxisd(M_PI / 12.0, Vector3::UnitY()) *
                               Eigen::AngleAxisd(M_PI / 12.0, Vector3::UnitX());
        RCLCPP_INFO(get_logger(), "Controller initialized");
    }
};
} // namespace rovc
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rovc::ControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
