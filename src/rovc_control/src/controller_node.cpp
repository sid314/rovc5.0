#include "rovc_control/attitude_controller.hpp"
#include "rovc_control/depth_controller.hpp"
#include "rovc_control/motor_model.hpp"
#include "rovc_control/pilot_input.hpp"
#include "rovc_control/thruster_allocator.hpp"
#include "rovc_control/types.hpp"
#include "rovc_control/vehicle_config.hpp"
#include "rovc_control/vehicle_state.hpp"
#include <Eigen/src/Geometry/AngleAxis.h>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <vector>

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
    double desired_depth_;

    using Joy = sensor_msgs::msg::Joy;

    rclcpp::Subscription<Joy>::SharedPtr joy_sub_;

    PilotInput pilot_input_;

    Quaternion desired_orientation_ = Quaternion::Identity();

    bool armed_ = false;
    bool previous_arm_button_ = true;
    using Clock = std::chrono::steady_clock;

    std::optional<Clock::time_point> last_joy_time_;
    std::optional<Clock::time_point> last_odom_time_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    double max_surge_force_;
    double max_sway_force_;

    double max_depth_rate_;
    double min_depth_;
    double max_depth_;


    // TODO: Remove this constant too
    Vector3 max_angular_rate_;
    double stick_deadzone_;
    std::chrono::milliseconds joy_timeout_;
    std::chrono::milliseconds odom_timeout_;
    double max_dt_;

    bool previous_level_button_ = false;

    void returnToLevel() {
        Matrix3 R = state_.orientation.toRotationMatrix();

        double horizontal_norm = std::hypot(R(0, 0), R(1, 0));

        if (horizontal_norm < 1e-6) {
            RCLCPP_WARN(get_logger(), "Cannot determine heading");
            return;
        }

        double yaw = std::atan2(R(1, 0), R(0, 0));

        desired_orientation_ = Quaternion(Eigen::AngleAxisd(yaw, Vector3::UnitZ()));

        attitude_controller_.reset();

        RCLCPP_INFO(get_logger(), "Returning to level");
    }

    void updateSetpoints(double dt) {
        Vector3 angular_input = Vector3(pilot_input_.roll, pilot_input_.pitch, pilot_input_.yaw);
        Vector3 angular_velocity = angular_input.cwiseProduct(max_angular_rate_);
        Vector3 rotation_vec = angular_velocity * dt;
        double theta = rotation_vec.norm();
        if (theta > 1e-8) {
            Vector3 direction = rotation_vec / theta;

            Quaternion delta_q(Eigen::AngleAxisd(theta, direction));

            desired_orientation_ = desired_orientation_ * delta_q;
            desired_orientation_.normalize();
        }
        desired_depth_ += pilot_input_.heave * max_depth_rate_ * dt;
        desired_depth_ = std::clamp(desired_depth_, min_depth_, max_depth_);
    }

    void controlUpdate(double dt) {
        if (!armed_) {
            publishCommands(MotorCommands::Zero());
            return;
        }
        updateSetpoints(dt);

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

        body_force.x() += pilot_input_.surge * max_surge_force_;
        body_force.y() += pilot_input_.sway * max_sway_force_;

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
        if (dt <= 0.0 || dt > max_dt_) {
            return;
        }

        last_odom_time_ = Clock::now();
        controlUpdate(dt);
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Depth: %.3f m | Depth rate: %.3f m/s | Quaternion norm: %.6f | dt: %.6f s",
            state_.depth(), state_.depthRate(), state_.orientation.norm(), dt);
    }
    void joystickCallback(const Joy::ConstSharedPtr& msg) {
        if (msg->axes.size() < 6 || msg->buttons.size() < 11) {
            pilot_input_ = PilotInput{};

            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Invalid joystick message");
            disarm();

            return;
        }
        last_joy_time_ = Clock::now();

        pilot_input_.surge = msg->axes[1];
        pilot_input_.sway = -msg->axes[0];
        pilot_input_.heave = msg->axes[5] - msg->axes[4];

        pilot_input_.roll = msg->buttons[10] - msg->buttons[9];
        pilot_input_.pitch = msg->axes[3];
        pilot_input_.yaw = -msg->axes[2];

        pilot_input_.arm = msg->buttons[0];
        pilot_input_.disarm = msg->buttons[1];
        pilot_input_.level = msg->buttons[3];

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                             "Surge: %.2f | Sway: %.2f | Heave: %.2f | "
                             "Roll: %.2f | Pitch: %.2f | Yaw: %.2f | "
                             "Arm: %d | Disarm: %d | Level: %d",
                             pilot_input_.surge, pilot_input_.sway, pilot_input_.heave,
                             pilot_input_.roll, pilot_input_.pitch, pilot_input_.yaw,
                             pilot_input_.arm, pilot_input_.disarm, pilot_input_.level);
        bool arm_requested = pilot_input_.arm && !previous_arm_button_;
        bool level_requested = pilot_input_.level && !previous_level_button_;
        previous_arm_button_ = pilot_input_.arm;
        previous_level_button_ = pilot_input_.level;

        if (pilot_input_.disarm) {
            if (armed_) {
                disarm();
            }
            return;
        }
        if (armed_ && level_requested) {
            returnToLevel();
        }
        if (armed_) {
            return;
        }
        if (!arm_requested) {
            return;
        }
        if (!last_odom_time_ || Clock::now() - *last_odom_time_ > odom_timeout_) {

            RCLCPP_WARN(get_logger(), "Cannot arm cuz stale odometry");
            return;
        }
        if (!sticksNeutral()) {
            RCLCPP_WARN(get_logger(), "Cannot arm: sticks not neutral");
            return;
        }

        arm();
    }

    void watchdogCallback() {
        if (!armed_) {
            return;
        }
        auto now = Clock::now();
        if (!last_joy_time_ || now - *last_joy_time_ > joy_timeout_) {
            RCLCPP_WARN(get_logger(), "Joystick timed out");
            disarm();
            return;
        }
        if (!last_odom_time_ || now - *last_odom_time_ > odom_timeout_) {
            RCLCPP_WARN(get_logger(), "odometery timed out");
            disarm();
            return;
        }
    }

    void publishCommands(const MotorCommands& commands) {
        Float64MultiArray msg;
        msg.data.assign(commands.data(), commands.data() + commands.size());
        thruster_pub_->publish(msg);
    }

    void arm() {
        desired_orientation_ = state_.orientation;
        desired_depth_ = state_.depth();
        attitude_controller_.reset();
        depth_controller_.reset();
        armed_ = true;
        RCLCPP_INFO(get_logger(), "ROV Armed lesgooooooo");
    }
    void disarm() {
        previous_arm_button_ = true;
        armed_ = false;
        attitude_controller_.reset();
        depth_controller_.reset();
        pilot_input_ = {};
        publishCommands(MotorCommands::Zero());
        RCLCPP_INFO(get_logger(), "ROV disarmed ");
    }
    bool sticksNeutral() {
        return (std::abs(pilot_input_.yaw) < stick_deadzone_) &&
               (std::abs(pilot_input_.sway) < stick_deadzone_) &&
               (std::abs(pilot_input_.surge) < stick_deadzone_) &&
               (std::abs(pilot_input_.roll) < stick_deadzone_) &&
               (std::abs(pilot_input_.pitch) < stick_deadzone_) &&
               (std::abs(pilot_input_.heave) < stick_deadzone_);
    }

    double max_thrust_ = 0.0;

    double computeMaxThrust() {
        if (max_thrust_ == 0.0) {
            double max_omega = declare_parameter<double>("motor.max_omega");
            double thrust_coeff = declare_parameter<double>("motor.thrust_coefficient");
            max_thrust_ = thrust_coeff * max_omega * max_omega;
        }
        return max_thrust_;
    }

  public:
    // Gains are placeholders
    ControllerNode() : rclcpp::Node("rovc_controller"), allocator_(config::B, config::B_inv, computeMaxThrust()), motor_model_(computeMaxThrust()),
    depth_controller_(
                  declare_parameter<double>("depth.kp"),
                  declare_parameter<double>("depth.ki"),
                  declare_parameter<double>("depth.kd"),
                  declare_parameter<double>("depth.kaw"),
                  declare_parameter<double>("depth.integral_limit")) {

        auto att_kp = declare_parameter<std::vector<double>>("attitude.kp");
        auto att_ki = declare_parameter<std::vector<double>>("attitude.ki");
        auto att_kd = declare_parameter<std::vector<double>>("attitude.kd");
        auto att_kaw = declare_parameter<std::vector<double>>("attitude.kaw");
        auto att_int_lim = declare_parameter<std::vector<double>>("attitude.integral_limit");

        attitude_controller_ = AttitudeController(
            Vector3(att_kp.at(0), att_kp.at(1), att_kp.at(2)),
            Vector3(att_ki.at(0), att_ki.at(1), att_ki.at(2)),
            Vector3(att_kd.at(0), att_kd.at(1), att_kd.at(2)),
            Vector3(att_kaw.at(0), att_kaw.at(1), att_kaw.at(2)),
            Vector3(att_int_lim.at(0), att_int_lim.at(1), att_int_lim.at(2)));

        max_surge_force_ = declare_parameter<double>("limits.max_surge_force");
        max_sway_force_ = declare_parameter<double>("limits.max_sway_force");
        max_depth_rate_ = declare_parameter<double>("limits.max_depth_rate");
        min_depth_ = declare_parameter<double>("limits.min_depth");
        max_depth_ = declare_parameter<double>("limits.max_depth");

        int watchdog_period_ms = declare_parameter<int>("timeouts.watchdog_period_ms");

        auto ang_rate = declare_parameter<std::vector<double>>("limits.max_angular_rate");
        max_angular_rate_ = Vector3(ang_rate.at(0), ang_rate.at(1), ang_rate.at(2));
        stick_deadzone_ = declare_parameter<double>("limits.stick_deadzone");

        joy_timeout_ = std::chrono::milliseconds(declare_parameter<int>("timeouts.joy_ms"));
        odom_timeout_ = std::chrono::milliseconds(declare_parameter<int>("timeouts.odom_ms"));
        max_dt_ = declare_parameter<double>("timeouts.max_dt");

        odom_sub_ = create_subscription<Odometry>(
            "/rovc/odometry", rclcpp::QoS(1),
            [this](const Odometry::ConstSharedPtr& msg) { odometryCallback(msg); });

        thruster_pub_ = create_publisher<Float64MultiArray>("/rovc/thrusters", rclcpp::QoS(1));
        joy_sub_ = create_subscription<Joy>(
            "/joy", rclcpp::QoS(1),
            [this](const Joy::ConstSharedPtr& msg) { joystickCallback(msg); });
        watchdog_timer_ =
            create_wall_timer(std::chrono::milliseconds(watchdog_period_ms), [this]() { watchdogCallback(); });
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
