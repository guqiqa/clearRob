#include "ros2_interface.h"

#ifdef REMOTECONTROL_HAS_ROS2

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampUnit(double value) {
    return std::clamp(value, -1.0, 1.0);
}
}  // namespace

Ros2Interface::Ros2Interface(bool enabled, int timeout_ms,
                             double max_linear_mps, double max_angular_rps)
    : enabled_(enabled),
      timeout_ms_(std::max(100, timeout_ms)),
      max_linear_mps_(std::max(0.01, max_linear_mps)),
      max_angular_rps_(std::max(0.01, max_angular_rps)) {
    if (!enabled_) return;
    if (!rclcpp::ok()) {
        int argc = 0;
        char** argv = nullptr;
        rclcpp::init(argc, argv);
    }
    node_ = std::make_shared<rclcpp::Node>("remotecontrol_wheel_pid_v2");
    cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
            onCmdVel(msg);
        });
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
}

Ros2Interface::~Ros2Interface() {
    if (node_) node_.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
}

void Ros2Interface::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    const double linear = clampUnit(msg->linear.x / max_linear_mps_);
    const double angular = clampUnit(msg->angular.z / max_angular_rps_);
    // Treat small non-zero cmd_vel values as intentional low-speed commands.
    // With the previous 0.05 normalized deadband, a typical test command
    // linear.x=0.05 m/s was discarded because it was only about 3% of the
    // configured maximum linear speed.
    constexpr double kCommandDeadband = 0.01;
    command_.throttle = linear > kCommandDeadband ? 1 :
                        (linear < -kCommandDeadband ? -1 : 0);
    command_.steering = angular > kCommandDeadband ? 1 :
                        (angular < -kCommandDeadband ? -1 : 0);
    command_.valid = true;
    last_cmd_ = std::chrono::steady_clock::now();
}

void Ros2Interface::spin() {
    if (node_) rclcpp::spin_some(node_);
}

Ros2Command Ros2Interface::command() const {
    if (!fresh()) return {};
    return command_;
}

bool Ros2Interface::fresh() const {
    return enabled_ && command_.valid &&
           std::chrono::steady_clock::now() - last_cmd_ <=
               std::chrono::milliseconds(timeout_ms_);
}

void Ros2Interface::publishOdometry(double x_m, double y_m, double yaw_deg,
                                    double linear_mps, double angular_dps) {
    if (!odom_pub_) return;
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = x_m;
    msg.pose.pose.position.y = y_m;
    const double yaw = yaw_deg * kPi / 180.0;
    msg.pose.pose.orientation.z = std::sin(yaw * 0.5);
    msg.pose.pose.orientation.w = std::cos(yaw * 0.5);
    msg.twist.twist.linear.x = linear_mps;
    msg.twist.twist.angular.z = angular_dps * kPi / 180.0;
    odom_pub_->publish(msg);
}

#endif
