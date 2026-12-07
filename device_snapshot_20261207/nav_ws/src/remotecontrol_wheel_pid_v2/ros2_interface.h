#pragma once

#ifdef REMOTECONTROL_HAS_ROS2

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

struct Ros2Command {
    bool valid{false};
    int throttle{0};
    int steering{0};
};

class Ros2Interface {
public:
    Ros2Interface(bool enabled, int timeout_ms, double max_linear_mps,
                  double max_angular_rps);
    ~Ros2Interface();

    void spin();
    Ros2Command command() const;
    bool fresh() const;
    void publishOdometry(double x_m, double y_m, double yaw_deg,
                         double linear_mps, double angular_dps);

private:
    void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);

    bool enabled_{false};
    int timeout_ms_{300};
    double max_linear_mps_{1.0};
    double max_angular_rps_{1.0};
    Ros2Command command_{};
    std::chrono::steady_clock::time_point last_cmd_{};
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
};

#endif
