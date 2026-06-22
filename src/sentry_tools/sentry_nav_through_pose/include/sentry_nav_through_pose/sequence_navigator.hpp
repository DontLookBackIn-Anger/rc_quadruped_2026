#ifndef SENTRY_NAV_THROUGH_POSE__SEQUENCE_NAVIGATOR_HPP_
#define SENTRY_NAV_THROUGH_POSE__SEQUENCE_NAVIGATOR_HPP_

#include <string>
#include <vector>
#include <thread>
#include <memory>
#include <fstream>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class SequenceNavigator : public rclcpp::Node {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;

    SequenceNavigator();
    ~SequenceNavigator();

private:
    // 初始化参数
    void load_parameters();

    // 运行模式相关
    void execute_patrol();
    bool navigate_to_pose_raw(const std::vector<double>& wp);
    bool spin_robot_closed_loop(double target_yaw_rad);
    double get_physics_yaw();
    double normalize_angle(double angle);
    std::vector<double> parse_waypoint_string(const std::string& wp_str);

    // 打点模式相关
    void goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void save_waypoints_to_yaml();

    // ROS 2 通信接口
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    // 线程
    std::thread patrol_thread_;

    // 节点参数
    std::string operation_mode_;
    std::string yaml_save_path_;
    std::string goal_pose_topic_;
    std::string nav_action_name_;
    std::string cmd_vel_topic_;
    std::string global_frame_;
    std::string robot_base_frame_;
    std::string fake_robot_frame_;
    double spin_angle_deg_;
    double spin_velocity_;

    // 数据存储
    std::vector<std::vector<double>> waypoints_;
    std::vector<std::vector<double>> recorded_waypoints_;
};

#endif  // SENTRY_NAV_THROUGH_POSE__SEQUENCE_NAVIGATOR_HPP_