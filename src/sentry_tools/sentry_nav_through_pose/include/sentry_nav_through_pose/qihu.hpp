#ifndef SENTRY_NAV_THROUGH_POSE__SEQUENCE_NAVIGATOR_HPP_
#define SENTRY_NAV_THROUGH_POSE__SEQUENCE_NAVIGATOR_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>
#include <vector>
#include <string>
#include <thread>
#include <fstream>

class SequenceNavigator : public rclcpp::Node {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    SequenceNavigator();
    ~SequenceNavigator();

private:
    // ROS 接口
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;

    // TF 监听
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // 参数
    std::string operation_mode_;
    std::string yaml_save_path_;
    std::string goal_pose_topic_;
    std::string nav_action_name_;
    std::string cmd_vel_topic_;
    std::string global_frame_;     
    std::string robot_base_frame_; 
    
    // 路径点数据
    std::vector<std::vector<double>> waypoints_;           // 运行模式加载的点
    std::vector<std::vector<double>> recorded_waypoints_;  // 记录模式保存的点

    // 线程
    std::thread patrol_thread_;

    // 核心逻辑函数
    void load_parameters();
    void execute_patrol();
    bool navigate_to_pose_raw(const std::vector<double>& wp);
    
    // 辅助函数
    void goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void save_waypoints_to_yaml();
    std::vector<double> parse_waypoint_string(const std::string& wp_str);
};

#endif  // SENTRY_NAV_THROUGH_POSE__SEQUENCE_NAVIGATOR_HPP_