#ifndef SENTRY_NAV_THROUGH_POSE__NAV_THROUGH_POSE_HPP_
#define SENTRY_NAV_THROUGH_POSE__NAV_THROUGH_POSE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <chrono>
#include <cstddef>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "yaml-cpp/yaml.h"

namespace sentry_nav_through_pose
{

struct Waypoint
{
  double x;
  double y;
  double z;
  double qx;
  double qy;
  double qz;
  double qw;
  std::string name;
};

class NavThroughPose : public rclcpp::Node
{
public:
  explicit NavThroughPose(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void loadWaypointsFromFile();
  void sendGoals();  // 一次性发送剩余所有点位

  void goalResponseCallback(
    const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateThroughPoses>::SharedPtr & goal_handle);

  void feedbackCallback(
    rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateThroughPoses>::SharedPtr goal_handle,
    const std::shared_ptr<const nav2_msgs::action::NavigateThroughPoses::Feedback> feedback);

  void resultCallback(
    const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateThroughPoses>::WrappedResult & result);

  // Action 客户端
  rclcpp_action::Client<nav2_msgs::action::NavigateThroughPoses>::SharedPtr nav_action_client_;

  // 航点相关
  std::vector<Waypoint> waypoints_;
  size_t current_waypoint_index_ {0};

  // 参数与配置
  std::string waypoints_file_path_;
  std::string action_server_name_;
  bool loop_ {false};
  double goal_tolerance_ {0.5};

  // 状态相关
  rclcpp::Time last_goal_time_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateThroughPoses>::SharedPtr current_goal_handle_;
};

}  // namespace sentry_nav_through_pose

#endif  // SENTRY_NAV_THROUGH_POSE__NAV_THROUGH_POSE_HPP_