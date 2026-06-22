#ifndef SENTRY_NAV_THROUGH_POSE__POSE_COLLECTOR_HPP_
#define SENTRY_NAV_THROUGH_POSE__POSE_COLLECTOR_HPP_

#include <memory>
#include <string>
#include <vector>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "std_srvs/srv/empty.hpp"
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

class PoseCollector : public rclcpp::Node
{
public:
  explicit PoseCollector(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void saveWaypointCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    std::shared_ptr<std_srvs::srv::Empty::Response> response);
  void clearWaypointsCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    std::shared_ptr<std_srvs::srv::Empty::Response> response);
  void saveWaypointsToFile();
  geometry_msgs::msg::PoseStamped getCurrentPose();
  void saveWaypointFromPose(const geometry_msgs::msg::PoseStamped & pose);
  double calculateDistance(const geometry_msgs::msg::Point & p1, const geometry_msgs::msg::Point & p2);
  
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr save_waypoint_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr clear_waypoints_srv_;
  rclcpp::TimerBase::SharedPtr auto_mode_timer_;  // 自动模式的定时器
  
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  std::vector<Waypoint> waypoints_;
  std::string waypoints_file_path_;
  std::string base_frame_;
  std::string map_frame_;
  bool use_tf_;
  int waypoint_counter_;
  
  // 模式相关
  std::string mode_;  // "manual" 或 "auto"
  double auto_record_distance_;  // 自动记录距离阈值（米）
  geometry_msgs::msg::Point last_recorded_position_;  // 最后一个记录点的位置
  bool has_recorded_position_;  // 是否已记录过位置
  
  // 手动模式：保存最近一次收到的goal_pose消息
  geometry_msgs::msg::PoseStamped last_goal_pose_;  // 最近一次收到的导航目标
  bool has_received_goal_pose_;  // 是否已收到过goal_pose消息
};

}  // namespace sentry_nav_through_pose

#endif  // SENTRY_NAV_THROUGH_POSE__POSE_COLLECTOR_HPP_

