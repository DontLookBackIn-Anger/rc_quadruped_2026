#include "sentry_nav_through_pose/nav_through_pose.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

#include <thread>
#include <cstdlib>
#include <string>
#include <cstddef>

using namespace std::chrono_literals;

namespace sentry_nav_through_pose
{

NavThroughPose::NavThroughPose(const rclcpp::NodeOptions & options)
: Node("nav_through_pose", options),
  current_waypoint_index_(0),
  loop_(false),
  goal_tolerance_(0.5)
{
  // 声明参数
  this->declare_parameter<std::string>("waypoints_file", "waypoints.yaml");
  this->declare_parameter<std::string>("action_server_name", "red_standard_robot1/navigate_through_poses");
  this->declare_parameter<bool>("loop", false);
  this->declare_parameter<double>("goal_tolerance", 0.5);

  // 获取参数
  std::string waypoints_file;
  this->get_parameter("waypoints_file", waypoints_file);
  this->get_parameter("action_server_name", action_server_name_);
  this->get_parameter("loop", loop_);
  this->get_parameter("goal_tolerance", goal_tolerance_);

  // 构建 waypoints 文件完整路径（保持原逻辑）
  waypoints_file_path_ = waypoints_file;
  if (waypoints_file_path_.front() != '/') {
    std::string config_dir;
    char* ros_workspace = std::getenv("COLCON_PREFIX_PATH");
    if (ros_workspace) {
      std::string workspace_path(ros_workspace);
      size_t pos = workspace_path.find("/install");
      if (pos != std::string::npos) {
        config_dir = workspace_path.substr(0, pos) + "/src/sentry_tools/sentry_nav_through_pose/config";
      } else {
        try {
          std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("sentry_nav_through_pose");
          config_dir = pkg_share_dir + "/config";
        } catch (const std::exception & e) {
          RCLCPP_WARN(this->get_logger(), "Failed to get package share directory: %s", e.what());
          config_dir = "";
        }
      }
    } else {
      try {
        std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("sentry_nav_through_pose");
        config_dir = pkg_share_dir + "/config";
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->get_logger(), "Failed to get package share directory: %s", e.what());
        config_dir = "";
      }
    }

    if (!config_dir.empty()) {
      if (config_dir.back() != '/' && waypoints_file.front() != '/') {
        waypoints_file_path_ = config_dir + "/" + waypoints_file;
      } else {
        waypoints_file_path_ = config_dir + waypoints_file;
      }
    }
  }

  // 创建 action 客户端
  nav_action_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateThroughPoses>(
    this, action_server_name_);

  // 等待服务器
  RCLCPP_INFO(this->get_logger(), "Waiting for action server '%s'...", action_server_name_.c_str());
  if (!nav_action_client_->wait_for_action_server(10s)) {
    RCLCPP_ERROR(this->get_logger(), "Action server '%s' not available", action_server_name_.c_str());
    return;
  }

  loadWaypointsFromFile();

  if (waypoints_.empty()) {
    RCLCPP_ERROR(this->get_logger(), "No waypoints loaded from %s", waypoints_file_path_.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Loaded %zu waypoints from %s", waypoints_.size(), waypoints_file_path_.c_str());
  RCLCPP_INFO(this->get_logger(), "Loop mode: %s", loop_ ? "enabled" : "disabled");

  sendGoals();
}

void NavThroughPose::loadWaypointsFromFile()
{
  try {
    YAML::Node yaml_node = YAML::LoadFile(waypoints_file_path_);
    
    if (!yaml_node["waypoints"]) {
      RCLCPP_WARN(this->get_logger(), "No 'waypoints' key found in file");
      return;
    }

    waypoints_.clear();
    for (const auto & wp_node : yaml_node["waypoints"]) {
      Waypoint waypoint;
      waypoint.name = wp_node["name"].as<std::string>("unnamed");
      
      if (wp_node["position"]) {
        waypoint.x = wp_node["position"]["x"].as<double>(0.0);
        waypoint.y = wp_node["position"]["y"].as<double>(0.0);
        waypoint.z = wp_node["position"]["z"].as<double>(0.0);
      } else {
        RCLCPP_WARN(this->get_logger(), "Waypoint %s missing position", waypoint.name.c_str());
        continue;
      }

      if (wp_node["orientation"]) {
        waypoint.qx = wp_node["orientation"]["x"].as<double>(0.0);
        waypoint.qy = wp_node["orientation"]["y"].as<double>(0.0);
        waypoint.qz = wp_node["orientation"]["z"].as<double>(0.0);
        waypoint.qw = wp_node["orientation"]["w"].as<double>(1.0);
      } else {
        waypoint.qx = 0.0;
        waypoint.qy = 0.0;
        waypoint.qz = 0.0;
        waypoint.qw = 1.0;
      }

      waypoints_.push_back(waypoint);
    }
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load waypoints from %s: %s",
                 waypoints_file_path_.c_str(), e.what());
  }
}

void NavThroughPose::sendGoals()
{
  RCLCPP_INFO(this->get_logger(), "=== sendGoals called, starting from index=%zu, total=%zu ===", 
              current_waypoint_index_, waypoints_.size());
  
  if (current_waypoint_index_ >= waypoints_.size()) {
    if (loop_) {
      current_waypoint_index_ = 0;
      RCLCPP_INFO(this->get_logger(), "Looping back to first waypoint");
    } else {
      RCLCPP_INFO(this->get_logger(), "All waypoints completed!");
      return;
    }
  }

  auto goal_msg = nav2_msgs::action::NavigateThroughPoses::Goal();
  goal_msg.poses.reserve(waypoints_.size() - current_waypoint_index_);

  for (size_t i = current_waypoint_index_; i < waypoints_.size(); ++i) {
    const auto & wp = waypoints_[i];
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = this->now();
    pose.pose.position.x = wp.x;
    pose.pose.position.y = wp.y;
    pose.pose.position.z = wp.z;
    pose.pose.orientation.x = wp.qx;
    pose.pose.orientation.y = wp.qy;
    pose.pose.orientation.z = wp.qz;
    pose.pose.orientation.w = wp.qw;
    goal_msg.poses.push_back(pose);
  }

  RCLCPP_INFO(this->get_logger(), "Preparing to send %zu poses starting from waypoint %zu",
              goal_msg.poses.size(), current_waypoint_index_ + 1);

  using GoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateThroughPoses>;
  using Feedback = nav2_msgs::action::NavigateThroughPoses::Feedback;

  auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateThroughPoses>::SendGoalOptions();

  send_goal_options.goal_response_callback = 
    [this](const GoalHandle::SharedPtr & goal_handle) {
      RCLCPP_INFO(this->get_logger(), "Goal response callback triggered!");
      if (goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Goal ACCEPTED! Goal handle valid.");
        current_goal_handle_ = goal_handle;
      } else {
        RCLCPP_ERROR(this->get_logger(), "Goal REJECTED by Nav2 server!");
      }
    };

  send_goal_options.feedback_callback = 
    [this](GoalHandle::SharedPtr,
           const std::shared_ptr<const Feedback> & feedback) {
      if (feedback) {
        RCLCPP_INFO(this->get_logger(),
                    "Feedback received: remaining poses = %d, distance_remaining = %.2f m",
                    feedback->number_of_poses_remaining,
                    feedback->distance_remaining);
      } else {
        RCLCPP_WARN(this->get_logger(), "Received null feedback");
      }
    };

  send_goal_options.result_callback = 
    [this](const GoalHandle::WrappedResult & result) {
      RCLCPP_INFO(this->get_logger(), "Result callback triggered! Code = %d", static_cast<int>(result.code));

      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          RCLCPP_INFO(this->get_logger(), "All poses reached successfully!");
          if (loop_) {
            current_waypoint_index_ = 0;
            RCLCPP_INFO(this->get_logger(), "Loop mode enabled, restarting...");
            sendGoals();
          } else {
            RCLCPP_INFO(this->get_logger(), "Mission complete (no loop)");
          }
          break;

        case rclcpp_action::ResultCode::ABORTED:
          RCLCPP_WARN(this->get_logger(), "Navigation aborted");
          break;

        case rclcpp_action::ResultCode::CANCELED:
          RCLCPP_WARN(this->get_logger(), "Navigation canceled");
          break;

        default:
          RCLCPP_ERROR(this->get_logger(), "Unknown result code: %d", static_cast<int>(result.code));
          break;
      }
    };

  // 发送 goal
  RCLCPP_INFO(this->get_logger(), "Calling async_send_goal...");
  auto send_future = nav_action_client_->async_send_goal(goal_msg, send_goal_options);
  RCLCPP_INFO(this->get_logger(), "async_send_goal returned, now waiting for callbacks...");

  last_goal_time_ = this->now();
}

}  // namespace sentry_nav_through_pose

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sentry_nav_through_pose::NavThroughPose>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}