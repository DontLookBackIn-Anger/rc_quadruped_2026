#include "sentry_nav_through_pose/pose_collector.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdlib>
#include <cmath>
#include <chrono>
#include <string>

namespace sentry_nav_through_pose
{

PoseCollector::PoseCollector(const rclcpp::NodeOptions & options)
: Node("pose_collector", options),
  has_recorded_position_(false),
  has_received_goal_pose_(false)
{
  // 声明参数
  this->declare_parameter<std::string>("waypoints_file", "waypoints.yaml");
  this->declare_parameter<std::string>("base_frame", "base_link");
  this->declare_parameter<std::string>("map_frame", "map");
  this->declare_parameter<bool>("use_tf", true);
  this->declare_parameter<std::string>("pose_topic", "/robot_pose");
  this->declare_parameter<std::string>("goal_pose_topic", "/goal_pose");  // RViz 2D Nav Goal 发布的话题
  this->declare_parameter<std::string>("mode", "manual");  // "manual" 或 "auto"
  this->declare_parameter<double>("auto_record_distance", 0.8);  // 自动记录距离阈值（米）

  // 获取参数
  std::string waypoints_file;
  std::string pose_topic;
  std::string goal_pose_topic;
  this->get_parameter("waypoints_file", waypoints_file);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("use_tf", use_tf_);
  this->get_parameter("pose_topic", pose_topic);
  this->get_parameter("goal_pose_topic", goal_pose_topic);
  this->get_parameter("mode", mode_);
  this->get_parameter("auto_record_distance", auto_record_distance_);

  // 构建完整路径
  waypoints_file_path_ = waypoints_file;
  if (waypoints_file_path_.front() != '/') {
    // 相对路径，使用包的config目录（优先使用源码目录）
    std::string config_dir;
    char* ros_workspace = std::getenv("COLCON_PREFIX_PATH");
    if (ros_workspace) {
      // 从 install 目录回溯到 src 目录
      std::string workspace_path(ros_workspace);
      size_t pos = workspace_path.find("/install");
      if (pos != std::string::npos) {
        // 开发环境：使用源码目录
        config_dir = workspace_path.substr(0, pos) + "/src/sentry_tools/sentry_nav_through_pose/config";
      } else {
        // 安装环境：使用安装目录
        try {
          std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("sentry_nav_through_pose");
          config_dir = pkg_share_dir + "/config";
        } catch (const std::exception & e) {
          RCLCPP_WARN(this->get_logger(), "Failed to get package share directory: %s", e.what());
          config_dir = "";
        }
      }
    } else {
      // 没有 COLCON_PREFIX_PATH，尝试使用 package share directory
      try {
        std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("sentry_nav_through_pose");
        config_dir = pkg_share_dir + "/config";
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->get_logger(), "Failed to get package share directory: %s", e.what());
        config_dir = "";
      }
    }
    
    if (!config_dir.empty()) {
      // 构建完整文件路径
      if (config_dir.back() != '/' && waypoints_file.front() != '/') {
        waypoints_file_path_ = config_dir + "/" + waypoints_file;
      } else {
        waypoints_file_path_ = config_dir + waypoints_file;
      }
    }
  }

  waypoint_counter_ = 0;

  // 初始化 TF
  if (use_tf_ || mode_ == "auto") {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  }

  // 根据模式设置订阅
  if (mode_ == "manual") {
    // 手动模式：订阅Nav2的goal_pose话题（RViz中点击2D Nav Goal时发布）
    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_pose_topic, 10,
      std::bind(&PoseCollector::goalPoseCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Manual mode: Subscribed to %s topic", goal_pose_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Click '2D Nav Goal' in RViz to save waypoints");
  } else if (mode_ == "auto") {
    // 自动模式：通过TF或话题获取机器人当前位姿
    if (use_tf_) {
      // 使用TF，创建定时器定期检查位姿
      auto timer_callback = [this]() {
        geometry_msgs::msg::PoseStamped current_pose = getCurrentPose();
        auto pose_msg = std::make_shared<geometry_msgs::msg::PoseStamped>(current_pose);
        poseCallback(pose_msg);
      };
      auto_mode_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),  // 每100ms检查一次
        timer_callback);
      RCLCPP_INFO(this->get_logger(), "Auto mode: Will record waypoint every %.2f meters (using TF)", auto_record_distance_);
    } else {
      // 使用话题订阅
      pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, 10,
        std::bind(&PoseCollector::poseCallback, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "Auto mode: Will record waypoint every %.2f meters", auto_record_distance_);
      RCLCPP_INFO(this->get_logger(), "Subscribed to pose topic: %s", pose_topic.c_str());
    }
  } else {
    RCLCPP_ERROR(this->get_logger(), "Invalid mode: %s. Use 'manual' or 'auto'", mode_.c_str());
  }

  // 创建服务：保存当前位姿为导航点（手动模式或服务调用）
  save_waypoint_srv_ = this->create_service<std_srvs::srv::Empty>(
    "save_waypoint",
    std::bind(&PoseCollector::saveWaypointCallback, this,
      std::placeholders::_1, std::placeholders::_2));

  // 创建服务：清空所有导航点
  clear_waypoints_srv_ = this->create_service<std_srvs::srv::Empty>(
    "clear_waypoints",
    std::bind(&PoseCollector::clearWaypointsCallback, this,
      std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(this->get_logger(), "Pose Collector initialized");
  RCLCPP_INFO(this->get_logger(), "Mode: %s", mode_.c_str());
  RCLCPP_INFO(this->get_logger(), "Waypoints file: %s", waypoints_file_path_.c_str());
  RCLCPP_INFO(this->get_logger(), "Use TF: %s", use_tf_ ? "true" : "false");
  if (mode_ == "manual") {
    RCLCPP_INFO(this->get_logger(), "Or call service 'save_waypoint' to save current pose as waypoint");
  }
  RCLCPP_INFO(this->get_logger(), "Call service 'clear_waypoints' to clear all waypoints");
}

void PoseCollector::poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (mode_ != "auto") {
    return;
  }

  // 自动模式：检查距离并自动记录
  geometry_msgs::msg::PoseStamped current_pose = *msg;
  
  // 如果还没有记录过位置，直接记录第一个点
  if (!has_recorded_position_) {
    saveWaypointFromPose(current_pose);
    last_recorded_position_ = current_pose.pose.position;
    has_recorded_position_ = true;
    RCLCPP_INFO(this->get_logger(), "Auto mode: Recorded first waypoint");
    return;
  }

  // 计算与上一个记录点的距离
  double distance = calculateDistance(current_pose.pose.position, last_recorded_position_);
  
  if (distance >= auto_record_distance_) {
    saveWaypointFromPose(current_pose);
    last_recorded_position_ = current_pose.pose.position;
    RCLCPP_INFO(this->get_logger(), "Auto mode: Recorded waypoint (distance: %.2f m)", distance);
  }
}

void PoseCollector::goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (mode_ != "manual") {
    return;
  }

  // 手动模式：从Nav2的goal_pose话题获取导航目标并保存为导航点
  // 同时保存最近一次收到的消息，供服务调用时使用
  last_goal_pose_ = *msg;
  has_received_goal_pose_ = true;
  
  saveWaypointFromPose(*msg);
  RCLCPP_INFO(this->get_logger(), "Manual mode: Saved waypoint from Nav2 goal_pose (2D Nav Goal in RViz)");
}

geometry_msgs::msg::PoseStamped PoseCollector::getCurrentPose()
{
  geometry_msgs::msg::PoseStamped current_pose;
  
  if (use_tf_) {
    try {
      auto transform = tf_buffer_->lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero);
      
      current_pose.header.stamp = this->now();
      current_pose.header.frame_id = map_frame_;
      current_pose.pose.position.x = transform.transform.translation.x;
      current_pose.pose.position.y = transform.transform.translation.y;
      current_pose.pose.position.z = transform.transform.translation.z;
      current_pose.pose.orientation = transform.transform.rotation;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR(this->get_logger(), "TF lookup failed: %s", ex.what());
      current_pose.header.frame_id = map_frame_;
      current_pose.header.stamp = this->now();
    }
  } else {
    // 如果不用TF，返回空位姿
    current_pose.header.frame_id = map_frame_;
    current_pose.header.stamp = this->now();
  }
  
  return current_pose;
}

void PoseCollector::saveWaypointCallback(
  const std::shared_ptr<std_srvs::srv::Empty::Request> request,
  std::shared_ptr<std_srvs::srv::Empty::Response> response)
{
  (void)request;
  (void)response;

  geometry_msgs::msg::PoseStamped current_pose;
  
  if (mode_ == "manual") {
    // 手动模式：优先使用最近一次收到的goal_pose消息
    if (has_received_goal_pose_) {
      current_pose = last_goal_pose_;
      RCLCPP_INFO(this->get_logger(), "Manual mode: Using last received goal_pose from /goal_pose topic");
    } else {
      RCLCPP_WARN(this->get_logger(), 
        "Manual mode: No goal_pose received yet. Please click '2D Nav Goal' in RViz first, or use /goal_pose topic.");
      // 尝试使用TF作为备选（可能会失败）
      current_pose = getCurrentPose();
    }
  } else {
    // 自动模式：使用TF或话题获取当前位姿
    current_pose = getCurrentPose();
  }
  
  saveWaypointFromPose(current_pose);
  
  // 更新自动模式的最后记录位置
  if (mode_ == "auto") {
    last_recorded_position_ = current_pose.pose.position;
    has_recorded_position_ = true;
  }
}

void PoseCollector::saveWaypointFromPose(const geometry_msgs::msg::PoseStamped & pose)
{
  Waypoint waypoint;
  waypoint.x = pose.pose.position.x;
  waypoint.y = pose.pose.position.y;
  waypoint.z = pose.pose.position.z;
  waypoint.qx = pose.pose.orientation.x;
  waypoint.qy = pose.pose.orientation.y;
  waypoint.qz = pose.pose.orientation.z;
  waypoint.qw = pose.pose.orientation.w;
  waypoint.name = "waypoint_" + std::to_string(waypoint_counter_++);

  waypoints_.push_back(waypoint);
  
  RCLCPP_INFO(this->get_logger(), "========================================");
  RCLCPP_INFO(this->get_logger(), "Saved waypoint %zu: %s", waypoints_.size(), waypoint.name.c_str());
  RCLCPP_INFO(this->get_logger(), "  Position: (%.3f, %.3f, %.3f)", waypoint.x, waypoint.y, waypoint.z);
  RCLCPP_INFO(this->get_logger(), "  Orientation: (%.3f, %.3f, %.3f, %.3f)", 
    waypoint.qx, waypoint.qy, waypoint.qz, waypoint.qw);
  RCLCPP_INFO(this->get_logger(), "Total waypoints: %zu", waypoints_.size());
  RCLCPP_INFO(this->get_logger(), "========================================");

  // 立即保存到文件
  saveWaypointsToFile();
}

double PoseCollector::calculateDistance(const geometry_msgs::msg::Point & p1, const geometry_msgs::msg::Point & p2)
{
  double dx = p1.x - p2.x;
  double dy = p1.y - p2.y;
  double dz = p1.z - p2.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void PoseCollector::clearWaypointsCallback(
  const std::shared_ptr<std_srvs::srv::Empty::Request> request,
  std::shared_ptr<std_srvs::srv::Empty::Response> response)
{
  (void)request;
  (void)response;

  waypoints_.clear();
  waypoint_counter_ = 0;
  has_recorded_position_ = false;  // 重置自动模式的记录状态
  
  // 清空文件
  std::ofstream file(waypoints_file_path_, std::ios::trunc);
  if (file.is_open()) {
    file << "waypoints:\n";
    file.close();
    RCLCPP_INFO(this->get_logger(), "Cleared all waypoints");
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to clear waypoints file");
  }
}

void PoseCollector::saveWaypointsToFile()
{
  YAML::Node yaml_node;
  yaml_node["waypoints"] = YAML::Node(YAML::NodeType::Sequence);

  for (const auto & waypoint : waypoints_) {
    YAML::Node wp_node;
    wp_node["name"] = waypoint.name;
    wp_node["position"]["x"] = waypoint.x;
    wp_node["position"]["y"] = waypoint.y;
    wp_node["position"]["z"] = waypoint.z;
    wp_node["orientation"]["x"] = waypoint.qx;
    wp_node["orientation"]["y"] = waypoint.qy;
    wp_node["orientation"]["z"] = waypoint.qz;
    wp_node["orientation"]["w"] = waypoint.qw;
    yaml_node["waypoints"].push_back(wp_node);
  }

  std::ofstream file(waypoints_file_path_);
  if (file.is_open()) {
    file << yaml_node;
    file.close();
    RCLCPP_INFO(this->get_logger(), "✓ Successfully saved %zu waypoint(s) to file:", waypoints_.size());
    RCLCPP_INFO(this->get_logger(), "  %s", waypoints_file_path_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Waypoints will be navigated in order: 1 -> 2 -> ... -> %zu", waypoints_.size());
  } else {
    RCLCPP_ERROR(this->get_logger(), "✗ Failed to save waypoints to %s",
      waypoints_file_path_.c_str());
  }
}

}  // namespace sentry_nav_through_pose

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sentry_nav_through_pose::PoseCollector>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

