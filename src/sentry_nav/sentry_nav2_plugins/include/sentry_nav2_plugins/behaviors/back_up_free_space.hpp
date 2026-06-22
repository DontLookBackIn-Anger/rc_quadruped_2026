#ifndef SENTRY_NAV2_PLUGINS__BEHAVIORS__BACK_UP_FREE_SPACE_HPP_
#define SENTRY_NAV2_PLUGINS__BEHAVIORS__BACK_UP_FREE_SPACE_HPP_

#include <memory>
#include <string>
#include <vector>
#include "nav2_behaviors/plugins/drive_on_heading.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using BackUpAction = nav2_msgs::action::BackUp;

namespace sentry_nav2_behaviors
{
class BackUpFreeSpace : public nav2_behaviors::DriveOnHeading<nav2_msgs::action::BackUp>
{
public:
  BackUpFreeSpace() = default;
  void onConfigure() override;
  void onCleanup() override;
  nav2_behaviors::Status onRun(const std::shared_ptr<const BackUpAction::Goal> command) override;
  nav2_behaviors::Status onCycleUpdate() override;
protected:
  std::vector<geometry_msgs::msg::Point> gatherFreePoints(const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius);
  float findBestDirection(const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float start_angle,
    float end_angle, float radius, float angle_increment);
  void visualize(geometry_msgs::msg::Pose2D pose, float radius, float first_safe_angle, float last_unsafe_angle);
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr costmap_client_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>>marker_pub_;
  double twist_x_, twist_y_;
  // parameters
  std::string service_name_;
  double max_radius_;
  bool visualize_;
};

}  // namespace sentry_nav2_behaviors

#endif  // SENTRY_NAV2_PLUGINS__BEHAVIORS__BACK_UP_FREE_SPACE_HPP_
