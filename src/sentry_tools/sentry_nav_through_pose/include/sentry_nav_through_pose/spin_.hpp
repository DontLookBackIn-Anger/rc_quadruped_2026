#ifndef SENTRY_NAV_THROUGH_POSE__SPIN__HPP_
#define SENTRY_NAV_THROUGH_POSE__SPIN__HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class PhysicalSpinner : public rclcpp::Node {
public:
    PhysicalSpinner();

private:
    void load_parameters();
    void execute_spin();
    double get_chassis_yaw();
    double normalize_angle(double angle);

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::string global_frame_;
    std::string robot_base_frame_;
    double spin_velocity_max_;
    double kp_angular_;
    double yaw_tolerance_;
};

#endif // SENTRY_NAV_THROUGH_POSE__SPIN__HPP_