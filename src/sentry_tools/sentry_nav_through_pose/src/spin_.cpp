#include "sentry_nav_through_pose/spin_.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

PhysicalSpinner::PhysicalSpinner() : Node("physical_spinner_node") {
    this->declare_parameter("global_frame", "odom");
    this->declare_parameter("robot_base_frame", "chassis");
    this->declare_parameter("cmd_vel_topic", "cmd_vel");
    this->declare_parameter("spin_velocity_max", 3.14);
    this->declare_parameter("kp_angular", 3.5);
    this->declare_parameter("yaw_tolerance", 0.05);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    // 话题会自动解析为 /red_standard_robot1/cmd_vel
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "物理旋转节点已启动，等待 TF...");
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000), std::bind(&PhysicalSpinner::execute_spin, this));
}

double PhysicalSpinner::get_chassis_yaw() {
    try {
        std::string g_frame = this->get_parameter("global_frame").as_string();
        std::string r_frame = this->get_parameter("robot_base_frame").as_string();
        
        // 查找物理 chassis 位姿
        auto transform = tf_buffer_->lookupTransform(g_frame, r_frame, tf2::TimePointZero, tf2::durationFromSec(0.1));
        return tf2::getYaw(transform.transform.rotation);
    } catch (const tf2::TransformException & ex) {
        return std::numeric_limits<double>::quiet_NaN();
    }
}

double PhysicalSpinner::normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

void PhysicalSpinner::execute_spin() {
    timer_->cancel();

    std::string g_frame = this->get_parameter("global_frame").as_string();
    std::string r_frame = this->get_parameter("robot_base_frame").as_string();

    double start_yaw = std::numeric_limits<double>::quiet_NaN();
    while (rclcpp::ok() && std::isnan(start_yaw)) {
        start_yaw = get_chassis_yaw();
        if (std::isnan(start_yaw)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "等待 TF: %s -> %s。请确认 Launch 中已重映射 /tf", g_frame.c_str(), r_frame.c_str());
            rclcpp::sleep_for(std::chrono::milliseconds(200));
        }
    }

    double target_yaw = normalize_angle(start_yaw + M_PI);
    RCLCPP_INFO(this->get_logger(), "锁定初始 Yaw: %.2f, 目标: %.2f。开始旋转...", start_yaw, target_yaw);

    rclcpp::Rate rate(20);
    geometry_msgs::msg::Twist cmd;
    double kp = this->get_parameter("kp_angular").as_double();
    double max_v = this->get_parameter("spin_velocity_max").as_double();
    double tol = this->get_parameter("yaw_tolerance").as_double();

    while (rclcpp::ok()) {
        double cur = get_chassis_yaw();
        if (std::isnan(cur)) { rate.sleep(); continue; }

        double error = normalize_angle(target_yaw - cur);
        if (std::abs(error) < tol) break;

        cmd.angular.z = std::clamp(kp * error, -max_v, max_v);
        cmd_pub_->publish(cmd);
        rate.sleep();
    }

    cmd.angular.z = 0.0;
    cmd_pub_->publish(cmd);
    RCLCPP_INFO(this->get_logger(), "物理旋转 180 度任务圆满完成！");
    rclcpp::shutdown();
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PhysicalSpinner>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}