#include "sentry_nav_through_pose/sequence_navigator.hpp"
#include <sstream>
#include <iomanip>
#include <limits>
#include <algorithm>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

SequenceNavigator::SequenceNavigator() : Node("sentry_navigator") {
    load_parameters();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    if (operation_mode_ == "record") {
        RCLCPP_INFO(this->get_logger(), "【打点模式】已就绪");
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            goal_pose_topic_, 10,
            std::bind(&SequenceNavigator::goal_pose_callback, this, std::placeholders::_1));
    } else if (operation_mode_ == "run") {
        RCLCPP_INFO(this->get_logger(), "【运行模式】已就绪");
        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, nav_action_name_);
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
        patrol_thread_ = std::thread(&SequenceNavigator::execute_patrol, this);
    }
}

SequenceNavigator::~SequenceNavigator() {
    if (patrol_thread_.joinable()) {
        patrol_thread_.join();
    }
}

void SequenceNavigator::load_parameters() {
    this->declare_parameter("operation_mode", "run");
    this->declare_parameter("yaml_save_path", "");
    this->declare_parameter("goal_pose_topic", "/goal_pose");
    this->declare_parameter("nav_action_name", "navigate_to_pose");
    this->declare_parameter("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter("global_frame", "map");
    this->declare_parameter("robot_base_frame", "chassis");       
    this->declare_parameter("fake_robot_frame", "chassis_fake");  
    this->declare_parameter("spin_angle_deg", 180.0);
    this->declare_parameter("spin_velocity", 3.14);
    this->declare_parameter("waypoints", std::vector<std::string>{"0.0, 0.0, 0.0, 1.0"});

    operation_mode_ = this->get_parameter("operation_mode").as_string();
    yaml_save_path_ = this->get_parameter("yaml_save_path").as_string();
    goal_pose_topic_ = this->get_parameter("goal_pose_topic").as_string();
    nav_action_name_ = this->get_parameter("nav_action_name").as_string();
    cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
    global_frame_ = this->get_parameter("global_frame").as_string();
    robot_base_frame_ = this->get_parameter("robot_base_frame").as_string();
    fake_robot_frame_ = this->get_parameter("fake_robot_frame").as_string();
    spin_angle_deg_ = this->get_parameter("spin_angle_deg").as_double();
    spin_velocity_ = this->get_parameter("spin_velocity").as_double();

    if (operation_mode_ == "run") {
        std::vector<std::string> wps_str = this->get_parameter("waypoints").as_string_array();
        for (const auto& wp_str : wps_str) {
            waypoints_.push_back(parse_waypoint_string(wp_str));
        }
    }
}

double SequenceNavigator::get_physics_yaw() {
    try {
        // 实时获取当前 chassis 在 map 下的偏航角
        auto transform = tf_buffer_->lookupTransform(global_frame_, robot_base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.1));
        return tf2::getYaw(transform.transform.rotation);
    } catch (const tf2::TransformException & ex) {
        return std::numeric_limits<double>::quiet_NaN();
    }
}

void SequenceNavigator::execute_patrol() {
    RCLCPP_INFO(this->get_logger(), "等待 Action Server...");
    nav_client_->wait_for_action_server();

    for (size_t i = 0; i < waypoints_.size(); ++i) {
        int idx = i + 1;
        RCLCPP_INFO(this->get_logger(), ">>> 任务 %d: 启动导航...", idx);
        
        std::vector<double> safe_wp = waypoints_[i];

        if (navigate_to_pose_raw(safe_wp)) {
            RCLCPP_INFO(this->get_logger(), "到达点 %d", idx);
            
            // 修改了这里：如果是第一个点或第二个点，执行物理调头
            if (idx == 1 || idx == 2) {
                RCLCPP_INFO(this->get_logger(), "开始执行相对旋转 %.2f 度...", spin_angle_deg_);
                
                try {
                    // 1. 获取当前瞬间的真实位姿 (chassis in map)
                    geometry_msgs::msg::TransformStamped current_tf = tf_buffer_->lookupTransform(
                        global_frame_, robot_base_frame_, tf2::TimePointZero, tf2::durationFromSec(1.0));

                    tf2::Quaternion q_current;
                    tf2::fromMsg(current_tf.transform.rotation, q_current);

                    // 2. 创建相对旋转增量（绕自身 Z 轴旋转）
                    tf2::Quaternion q_relative;
                    double relative_rad = spin_angle_deg_ * M_PI / 180.0;
                    q_relative.setRPY(0, 0, relative_rad);

                    // 3. 计算目标：当前姿态 * 相对旋转 = 目标全局姿态
                    tf2::Quaternion q_target = q_current * q_relative;
                    q_target.normalize();

                    double target_yaw = tf2::getYaw(q_target);
                    
                    RCLCPP_INFO(this->get_logger(), "当前 Yaw: %.2f, 旋转目标 Yaw: %.2f", 
                                tf2::getYaw(q_current), target_yaw);

                    // 4. 进入闭环旋转控制
                    spin_robot_closed_loop(target_yaw);
                    
                } catch (const tf2::TransformException & ex) {
                    RCLCPP_ERROR(this->get_logger(), "获取变换失败，跳过旋转: %s", ex.what());
                }
                
                RCLCPP_INFO(this->get_logger(), "物理旋转结束。");
            }
        } else {
            RCLCPP_ERROR(this->get_logger(), "任务失败，停止巡逻。");
            break;
        }
    }
    RCLCPP_INFO(this->get_logger(), "巡逻任务圆满完成！");
}

bool SequenceNavigator::navigate_to_pose_raw(const std::vector<double>& wp) {
    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = global_frame_;
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = wp[0];
    goal_msg.pose.pose.position.y = wp[1];
    goal_msg.pose.pose.orientation.z = wp[2];
    goal_msg.pose.pose.orientation.w = wp[3];

    auto send_goal_future = nav_client_->async_send_goal(goal_msg);
    if (send_goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) return false;

    auto goal_handle = send_goal_future.get();
    if (!goal_handle) return false;

    auto result_future = nav_client_->async_get_result(goal_handle);
    result_future.wait(); 

    return result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
}

bool SequenceNavigator::spin_robot_closed_loop(double target_yaw_rad) {
    rclcpp::Rate rate(20); 
    geometry_msgs::msg::Twist cmd;
    while (rclcpp::ok()) {
        double cur = get_physics_yaw(); 
        if (std::isnan(cur)) { rate.sleep(); continue; }
        
        // 使用 normalize_angle 计算最短旋转路径误差
        double err = normalize_angle(target_yaw_rad - cur);
        
        // 容忍度：约 4.5 度
        if (std::abs(err) < 0.08) break;
        
        // P 控制器：系数 3.5 
        cmd.angular.z = std::clamp(3.5 * err, -spin_velocity_, spin_velocity_);
        cmd_vel_pub_->publish(cmd);
        rate.sleep();
    }
    // 停止电机
    cmd.angular.z = 0.0;
    cmd_vel_pub_->publish(cmd);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return true;
}

std::vector<double> SequenceNavigator::parse_waypoint_string(const std::string& wp_str) {
    std::vector<double> wp;
    std::stringstream ss(wp_str);
    std::string item;
    while (std::getline(ss, item, ',')) wp.push_back(std::stod(item));
    return wp;
}

double SequenceNavigator::normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

void SequenceNavigator::goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    recorded_waypoints_.push_back({msg->pose.position.x, msg->pose.position.y, msg->pose.orientation.z, msg->pose.orientation.w});
    RCLCPP_INFO(this->get_logger(), "已记录点 %ld", recorded_waypoints_.size());
    if (recorded_waypoints_.size() == 3) {
        save_waypoints_to_yaml();
        rclcpp::shutdown();
    }
}

void SequenceNavigator::save_waypoints_to_yaml() {
    std::ofstream outfile(yaml_save_path_);
    outfile << "sentry_navigator:\n  ros__parameters:\n    use_sim_time: true\n    operation_mode: \"run\"\n"
            << "    yaml_save_path: \"" << yaml_save_path_ << "\"\n    goal_pose_topic: \"" << goal_pose_topic_ << "\"\n"
            << "    nav_action_name: \"" << nav_action_name_ << "\"\n    cmd_vel_topic: \"" << cmd_vel_topic_ << "\"\n"
            << "    global_frame: \"" << global_frame_ << "\"\n    robot_base_frame: \"" << robot_base_frame_ << "\"\n"
            << "    fake_robot_frame: \"" << fake_robot_frame_ << "\"\n"
            << "    spin_angle_deg: " << spin_angle_deg_ << "\n    spin_velocity: " << spin_velocity_ << "\n    waypoints:\n";
    for (const auto& wp : recorded_waypoints_) outfile << "      - \"" << wp[0] << ", " << wp[1] << ", " << wp[2] << ", " << wp[3] << "\"\n";
    outfile.close();
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SequenceNavigator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}