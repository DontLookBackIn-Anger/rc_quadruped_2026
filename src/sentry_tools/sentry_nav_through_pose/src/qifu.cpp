#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <vector>
#include <string>
#include <thread>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <limits>
#include <algorithm>

// ==========================================
// 1. 类的声明部分
// ==========================================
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


// ==========================================
// 2. 类的实现部分
// ==========================================

SequenceNavigator::SequenceNavigator() : Node("sentry_navigator") {
    load_parameters();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    if (operation_mode_ == "record") {
        RCLCPP_INFO(this->get_logger(), "【打点模式】已就绪，记录3个点后将自动保存");
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            goal_pose_topic_, 10,
            std::bind(&SequenceNavigator::goal_pose_callback, this, std::placeholders::_1));
    } else if (operation_mode_ == "run") {
        RCLCPP_INFO(this->get_logger(), "【运行模式】已就绪，将执行3轮巡逻");
        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, nav_action_name_);
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
        // 在独立线程中启动巡逻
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
    this->declare_parameter("waypoints", std::vector<std::string>{});

    operation_mode_ = this->get_parameter("operation_mode").as_string();
    yaml_save_path_ = this->get_parameter("yaml_save_path").as_string();
    goal_pose_topic_ = this->get_parameter("goal_pose_topic").as_string();
    nav_action_name_ = this->get_parameter("nav_action_name").as_string();
    cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
    global_frame_ = this->get_parameter("global_frame").as_string();
    robot_base_frame_ = this->get_parameter("robot_base_frame").as_string();

    if (operation_mode_ == "run") {
        std::vector<std::string> wps_str = this->get_parameter("waypoints").as_string_array();
        for (const auto& wp_str : wps_str) {
            waypoints_.push_back(parse_waypoint_string(wp_str));
        }
    }
}

void SequenceNavigator::execute_patrol() {
    RCLCPP_INFO(this->get_logger(), "正在等待 Nav2 Action Server...");
    nav_client_->wait_for_action_server();

    if (waypoints_.empty()) {
        RCLCPP_ERROR(this->get_logger(), "错误：未加载到任何导航点！");
        return;
    }

    // 锁定导航参考姿态：使用第一个打点时的原始朝向
    double nav_ref_z = waypoints_[0][2];
    double nav_ref_w = waypoints_[0][3];

    // 外层循环：持续执行 3 次
    for (int cycle = 1; cycle <= 3; ++cycle) {
        if (!rclcpp::ok()) break;
        
        RCLCPP_INFO(this->get_logger(), "===== 开始第 [%d / 3] 轮巡逻 =====", cycle);

        for (size_t i = 0; i < waypoints_.size(); ++i) {
            if (!rclcpp::ok()) break;

            int point_idx = i + 1;
            RCLCPP_INFO(this->get_logger(), ">>> [轮次 %d] 正在前往第 %d 个目标点...", cycle, point_idx);
            
            // 构造带锁定朝向的目标点
            std::vector<double> target_wp = waypoints_[i];
            target_wp[2] = nav_ref_z;
            target_wp[3] = nav_ref_w;

            if (navigate_to_pose_raw(target_wp)) {
                RCLCPP_INFO(this->get_logger(), "成功到达第 %d 个点", point_idx);
            } else {
                RCLCPP_WARN(this->get_logger(), "无法到达第 %d 个点，尝试下一个", point_idx);
            }

            // 每个点到达后可以稍微停顿一下（可选）
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    }

    RCLCPP_INFO(this->get_logger(), "所有巡逻任务（共3轮）已圆满完成！");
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
    
    if (send_goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
        RCLCPP_ERROR(this->get_logger(), "向 Nav2 发送目标超时！");
        return false;
    }

    auto goal_handle = send_goal_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(this->get_logger(), "目标被 Nav2 拒绝！");
        return false;
    }

    auto result_future = nav_client_->async_get_result(goal_handle);
    result_future.wait(); // 阻塞当前巡逻线程直到导航结束

    return result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
}

std::vector<double> SequenceNavigator::parse_waypoint_string(const std::string& wp_str) {
    std::vector<double> wp;
    std::stringstream ss(wp_str);
    std::string item;
    while (std::getline(ss, item, ',')) {
        wp.push_back(std::stod(item));
    }
    return wp;
}

void SequenceNavigator::goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    recorded_waypoints_.push_back({
        msg->pose.position.x, 
        msg->pose.position.y, 
        msg->pose.orientation.z, 
        msg->pose.orientation.w
    });
    RCLCPP_INFO(this->get_logger(), "已记录第 %ld 个点", recorded_waypoints_.size());
    
    // 记录满3个点后保存并退出
    if (recorded_waypoints_.size() == 3) {
        save_waypoints_to_yaml();
        RCLCPP_INFO(this->get_logger(), "配置已保存至: %s，程序退出", yaml_save_path_.c_str());
        rclcpp::shutdown();
    }
}

void SequenceNavigator::save_waypoints_to_yaml() {
    std::ofstream outfile(yaml_save_path_);
    outfile << "sentry_navigator:\n  ros__parameters:\n    use_sim_time: true\n    operation_mode: \"run\"\n"
            << "    yaml_save_path: \"" << yaml_save_path_ << "\"\n    goal_pose_topic: \"" << goal_pose_topic_ << "\"\n"
            << "    nav_action_name: \"" << nav_action_name_ << "\"\n    cmd_vel_topic: \"" << cmd_vel_topic_ << "\"\n"
            << "    global_frame: \"" << global_frame_ << "\"\n    robot_base_frame: \"" << robot_base_frame_ << "\"\n"
            << "    waypoints:\n";
    for (const auto& wp : recorded_waypoints_) {
        outfile << "      - \"" << wp[0] << ", " << wp[1] << ", " << wp[2] << ", " << wp[3] << "\"\n";
    }
    outfile.close();
}

// ==========================================
// 3. Main 函数
// ==========================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SequenceNavigator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}