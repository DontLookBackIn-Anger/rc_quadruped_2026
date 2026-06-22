#ifndef DECISION__RC_DECISION_HPP_
#define DECISION__RC_DECISION_HPP_

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "decision/msg/vision_enable.hpp"
#include "decision/msg/vision_box_color.hpp"
#include <vector>
#include <string>

using Pose = geometry_msgs::msg::Pose;

// --- 修改 1：新增 DONE 状态 ---
enum class FSMState {
    INIT,           
    NAV_TO_PICK,    
    RECOGNIZING,    
    DECIDING,       
    NAV_TO_PLACE,   
    PLACING,
    DONE            // 任务全部完成，待机
};

// 物资类别常量（与视觉端对齐：蓝0 绿1 红2 灰3）
static constexpr uint8_t BLUE_BOX  = 0;
static constexpr uint8_t GREEN_BOX = 1;
static constexpr uint8_t RED_BOX   = 2;
static constexpr uint8_t GREY_BOX  = 3;      

struct RobotWaypoints {
    Pose start_pose;
    std::vector<Pose> pick_group_1{3}; 
    std::vector<Pose> pick_group_2{3}; 
    std::vector<Pose> place_points{3}; 
};

class RcDecisionNode : public rclcpp::Node {
public:
    RcDecisionNode();

private:
    RobotWaypoints waypoints_;
    FSMState current_state_;
    rclcpp::TimerBase::SharedPtr fsm_timer_;
    
    // --- 修改 2：引入任务队列机制 ---
    std::vector<std::string> task_sequence_; // 预留的任务队列 (如: 1-1, 1-2, 2-1, 2-2)
    size_t current_task_index_ = 0;          // 当前执行到第几个任务
    std::string target_pick_point_;          // 当前回合的目标点名
    Pose current_goal_pose_;         

    uint8_t left_box_type_;
    uint8_t right_box_type_;
    uint8_t target_box_type_;
    std::string place_action_cmd_;

    bool box_picked_[2][4] = {{false, false, false, false}, {false, false, false, false}};
    int placed_count_[4] = {0, 0, 0, 0};
    int total_moved_boxes_ = 0;

    // ---------- 视觉通信 ----------
    // 导航 -> 视觉：/vision/enable (left_start + right_start)
    rclcpp::Publisher<decision::msg::VisionEnable>::SharedPtr vision_enable_pub_;

    // 视觉 -> 导航：/vision/box_color (left_object + right_object)
    rclcpp::Subscription<decision::msg::VisionBoxColor>::SharedPtr vision_box_color_sub_;

    // 视觉回调
    void vision_box_color_callback(const decision::msg::VisionBoxColor::SharedPtr msg);

    // 视觉结果缓存与同步标志
    uint8_t left_object_result_  = 0;
    uint8_t right_object_result_ = 0;
    bool left_object_received_  = false;
    bool right_object_received_ = false;
    bool vision_triggered_      = false;   // 是否已发送本轮识别触发信号
    rclcpp::Time vision_start_time_;       // 本轮识别开始时间（用于超时）

    // ---------- 导航->电控 通信 ----------
    // 速度指令 (vx, wz)
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    // 气泵控制
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr left_air_pump_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr right_air_pump_pub_;

    // 机械臂控制
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr left_arm_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr right_arm_pub_;

    // 导航目标点 (Nav2 goal_pose)
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_pub_;

    // 便捷发布函数
    void publish_cmd_vel(float vx, float wz);
    void publish_air_pump(bool left_suck, bool right_suck);
    void publish_arm(bool left_down, bool right_down);
    void publish_nav_goal(const Pose& pose);

    // 状态进入追踪（用于导航和放置阶段的首次tick逻辑）
    bool nav_goal_sent_   = false;  // 本轮导航是否已发布目标点
    bool place_seq_done_  = false;  // 本轮放置动作是否已完成
    rclcpp::Time nav_start_time_;   // 本轮导航开始时间

    bool load_parameters_from_yaml();
    Pose vector_to_pose(const std::vector<double>& vec);

    void fsm_loop();
    void execute_init();
    void execute_nav_to_pick();
    void execute_recognizing();
    void execute_deciding();
    void execute_nav_to_place();
    void execute_placing();
    
    bool get_pose_by_name(const std::string& name, Pose& out_pose);
    void get_box_indices(const std::string& name, int& row, int& left_col, int& right_col);
    void print_field_status();
};

#endif  // DECISION__RC_DECISION_HPP_