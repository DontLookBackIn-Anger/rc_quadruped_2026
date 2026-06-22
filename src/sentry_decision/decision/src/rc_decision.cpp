#include "decision/rc_decision.hpp"
#include <chrono>

using namespace std::chrono_literals;

RcDecisionNode::RcDecisionNode() : Node("rc_decision_node"), current_state_(FSMState::INIT) {
    if (load_parameters_from_yaml()) {
        RCLCPP_INFO(this->get_logger(), "FSM 点位数据初始化成功！");
    } else {
        RCLCPP_ERROR(this->get_logger(), "未能完整加载参数，请检查 YAML 配置文件！");
    }

    // --- 读取任务列表参数 ---
    this->declare_parameter<std::vector<std::string>>("task_sequence", {"1-1"});
    task_sequence_ = this->get_parameter("task_sequence").as_string_array();

    RCLCPP_INFO(this->get_logger(), "接收到总计 %zu 轮搬运任务！", task_sequence_.size());

    // ---------- 视觉通信初始化 ----------
    // 导航 -> 视觉：/vision/enable (left_start + right_start)
    vision_enable_pub_ = this->create_publisher<decision::msg::VisionEnable>("/vision/enable", 10);

    // 视觉 -> 导航：/vision/box_color (left_object + right_object)
    vision_box_color_sub_ = this->create_subscription<decision::msg::VisionBoxColor>(
        "/vision/box_color", 10,
        std::bind(&RcDecisionNode::vision_box_color_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "视觉通信已就绪：发布者 [/vision/enable] | 订阅者 [/vision/box_color]");

    // ---------- 导航->电控 通信初始化 ----------
    // 速度指令
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // 气泵控制
    left_air_pump_pub_  = this->create_publisher<std_msgs::msg::UInt8>("/left_air_pump_cmd", 10);
    right_air_pump_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/right_air_pump_cmd", 10);

    // 机械臂控制
    left_arm_pub_  = this->create_publisher<std_msgs::msg::UInt8>("/left_arm_cmd", 10);
    right_arm_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/right_arm_cmd", 10);

    // 导航目标点
    goal_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

    RCLCPP_INFO(this->get_logger(), "电控通信已就绪：cmd_vel | air_pump(L/R) | arm(L/R) | goal_pose");

    fsm_timer_ = this->create_wall_timer(100ms, std::bind(&RcDecisionNode::fsm_loop, this));
    RCLCPP_INFO(this->get_logger(), "状态机已启动，小车在启动区等待执行队列任务...");
}

void RcDecisionNode::fsm_loop() {
    switch (current_state_) {
        case FSMState::INIT:           execute_init(); break;
        case FSMState::NAV_TO_PICK:    execute_nav_to_pick(); break;
        case FSMState::RECOGNIZING:    execute_recognizing(); break;
        case FSMState::DECIDING:       execute_deciding(); break;
        case FSMState::NAV_TO_PLACE:   execute_nav_to_place(); break;
        case FSMState::PLACING:        execute_placing(); break;
        case FSMState::DONE:           /* 任务全完成，静默待机 */ break; 
    }
}

// --- 修改 4：INIT 取出当前回合的任务 ---
void RcDecisionNode::execute_init() {
    // 检查是否所有回合都完成了
    if (current_task_index_ >= task_sequence_.size()) {
        RCLCPP_INFO_ONCE(this->get_logger(), "🎉 所有 %zu 轮搬运任务已全部执行完毕！狗子进入待机模式。", task_sequence_.size());
        current_state_ = FSMState::DONE;
        return;
    }

    // 取出当前回合的抓取点位
    target_pick_point_ = task_sequence_[current_task_index_];

    if (get_pose_by_name(target_pick_point_, current_goal_pose_)) {
        RCLCPP_INFO(this->get_logger(), "=========================================");
        RCLCPP_INFO(this->get_logger(), "🚀 开始执行第 %zu/%zu 轮任务！目标抓取点: [%s]",
                    current_task_index_ + 1, task_sequence_.size(), target_pick_point_.c_str());
        nav_goal_sent_  = false;  // 重置导航标志
        place_seq_done_ = false;  // 重置放置标志
        current_state_ = FSMState::NAV_TO_PICK;
    } else {
        RCLCPP_ERROR(this->get_logger(), "无效的目标抓取点: %s，直接跳过当前任务！", target_pick_point_.c_str());
        current_task_index_++; // 错误点位，直接跳到下一回合
    }
}

void RcDecisionNode::execute_nav_to_pick() {
    // 首次进入：发布导航目标点并开始计时
    if (!nav_goal_sent_) {
        publish_nav_goal(current_goal_pose_);
        nav_start_time_ = this->now();
        nav_goal_sent_ = true;
        RCLCPP_INFO(this->get_logger(), "【导航中】已发布抓取点 %s 的导航目标 [/goal_pose]，等待抵达...", target_pick_point_.c_str());
    }

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "【导航中】正前往抓取点 %s ...", target_pick_point_.c_str());
    if (this->now() - nav_start_time_ > rclcpp::Duration(3, 0)) {
        RCLCPP_INFO(this->get_logger(), ">>> 抵达目标抓取点！");
        current_state_ = FSMState::RECOGNIZING;
    }
}

void RcDecisionNode::execute_recognizing() {
    // 首次进入：发送识别触发信号
    if (!vision_triggered_) {
        auto enable_msg = decision::msg::VisionEnable();
        enable_msg.left_start  = 1;  // 1 = 开始识别
        enable_msg.right_start = 1;

        vision_enable_pub_->publish(enable_msg);

        // 重置结果缓存
        left_object_received_  = false;
        right_object_received_ = false;
        left_object_result_  = 0;
        right_object_result_ = 0;

        vision_start_time_ = this->now();
        vision_triggered_ = true;

        RCLCPP_INFO(this->get_logger(), "📸 已发送左右相机识别触发信号，等待视觉结果...");
        return;
    }

    // 超时保护：5 秒内未收到视觉结果则降级使用默认值
    const double elapsed = (this->now() - vision_start_time_).seconds();
    if (elapsed > 5.0) {
        RCLCPP_WARN(this->get_logger(),
            "⚠ 视觉识别超时 (%.1fs)！左收到:%d 右收到:%d，使用已收到的结果或默认值",
            elapsed, left_object_received_, right_object_received_);

        if (!left_object_received_)  left_box_type_  = RED_BOX;   // 默认降级值
        if (!right_object_received_) right_box_type_ = GREEN_BOX;

        RCLCPP_INFO(this->get_logger(), ">>> 视觉识别完成（超时降级）！左侧类别: %d, 右侧类别: %d",
                    left_box_type_, right_box_type_);
        vision_triggered_ = false;
        current_state_ = FSMState::DECIDING;
        return;
    }

    // 正常流程：等待左右两侧结果均到达
    if (left_object_received_ && right_object_received_) {
        left_box_type_  = left_object_result_;
        right_box_type_ = right_object_result_;

        RCLCPP_INFO(this->get_logger(), ">>> 视觉识别完成！左侧类别: %d, 右侧类别: %d (耗时 %.1fs)",
                    left_box_type_, right_box_type_, elapsed);
        vision_triggered_ = false;
        current_state_ = FSMState::DECIDING;
    }
}

void RcDecisionNode::execute_deciding() {
    int row, left_col, right_col;
    get_box_indices(target_pick_point_, row, left_col, right_col);

    if (!box_picked_[row][left_col]) {
        RCLCPP_INFO(this->get_logger(), "-> 决定【抓取左侧】！类别: %d", left_box_type_);
        box_picked_[row][left_col] = true;
        target_box_type_ = left_box_type_;
    } else if (!box_picked_[row][right_col]) {
        RCLCPP_INFO(this->get_logger(), "-> 左侧已搬运，决定【抓取右侧】！类别: %d", right_box_type_);
        box_picked_[row][right_col] = true;
        target_box_type_ = right_box_type_;
    } else {
        // --- 修改 5：点位空了，直接推进回合进度 ---
        RCLCPP_WARN(this->get_logger(), "-> 哎呀！此抓取点两侧物资均已被搬运，自动切换下一任务...");
        current_task_index_++; 
        current_state_ = FSMState::INIT; 
        rclcpp::sleep_for(1s);
        return;
    }

    int nav_index = 0;
    switch (target_box_type_) {
        case GREEN_BOX: nav_index = 0; place_action_cmd_ = "PLACE_LEFT"; break;
        case GREY_BOX:  nav_index = 0; place_action_cmd_ = "PLACE_RIGHT"; break;
        case BLUE_BOX:  nav_index = 1; place_action_cmd_ = "PLACE_RIGHT"; break;
        case RED_BOX:   nav_index = 2; place_action_cmd_ = "PLACE_RIGHT"; break;
        default: return;
    }

    current_goal_pose_ = waypoints_.place_points[nav_index];
    RCLCPP_INFO(this->get_logger(), "目标锁定：前往放置导航点 %d，下位机指令: [%s]", nav_index + 1, place_action_cmd_.c_str());

    nav_goal_sent_ = false;  // 为下一段导航重置标志
    current_state_ = FSMState::NAV_TO_PLACE;
}

void RcDecisionNode::execute_nav_to_place() {
    // 首次进入：发布导航目标点并开始计时
    if (!nav_goal_sent_) {
        publish_nav_goal(current_goal_pose_);
        nav_start_time_ = this->now();
        nav_goal_sent_ = true;
        RCLCPP_INFO(this->get_logger(), "【导航中】已发布放置点导航目标 [/goal_pose]，等待抵达...");
        // 停止气泵与机械臂（导航时保持收起状态）
        publish_air_pump(false, false);
        publish_arm(false, false);
    }

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "【导航中】正前往放置区导航点 ...");
    if (this->now() - nav_start_time_ > rclcpp::Duration(3, 0)) {
        RCLCPP_INFO(this->get_logger(), ">>> 抵达放置导航点！");
        current_state_ = FSMState::PLACING;
    }
}

void RcDecisionNode::execute_placing() {
    // 放置动作序列（分阶段执行，每阶段等待机械动作完成）
    static int place_stage = 0;
    static rclcpp::Time stage_start;

    // 判断操作哪一侧
    const bool is_left = (place_action_cmd_ == "PLACE_LEFT");

    if (place_stage == 0) {
        // 阶段0：放下机械臂
        publish_arm(is_left, !is_left);
        stage_start = this->now();
        place_stage = 1;
        RCLCPP_INFO(this->get_logger(), "【放置-阶段1】放下%s机械臂 ...", is_left ? "左" : "右");
        return;
    }

    if (place_stage == 1 && (this->now() - stage_start).seconds() > 1.0) {
        // 阶段1：气泵吸气（抓取物体）
        publish_air_pump(is_left, !is_left);
        stage_start = this->now();
        place_stage = 2;
        RCLCPP_INFO(this->get_logger(), "【放置-阶段2】%s气泵吸气 ...", is_left ? "左" : "右");
        return;
    }

    if (place_stage == 2 && (this->now() - stage_start).seconds() > 1.0) {
        // 阶段2：抬起机械臂（带物体上升）
        publish_arm(false, false);
        stage_start = this->now();
        place_stage = 3;
        RCLCPP_INFO(this->get_logger(), "【放置-阶段3】抬起机械臂 ...");
        return;
    }

    if (place_stage == 3 && (this->now() - stage_start).seconds() > 1.0) {
        // 阶段3：释放气泵（物体落入归还区）
        publish_air_pump(false, false);
        stage_start = this->now();
        place_stage = 4;
        RCLCPP_INFO(this->get_logger(), "【放置-阶段4】释放气泵，物体已归还！");
        return;
    }

    if (place_stage == 4 && (this->now() - stage_start).seconds() > 0.5) {
        // 完成：统计并切换下一任务
        total_moved_boxes_++;
        placed_count_[target_box_type_]++;
        print_field_status();

        RCLCPP_INFO(this->get_logger(), "✅ 第 %zu 轮搬运任务圆满完成！准备获取下一轮指令...", current_task_index_ + 1);

        // 重置状态
        place_stage = 0;
        nav_goal_sent_ = false;
        current_task_index_++;
        current_state_ = FSMState::INIT;
    }
}

// ----------------- 空间推导与工具函数 -----------------
void RcDecisionNode::get_box_indices(const std::string& name, int& row, int& left_col, int& right_col) {
    if (name.find("1-") != std::string::npos || name.find("1_") != std::string::npos) row = 0; 
    else row = 1;

    if (name.find("1") != std::string::npos && name.back() == '1') { left_col = 0; right_col = 1; } 
    else if (name.find("2") != std::string::npos && name.back() == '2') { left_col = 1; right_col = 2; } 
    else { left_col = 2; right_col = 3; } 
}

void RcDecisionNode::print_field_status() {
    RCLCPP_INFO(this->get_logger(), "================ 场上状态统计 ================");
    RCLCPP_INFO(this->get_logger(), "总计已搬运物资箱数: %d / 8", total_moved_boxes_);
    RCLCPP_INFO(this->get_logger(), "[归还区统计] 绿:%d | 灰:%d | 蓝:%d | 红:%d", 
                placed_count_[GREEN_BOX], placed_count_[GREY_BOX], placed_count_[BLUE_BOX], placed_count_[RED_BOX]);
    RCLCPP_INFO(this->get_logger(), "[存放区状态 (T=已搬运, F=未搬运)]");
    RCLCPP_INFO(this->get_logger(), "  第二排(后): [%s] [%s] [%s] [%s]", 
                box_picked_[1][0]?"T":"F", box_picked_[1][1]?"T":"F", box_picked_[1][2]?"T":"F", box_picked_[1][3]?"T":"F");
    RCLCPP_INFO(this->get_logger(), "  第一排(前): [%s] [%s] [%s] [%s]", 
                box_picked_[0][0]?"T":"F", box_picked_[0][1]?"T":"F", box_picked_[0][2]?"T":"F", box_picked_[0][3]?"T":"F");
    RCLCPP_INFO(this->get_logger(), "=============================================");
}

bool RcDecisionNode::get_pose_by_name(const std::string& name, Pose& out_pose) {
    if (name == "1-1") { out_pose = waypoints_.pick_group_1[0]; return true; }
    if (name == "1-2") { out_pose = waypoints_.pick_group_1[1]; return true; }
    if (name == "1-3") { out_pose = waypoints_.pick_group_1[2]; return true; }
    if (name == "2-1") { out_pose = waypoints_.pick_group_2[0]; return true; }
    if (name == "2-2") { out_pose = waypoints_.pick_group_2[1]; return true; }
    if (name == "2-3") { out_pose = waypoints_.pick_group_2[2]; return true; }
    return false;
}

Pose RcDecisionNode::vector_to_pose(const std::vector<double>& vec) {
    Pose pose;
    if (vec.size() == 7) {
        pose.position.x = vec[0]; pose.position.y = vec[1]; pose.position.z = vec[2];
        pose.orientation.x = vec[3]; pose.orientation.y = vec[4]; pose.orientation.z = vec[5]; pose.orientation.w = vec[6];
    }
    return pose;
}

bool RcDecisionNode::load_parameters_from_yaml() {
    try {
        this->declare_parameter<std::vector<double>>("start_pose", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("pick_group_1.p1", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("pick_group_1.p2", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("pick_group_1.p3", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("pick_group_2.p1", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("pick_group_2.p2", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("pick_group_2.p3", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        
        // 读取 3 个放置导航点
        this->declare_parameter<std::vector<double>>("place_points.p1", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("place_points.p2", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        this->declare_parameter<std::vector<double>>("place_points.p3", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});

        waypoints_.start_pose = vector_to_pose(this->get_parameter("start_pose").as_double_array());
        waypoints_.pick_group_1[0] = vector_to_pose(this->get_parameter("pick_group_1.p1").as_double_array());
        waypoints_.pick_group_1[1] = vector_to_pose(this->get_parameter("pick_group_1.p2").as_double_array());
        waypoints_.pick_group_1[2] = vector_to_pose(this->get_parameter("pick_group_1.p3").as_double_array());
        waypoints_.pick_group_2[0] = vector_to_pose(this->get_parameter("pick_group_2.p1").as_double_array());
        waypoints_.pick_group_2[1] = vector_to_pose(this->get_parameter("pick_group_2.p2").as_double_array());
        waypoints_.pick_group_2[2] = vector_to_pose(this->get_parameter("pick_group_2.p3").as_double_array());
        
        waypoints_.place_points[0] = vector_to_pose(this->get_parameter("place_points.p1").as_double_array());
        waypoints_.place_points[1] = vector_to_pose(this->get_parameter("place_points.p2").as_double_array());
        waypoints_.place_points[2] = vector_to_pose(this->get_parameter("place_points.p3").as_double_array());

        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "解析参数异常: %s", e.what());
        return false;
    }
}

// ----------------- 便捷发布函数 -----------------
void RcDecisionNode::publish_cmd_vel(float vx, float wz) {
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x  = vx;
    msg.angular.z = wz;
    cmd_vel_pub_->publish(msg);
}

void RcDecisionNode::publish_air_pump(bool left_suck, bool right_suck) {
    auto left_msg  = std_msgs::msg::UInt8();
    auto right_msg = std_msgs::msg::UInt8();
    left_msg.data  = left_suck  ? 1 : 0;
    right_msg.data = right_suck ? 1 : 0;
    left_air_pump_pub_->publish(left_msg);
    right_air_pump_pub_->publish(right_msg);
}

void RcDecisionNode::publish_arm(bool left_down, bool right_down) {
    auto left_msg  = std_msgs::msg::UInt8();
    auto right_msg = std_msgs::msg::UInt8();
    left_msg.data  = left_down  ? 1 : 0;
    right_msg.data = right_down ? 1 : 0;
    left_arm_pub_->publish(left_msg);
    right_arm_pub_->publish(right_msg);
}

void RcDecisionNode::publish_nav_goal(const Pose& pose) {
    auto msg = geometry_msgs::msg::PoseStamped();
    msg.header.stamp    = this->now();
    msg.header.frame_id = "map";
    msg.pose            = pose;
    goal_pose_pub_->publish(msg);
}

// ----------------- 视觉通信回调 -----------------
void RcDecisionNode::vision_box_color_callback(const decision::msg::VisionBoxColor::SharedPtr msg) {
    left_object_result_   = msg->left_object;
    right_object_result_  = msg->right_object;
    left_object_received_  = true;
    right_object_received_ = true;
    RCLCPP_INFO(this->get_logger(), "收到视觉识别结果 [/vision/box_color]：左=%d, 右=%d",
                msg->left_object, msg->right_object);
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RcDecisionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}