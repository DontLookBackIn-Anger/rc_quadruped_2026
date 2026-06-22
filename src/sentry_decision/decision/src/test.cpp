/**
 * 视觉通信测试节点
 *
 *  发布: /vision/enable   (decision::msg::VisionEnable)  — 模拟导航触发相机
 *  订阅: /vision/box_color (decision::msg::VisionBoxColor) — 接收视觉识别结果
 *
 * 用法:
 *   ros2 run decision vision_test_node
 *   然后按提示输入 left_start / right_start (0 或 1) 即可发送
 */

#include "rclcpp/rclcpp.hpp"
#include "decision/msg/vision_enable.hpp"
#include "decision/msg/vision_box_color.hpp"

#include <iostream>
#include <iomanip>
#include <sstream>

class VisionTestNode : public rclcpp::Node {
public:
    VisionTestNode() : Node("vision_test_node") {
        // 发布者：/vision/enable
        enable_pub_ = this->create_publisher<decision::msg::VisionEnable>("/vision/enable", 10);
        RCLCPP_INFO(this->get_logger(), "✅ [/vision/enable] 发布者已就绪");

        // 订阅者：/vision/box_color
        box_color_sub_ = this->create_subscription<decision::msg::VisionBoxColor>(
            "/vision/box_color", 10,
            std::bind(&VisionTestNode::box_color_callback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "✅ [/vision/box_color] 订阅者已就绪");

        print_help();
        RCLCPP_INFO(this->get_logger(), "请输入命令 (h=帮助, q=退出, s=发送): ");
    }

private:
    rclcpp::Publisher<decision::msg::VisionEnable>::SharedPtr enable_pub_;
    rclcpp::Subscription<decision::msg::VisionBoxColor>::SharedPtr box_color_sub_;

    // ──────────────────── 订阅回调 ────────────────────
    void box_color_callback(const decision::msg::VisionBoxColor::SharedPtr msg) {
        std::stringstream ss;
        ss << "\n╔══════════════════════════════════════╗\n"
           << "║  📥 收到视觉识别结果 [/vision/box_color]\n"
           << "╠══════════════════════════════════════╣\n"
           << "║  left_object  : " << std::setw(3) << static_cast<int>(msg->left_object)
           << "  (" << box_type_name(msg->left_object) << ")\n"
           << "║  right_object : " << std::setw(3) << static_cast<int>(msg->right_object)
           << "  (" << box_type_name(msg->right_object) << ")\n"
           << "╚══════════════════════════════════════╝\n";
        std::cout << ss.str() << std::flush;
        RCLCPP_INFO(this->get_logger(), "收到: left=%d right=%d", msg->left_object, msg->right_object);
    }

    // ──────────────────── 发送 ────────────────────
    void send_enable(uint8_t left, uint8_t right) {
        auto msg = decision::msg::VisionEnable();
        msg.left_start  = left;
        msg.right_start = right;
        enable_pub_->publish(msg);

        std::stringstream ss;
        ss << "\n╔══════════════════════════════════════╗\n"
           << "║  📤 已发送触发信号 [/vision/enable]\n"
           << "╠══════════════════════════════════════╣\n"
           << "║  left_start  : " << static_cast<int>(left) << "\n"
           << "║  right_start : " << static_cast<int>(right) << "\n"
           << "╚══════════════════════════════════════╝\n";
        std::cout << ss.str() << std::flush;
        RCLCPP_INFO(this->get_logger(), "发送: left_start=%d right_start=%d", left, right);
    }

    void print_help() {
        std::cout << "\n╔══════════════════════════════════════╗\n"
                  << "║   🔍 视觉通信测试工具\n"
                  << "╠══════════════════════════════════════╣\n"
                  << "║  h      — 显示此帮助\n"
                  << "║  s      — 发送 enable (交互输入)\n"
                  << "║  s 1 1  — 快捷: left_start=1 right_start=1\n"
                  << "║  s 0 0  — 快捷: left_start=0 right_start=0\n"
                  << "║  q      — 退出\n"
                  << "╚══════════════════════════════════════╝\n"
                  << std::flush;
    }

    static const char* box_type_name(uint8_t v) {
        switch (v) {
            case 0: return "蓝-BLUE";
            case 1: return "绿-GREEN";
            case 2: return "红-RED";
            case 3: return "灰-GREY";
            default: return "未知";
        }
    }

public:
    void run_cli() {
        // 在独立线程中运行 CLI 输入
        std::string line;
        while (rclcpp::ok() && std::getline(std::cin, line)) {
            if (line.empty()) continue;

            std::istringstream iss(line);
            std::string cmd;
            iss >> cmd;

            if (cmd == "q" || cmd == "quit" || cmd == "exit") {
                RCLCPP_INFO(this->get_logger(), "退出测试节点...");
                rclcpp::shutdown();
                return;
            }

            if (cmd == "h" || cmd == "help") {
                print_help();
                continue;
            }

            if (cmd == "s" || cmd == "send") {
                int left = -1, right = -1;
                // 尝试从参数读取
                if (iss >> left >> right) {
                    // 快捷模式: s 1 1
                    send_enable(static_cast<uint8_t>(left), static_cast<uint8_t>(right));
                } else {
                    // 交互模式: 逐个输入
                    std::cout << "  输入 left_start  (0/1): " << std::flush;
                    std::cin >> left;
                    std::cout << "  输入 right_start (0/1): " << std::flush;
                    std::cin >> right;
                    // 消费换行符
                    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
                    if (left >= 0 && left <= 1 && right >= 0 && right <= 1) {
                        send_enable(static_cast<uint8_t>(left), static_cast<uint8_t>(right));
                    } else {
                        std::cout << "  ❌ 无效值，请输入 0 或 1\n" << std::flush;
                    }
                }
                continue;
            }

            std::cout << "  未知命令 '" << cmd << "'，输入 h 查看帮助\n" << std::flush;
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VisionTestNode>();

    // 在单独线程运行 CLI 输入
    std::thread cli_thread([&node]() { node->run_cli(); });

    // 主线程处理 ROS 回调
    rclcpp::spin(node);

    if (cli_thread.joinable()) {
        cli_thread.join();
    }
    rclcpp::shutdown();
    return 0;
}
