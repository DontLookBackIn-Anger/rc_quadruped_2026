#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/u_int8.hpp"

#include "serial_deiver/msg/rc_dog.hpp"
#include "serial_driver/serial_driver.hpp"

#include <atomic>
#include <cstring>
#include <mutex>

class EcuBridgeNode : public rclcpp::Node
{
public:
  EcuBridgeNode() : Node("ecu_bridge_node")
  {
    // 1. 参数声明（与 YAML 配置文件字段严格一致）
    this->declare_parameter<std::string>("port_name", "/dev/ttyACM0");
    this->declare_parameter<bool>("enable_receive_debug_print", true);
    this->declare_parameter<bool>("enable_send_debug_print", true);
    this->declare_parameter<double>("timestamp_offset", 0.0);

    std::string port = this->get_parameter("port_name").as_string();
    enable_receive_debug_ = this->get_parameter("enable_receive_debug_print").as_bool();
    enable_send_debug_ = this->get_parameter("enable_send_debug_print").as_bool();
    timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();

    // 2. 初始化串口 (115200-8-N-1), 传入调试开关以启用原始帧 hex dump
    try {
      serial_ = std::make_shared<io::SerialDriver>(port, enable_send_debug_, enable_receive_debug_);
      RCLCPP_INFO(this->get_logger(), "Successfully opened serial port: %s", port.c_str());
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", e.what());
      throw;
    }

    // 3. 订阅：底盘控制速度 (geometry_msgs/Twist) — 仅更新缓存
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_vx_ = static_cast<float>(msg->linear.x);
        current_wz_ = static_cast<float>(msg->angular.z);
      });

    // 4. 订阅：气泵和臂控制标志位 — 仅更新缓存
    left_air_pump_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "left_air_pump_cmd", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        left_air_pump_ = msg->data;
      });

    right_air_pump_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "right_air_pump_cmd", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        right_air_pump_ = msg->data;
      });

    left_arm_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "left_arm_cmd", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        left_arm_ = msg->data;
      });

    right_arm_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "right_arm_cmd", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        right_arm_ = msg->data;
      });

    // 5. 发布：吸盘/导航状态数据 (serial_deiver/RcDog)
    dog_data_pub_ = this->create_publisher<serial_deiver::msg::RcDog>("rc_dog_data", 10);

    // 6. 发送定时器 (20Hz = 50ms) — 周期性将缓存值打包发送到串口
    timer_send_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() { this->timer_send_callback(); });

    // 7. 接收轮询定时器 (20Hz = 50ms) — 从串口读取 ECU 上传数据并发布
    timer_publish_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() { this->timer_publish_callback(); });

    // 8. 调试统计定时器 (20Hz) — 输出收发原始帧+解析数据
    timer_debug_stats_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() { this->timer_stats_callback(); });

    RCLCPP_INFO(this->get_logger(),
      "EcuBridgeNode initialized. port=%s, rx_debug=%s, tx_debug=%s, ts_offset=%.3f",
      port.c_str(),
      enable_receive_debug_ ? "ON" : "OFF",
      enable_send_debug_   ? "ON" : "OFF",
      timestamp_offset_);
  }

private:
  // ──────────────────────────────────────────────
  // 定时器：20Hz 将缓存值打包发送到串口
  // ──────────────────────────────────────────────
  void timer_send_callback()
  {
    if (!serial_ || !serial_->isOpen()) return;

    float vx, wz;
    uint8_t left_air_pump, right_air_pump, left_arm, right_arm;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      vx = current_vx_;
      wz = current_wz_;
      left_air_pump = left_air_pump_;
      right_air_pump = right_air_pump_;
      left_arm = left_arm_;
      right_arm = right_arm_;
    }

    serial_->send(vx, wz, left_air_pump, right_air_pump, left_arm, right_arm);
    send_count_per_sec_.fetch_add(1, std::memory_order_relaxed);

    // 存储最近一次发送帧的原始字节，供调试回调使用
    {
      std::lock_guard<std::mutex> lock(tx_frame_mutex_);
      last_tx_frame_[0] = 0xFF;
      std::memcpy(&last_tx_frame_[1], &vx, 4);
      std::memcpy(&last_tx_frame_[5], &wz, 4);
      last_tx_frame_[9]  = left_air_pump;
      last_tx_frame_[10] = right_air_pump;
      last_tx_frame_[11] = left_arm;
      last_tx_frame_[12] = right_arm;
      last_tx_frame_[13] = 0x0D;
      last_tx_vx_ = vx;
      last_tx_wz_ = wz;
      last_tx_left_air_pump_  = left_air_pump;
      last_tx_right_air_pump_ = right_air_pump;
      last_tx_left_arm_  = left_arm;
      last_tx_right_arm_ = right_arm;
    }
  }

  // ──────────────────────────────────────────────
  // 定时器：20Hz 从串口读取 ECU 上传的吸盘数据并发布
  // ──────────────────────────────────────────────
  void timer_publish_callback()
  {
    if (!serial_ || !serial_->isOpen()) return;

    auto pub_msg = serial_deiver::msg::RcDog();

    // 从串口读取线程获取最新值 (atomic, 无需加锁)
    pub_msg.left_object  = serial_->get_left_object();
    pub_msg.right_object = serial_->get_right_object();

    dog_data_pub_->publish(pub_msg);
    rx_count_per_sec_.fetch_add(1, std::memory_order_relaxed);

    if (enable_receive_debug_) {
      // 获取原始帧字节用于调试输出
      uint8_t rx_raw[4] = {0};
      bool has_frame = serial_->get_last_rx_frame(rx_raw);

      if (has_frame) {
        RCLCPP_INFO(this->get_logger(),
          "[RX] raw: %02x %02x %02x %02x | left_object=%u right_object=%u",
          static_cast<unsigned>(rx_raw[0]), static_cast<unsigned>(rx_raw[1]),
          static_cast<unsigned>(rx_raw[2]), static_cast<unsigned>(rx_raw[3]),
          pub_msg.left_object, pub_msg.right_object);
      } else {
        RCLCPP_INFO(this->get_logger(),
          "[RX] (no valid frame yet) | left_object=%u right_object=%u",
          pub_msg.left_object, pub_msg.right_object);
      }
    }
  }

  // ──────────────────────────────────────────────
  // 定时器：20Hz 输出收发原始帧 + 解析数据
  // ──────────────────────────────────────────────
  void timer_stats_callback()
  {
    int tx_count = send_count_per_sec_.exchange(0, std::memory_order_relaxed);
    int rx_count = rx_count_per_sec_.exchange(0, std::memory_order_relaxed);

    if (enable_send_debug_ || enable_receive_debug_) {
      // ── TX 原始帧 + 解析字段 ──
      uint8_t tx_raw[14] = {0};
      float tx_vx = 0, tx_wz = 0;
      uint8_t tx_lp = 0, tx_rp = 0, tx_la = 0, tx_ra = 0;
      bool has_tx = false;
      {
        std::lock_guard<std::mutex> lock(tx_frame_mutex_);
        if (last_tx_frame_[0] != 0) {
          std::memcpy(tx_raw, last_tx_frame_, 14);
          tx_vx = last_tx_vx_;
          tx_wz = last_tx_wz_;
          tx_lp = last_tx_left_air_pump_;
          tx_rp = last_tx_right_air_pump_;
          tx_la = last_tx_left_arm_;
          tx_ra = last_tx_right_arm_;
          has_tx = true;
        }
      }

      // ── RX 原始帧 + 解析字段 ──
      uint8_t rx_raw[4] = {0};
      bool has_rx = serial_ ? serial_->get_last_rx_frame(rx_raw) : false;
      uint8_t rx_left  = serial_ ? serial_->get_left_object()  : 0;
      uint8_t rx_right = serial_ ? serial_->get_right_object() : 0;

      // ── 格式化输出 ──
      if (enable_send_debug_ && has_tx) {
        RCLCPP_INFO(this->get_logger(),
          "[TX] raw: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x"
          " | vx=%.3f wz=%.3f L_pump=%u R_pump=%u L_arm=%u R_arm=%u"
          " (count=%d)",
          static_cast<unsigned>(tx_raw[0]),  static_cast<unsigned>(tx_raw[1]),
          static_cast<unsigned>(tx_raw[2]),  static_cast<unsigned>(tx_raw[3]),
          static_cast<unsigned>(tx_raw[4]),  static_cast<unsigned>(tx_raw[5]),
          static_cast<unsigned>(tx_raw[6]),  static_cast<unsigned>(tx_raw[7]),
          static_cast<unsigned>(tx_raw[8]),  static_cast<unsigned>(tx_raw[9]),
          static_cast<unsigned>(tx_raw[10]), static_cast<unsigned>(tx_raw[11]),
          static_cast<unsigned>(tx_raw[12]), static_cast<unsigned>(tx_raw[13]),
          static_cast<double>(tx_vx), static_cast<double>(tx_wz),
          static_cast<unsigned>(tx_lp), static_cast<unsigned>(tx_rp),
          static_cast<unsigned>(tx_la), static_cast<unsigned>(tx_ra),
          tx_count);
      } else if (enable_send_debug_ && !has_tx) {
        RCLCPP_INFO(this->get_logger(), "[TX] (no frame sent yet) (count=%d)", tx_count);
      }

      if (enable_receive_debug_ && has_rx) {
        RCLCPP_INFO(this->get_logger(),
          "[RX] raw: %02x %02x %02x %02x | left_object=%u right_object=%u (count=%d)",
          static_cast<unsigned>(rx_raw[0]), static_cast<unsigned>(rx_raw[1]),
          static_cast<unsigned>(rx_raw[2]), static_cast<unsigned>(rx_raw[3]),
          static_cast<unsigned>(rx_left), static_cast<unsigned>(rx_right),
          rx_count);
      } else if (enable_receive_debug_ && !has_rx) {
        RCLCPP_INFO(this->get_logger(), "[RX] (no valid frame yet) (count=%d)", rx_count);
      }
    }
  }

  // ── 共享数据（由 data_mutex_ 保护） ──────────
  float current_vx_ = 0.0f;
  float current_wz_ = 0.0f;
  uint8_t left_air_pump_ = 0;
  uint8_t right_air_pump_ = 0;
  uint8_t left_arm_ = 0;
  uint8_t right_arm_ = 0;
  mutable std::mutex data_mutex_;

  // ── 调试开关（从参数加载，初始化后不可变） ──
  bool enable_receive_debug_ = true;
  bool enable_send_debug_    = true;
  double timestamp_offset_   = 0.0;

  // ── 统计计数器 (atomic 避免 data race) ───────
  std::atomic<int> send_count_per_sec_{0};
  std::atomic<int> rx_count_per_sec_{0};

  // ── 最近一次发送帧的原始字节与解析值（调试用）─
  uint8_t last_tx_frame_[14] = {0};
  float last_tx_vx_ = 0.0f;
  float last_tx_wz_ = 0.0f;
  uint8_t last_tx_left_air_pump_  = 0;
  uint8_t last_tx_right_air_pump_ = 0;
  uint8_t last_tx_left_arm_  = 0;
  uint8_t last_tx_right_arm_ = 0;
  mutable std::mutex tx_frame_mutex_;

  // ── 串口驱动 ──────────────────────────────────
  std::shared_ptr<io::SerialDriver> serial_;

  // ── ROS 2 接口 ────────────────────────────────
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr left_air_pump_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr right_air_pump_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr left_arm_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr right_arm_sub_;
  rclcpp::Publisher<serial_deiver::msg::RcDog>::SharedPtr dog_data_pub_;
  rclcpp::TimerBase::SharedPtr timer_send_;
  rclcpp::TimerBase::SharedPtr timer_publish_;
  rclcpp::TimerBase::SharedPtr timer_debug_stats_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EcuBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
