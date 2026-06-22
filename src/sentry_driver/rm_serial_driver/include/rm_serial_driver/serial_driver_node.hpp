#ifndef SERIAL_DRIVER_SERIAL_DRIVER_NODE_HPP_
#define SERIAL_DRIVER_SERIAL_DRIVER_NODE_HPP_

// std
#include <memory>
#include <thread>
#include <unordered_map>

// ros2
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

// project
#include "rm_utils/heartbeat.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/srv/set_mode.hpp"
#include "rm_serial_driver/variable_packet_tool.hpp"
#include "rm_serial_driver/protocol.hpp"
#include "rm_serial_driver/protocol_factory.hpp"
#include "rm_serial_driver/transporter_interface.hpp"
#include "rm_serial_driver/protocol/variable_robot_protocol.hpp"
#include "rm_serial_driver/variable_robot_packet_typedef.hpp"
#include "sentry_interfaces/msg/game_status.hpp"
#include "sentry_interfaces/msg/robot_status.hpp"
#include "sentry_interfaces/msg/robot_event.hpp"
#include "sentry_interfaces/msg/robot_hp.hpp"
#include "sentry_interfaces/msg/robot_position.hpp"
#include "sentry_interfaces/msg/robot_rfid.hpp"
#include "sentry_interfaces/msg/robot_buff.hpp"
#include "sentry_interfaces/msg/rmul2026_data.hpp"
#include "example_interfaces/msg/float64.hpp"
#include "example_interfaces/msg/u_int8.hpp"

namespace fyt::serial_driver
{

// 串口驱动节点的封装类
// 通过 Protocol 类实现二次开发
class SerialDriverNode : public rclcpp::Node
{
public:
  explicit SerialDriverNode(const rclcpp::NodeOptions &options);
  ~SerialDriverNode();
  void listenLoop();
  void init();
  // Param client to set detect_color
  struct SetModeClient
  {
    SetModeClient(rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr p) : ptr(p)
    {
    }
    std::atomic<bool> on_waiting = false;
    std::atomic<int> mode = 0;
    rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr ptr;
  };
  std::unordered_map<std::string, SetModeClient> set_mode_clients_;
  void setMode(SetModeClient &client, const uint8_t mode);
  
  // variable_robot_pp 协议专用函数
  void createVariableRobotPpPublishers();
  void registerVariableRobotPpCallback();
  
private:
  // Heartbeat
  HeartBeatPublisher::SharedPtr heartbeat_;
  std::unique_ptr<std::thread> listen_thread_;
  // Protocol
  std::unique_ptr<protocol::Protocol> protocol_;
  std::string target_frame_;
  std::string protocol_type_;
  bool enable_data_print_;           // 控制协议/底层是否输出调试信息
  bool enable_publish_debug_print_;  // 控制 publish 相关调试输出
  bool enable_send_debug_print_;     // 控制发送数据调试输出

  // Subscriptions
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;

  // TF Broadcaster
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Publisher
  rclcpp::Publisher<rm_interfaces::msg::SerialReceiveData>::SharedPtr serial_receive_data_pub_;

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::GameStatus>::SharedPtr game_status_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::RobotEvent>::SharedPtr robot_event_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::RobotHp>::SharedPtr robot_hp_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::RobotPosition>::SharedPtr robot_position_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::RobotRfid>::SharedPtr robot_rfid_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::RobotStatus>::SharedPtr robot_status_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::RobotBuff>::SharedPtr robot_buff_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::Rmul2026Data>::SharedPtr rmul2026_data_pub_;

  // timestamp_offset 参数（保留用于其他用途）
  double timestamp_offset_ = 0;
  
  // variable_robot_pp 数据处理函数
  void handleReceiveVariablePacket(uint8_t packet_id, fyt::serial_driver::VariablePacket &packet);
  void publishImuYaw0Data(const variable_robot_ros2::ReceiveImuData &imu_data);
  void publishJointStateFromImus();
  void publishGameStatus(const variable_robot_ros2::ReceiveGameStatusData &game_status);
  void publishEventData(const variable_robot_ros2::ReceiveEventData &event_data);
  void publishAllRobotHp(const variable_robot_ros2::ReceiveAllRobotHpData &all_robot_hp);
  void publishGroundRobotPosition(const variable_robot_ros2::ReceiveGroundRobotPosition &ground_robot_position);
  void publishRfidStatus(const variable_robot_ros2::ReceiveRfidStatus &rfid_status);
  void publishRobotStatus(const variable_robot_ros2::ReceiveRobotStatus &robot_status);
  void publishBuff(const variable_robot_ros2::ReceiveBuff &buff);
  void publishRmul2026Data(const variable_robot_ros2::ReceiveRmul2026Data &rmul2026_data);
  
  // 用于存储云台关节状态
  double last_gimbal_pitch_odom_joint_  = 0.0;
  double last_gimbal_yaw0_odom_joint_   = 0.0;
  double last_gimbal_yaw1_odom_joint_   = 0.0;
  
  // 用于 publishRobotStatus 中计算 is_hp_deduced
  uint16_t last_hp_ = 0;

  // 用于存储IMU数据（用于关节位置计算）
  double imu_gimbal_pitch_ = 0.0;  // 云台顶端IMU的pitch
  double imu_gimbal_yaw1_  = 0.0;  // 云台顶端IMU的yaw（即yaw1）
  double imu_yaw0_yaw_     = 0.0;  // yaw0的IMU的yaw（即yaw0）
  
  // 用于连续角度累积（处理 -π 到 π 的跳变）- 仅用于yaw1（如果yaw1是相对角度）
  double last_yaw1_angle_       = 0.0;    // 上一次yaw1的角度，用于计算角度差
  bool yaw1_angle_initialized_  = false;  // yaw1角度是否已初始化
  
  // IMU数据更新标志位（用于判断IMU数据是否已更新，避免0.0值被误判为未更新）
  bool imu_gimbal_pitch_updated_  = false;  // 云台顶端IMU的pitch是否已更新
  bool imu_gimbal_yaw1_updated_   = false;  // 云台顶端IMU的yaw1是否已更新
  bool imu_yaw0_yaw_updated_      = false;  // yaw0的IMU的yaw是否已更新
  
};

}  // namespace fyt::serial_driver
#endif  // SERIAL_DRIVER_SERIAL_DRIVER_NODE_HPP_