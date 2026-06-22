#ifndef SERIAL_DRIVER__VARIABLE_ROBOT_PROTOCOL_HPP_
#define SERIAL_DRIVER__VARIABLE_ROBOT_PROTOCOL_HPP_

#include <memory>
#include <string_view>
#include <functional>
#include <vector>
#include <cstdint>
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>

#include "rm_serial_driver/protocol.hpp"
#include "rm_serial_driver/variable_packet_tool.hpp"
#include "rm_serial_driver/variable_robot_packet_typedef.hpp"

namespace fyt::serial_driver::protocol
{
// Variable Robot PP ROS2 通信协议
// 使用 VariablePacketTool 进行通信（变长数据包，不使用 CRC 校验）
// 支持多数据包类型，通过 packet_id 区分
// 数据包长度根据结构体大小自动确定：帧头(1) + packet_id(1) + 数据 + 帧尾(1)
class ProtocolVariableRobotPp : public Protocol
{
public:
  explicit ProtocolVariableRobotPp(std::string_view port_name, bool enable_data_print);
  ~ProtocolVariableRobotPp();

  // Protocol 接口实现
  void send(const rm_interfaces::msg::GimbalCmd &data) override;
  bool receive(rm_interfaces::msg::SerialReceiveData &data) override;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> getSubscriptions(rclcpp::Node::SharedPtr node) override;
  std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr> getClients(rclcpp::Node::SharedPtr node) const override;
  std::string getErrorMessage() override
  {
    return packet_tool_->getErrorMessage();
  }

  // 扩展接口：发送机器人命令数据（变长，根据结构体大小自动确定长度）
  void sendRobotCmd(const variable_robot_ros2::SendRobotCmdData &cmd_data);
  
  // 扩展接口：接收数据包（返回数据包 ID 和 VariablePacket 对象）
  using ReceiveCallback = std::function<void(uint8_t id, VariablePacket &packet)>;
  void registerReceiveCallback(ReceiveCallback callback)
  {
    receive_callback_ = callback;
  }
  
  // 检查串口是否打开
  bool isOpen() const
  {
    return packet_tool_->isOpen();
  }
  
  // 设置是否启用发送调试输出（每秒统计输出）
  void setEnableSendDebugPrint(bool enable)
  {
    enable_send_debug_print_ = enable;
  }
  
  // 根据 packet_id 解析数据包到对应的结构体（公共方法，供外部调用）
  bool parsePacket(uint8_t packet_id, VariablePacket &packet, void *data_struct);

private:
  // 数据包工具（使用变长数据包）
  VariablePacketTool::SharedPtr packet_tool_;
  bool enable_data_print_;
  bool enable_send_debug_print_;  // 是否启用发送调试输出（每秒统计输出）
  
  // 接收回调
  ReceiveCallback receive_callback_;
  
  // 发送线程相关
  std::thread send_thread_;
  std::mutex send_data_mutex_;
  std::atomic<bool> thread_running_;
  variable_robot_ros2::SendRobotCmdData send_robot_cmd_data_;
  
  // 接收线程相关
  std::thread receive_thread_;
  
  // 线程函数
  void sendDataThread();
  void receiveDataThread();
  
  // 数据包映射：将 variable_robot_ros2 的发送结构体映射到 VariablePacket
  void packSendData(const variable_robot_ros2::SendRobotCmdData &cmd_data, VariablePacket &packet);
  bool unpackReceiveData(VariablePacket &packet, uint8_t &packet_id, std::vector<uint8_t> &data);
  
  // 从 VariablePacket 中解析特定类型的数据包
  // 注意：variable_robot_pp 协议内部解析使用 variable_robot_ros2 的数据结构
  bool unpackRmul2026Data(VariablePacket &packet, variable_robot_ros2::ReceiveRmul2026Data &rmul2026_data);
  bool unpackImuData(VariablePacket &packet, variable_robot_ros2::ReceiveImuData &imu_data);
  bool unpackGameStatusData(VariablePacket &packet, variable_robot_ros2::ReceiveGameStatusData &game_status);
  bool unpackEventData(VariablePacket &packet, variable_robot_ros2::ReceiveEventData &event_data);
  bool unpackAllRobotHpData(VariablePacket &packet, variable_robot_ros2::ReceiveAllRobotHpData &all_robot_hp);
  bool unpackGroundRobotPositionData(VariablePacket &packet, variable_robot_ros2::ReceiveGroundRobotPosition &ground_robot_position);
  bool unpackRfidStatusData(VariablePacket &packet, variable_robot_ros2::ReceiveRfidStatus &rfid_status);
  bool unpackRobotStatusData(VariablePacket &packet, variable_robot_ros2::ReceiveRobotStatus &robot_status);
  bool unpackBuffData(VariablePacket &packet, variable_robot_ros2::ReceiveBuff &buff);
};

}  // namespace fyt::serial_driver::protocol

#endif  // SERIAL_DRIVER__VARIABLE_ROBOT_PROTOCOL_HPP_
