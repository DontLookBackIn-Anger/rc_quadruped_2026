#ifndef SERIAL_DRIVER_PROTOCOL_HPP_
#define SERIAL_DRIVER_PROTOCOL_HPP_

// std
#include <memory>
#include <string>
#include <string_view>
// ros2
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
// project
#include "rm_interfaces/msg/chassis_cmd.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/srv/set_mode.hpp"

namespace fyt::serial_driver
{
namespace protocol
{
typedef enum : unsigned char { Fire = 0x01, NotFire = 0x00 } FireState;

// Protocol interface
class Protocol
{
public:
  virtual ~Protocol() = default;
  virtual void send(const rm_interfaces::msg::GimbalCmd &data) = 0;                                                               // 发送云台命令
  virtual bool receive(rm_interfaces::msg::SerialReceiveData &data) = 0;                                                          // 从串口接收数据
  virtual std::vector<rclcpp::SubscriptionBase::SharedPtr> getSubscriptions(rclcpp::Node::SharedPtr node) = 0;                    // 为SerialDriverNode创建订阅
  virtual std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr> getClients(rclcpp::Node::SharedPtr node) const = 0; // 为SerialDriverNode创建setMode客户端
  virtual std::string getErrorMessage() = 0;
private:
};
}  // namespace protocol
}  // namespace fyt::serial_driver
#endif  // SERIAL_DRIVER_PROTOCOLS_HPP_
