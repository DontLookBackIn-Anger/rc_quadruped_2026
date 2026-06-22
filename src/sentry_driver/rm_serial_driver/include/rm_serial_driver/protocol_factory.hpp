#ifndef SERIAL_DRIVER_PROTOCOL_FACTORY_HPP_
#define SERIAL_DRIVER_PROTOCOL_FACTORY_HPP_

#include <memory>
#include <string_view>

#include "rm_serial_driver/protocol.hpp"
#include "rm_serial_driver/protocol/variable_robot_protocol.hpp"
//  协议工厂
namespace fyt::serial_driver
{
class ProtocolFactory
{
public:
  ProtocolFactory() = delete; //  用于显式禁止该类被实例化
  // Factory method to create a protocol
  static std::unique_ptr<protocol::Protocol> createProtocol(std::string_view protocol_type,std::string_view port_name,bool enable_data_print)
  {
    if(protocol_type == "variable_robot_pp")
    {
      return std::make_unique<protocol::ProtocolVariableRobotPp>(port_name, enable_data_print);
    }
    return nullptr;
  }
};
};      // namespace fyt::serial_driver
#endif  // SERIAL_DRIVER_PROTOCOL_FACTORY_HPP_
