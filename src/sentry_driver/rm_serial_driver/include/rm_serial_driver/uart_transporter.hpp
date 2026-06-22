#ifndef SERIAL_DRIVER_UART_TRANSPORTER_HPP_
#define SERIAL_DRIVER_UART_TRANSPORTER_HPP_

#include <string>
#include "rm_serial_driver/transporter_interface.hpp"
namespace fyt::serial_driver
{
// 串口数据传输设备，符合通用传输接口。
class UartTransporter : public TransporterInterface
{
public:
  UartTransporter(const std::string &device_path = "/dev/ttyUSB0",
                                int speed = 115200,
                                int flow_ctrl = 0,
                                int databits = 8,
                                int stopbits = 1,
                                int parity = 'N')
  : device_path_(device_path), speed_(speed), flow_ctrl_(flow_ctrl), databits_(databits), stopbits_(stopbits), parity_(parity)
  {

  }
  bool open() override;
  void close() override;
  bool isOpen() override;
  int read(void *buffer, size_t len) override;
  int write(const void *buffer, size_t len) override;
  std::string errorMessage() override
  {
    return error_message_;
  }
private:
  bool setParam(int speed = 115200, int flow_ctrl = 0, int databits = 0, int stopbits = 1, int parity = 'N');
private:
  int fd_{-1};                //  设备文件描述符
  bool is_open_{false};       //  设备状态
  std::string error_message_; //  错误信息
  std::string device_path_;   //  设备参数
  int speed_;                 //  波特率
  int flow_ctrl_;             //  数据流
  int databits_;              //  数据位
  int stopbits_;              //  停止位
  int parity_;                //  校验位
};

}  // namespace fyt::serial_driver
#endif  // SERIAL_DRIVER_UART_TRANSPORTER_HPP_
