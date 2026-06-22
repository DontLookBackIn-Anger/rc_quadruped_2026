#ifndef SERIAL_DRIVER_TRANSPORTER_INTERFACE_HPP_
#define SERIAL_DRIVER_TRANSPORTER_INTERFACE_HPP_
// std
#include <memory>
#include <string>
namespace fyt::serial_driver
{
//  传输设备接口，用于在嵌入式系统之间传输数据
//  (stm32,c51)和PC
class TransporterInterface
{
public:
  using SharedPtr = std::shared_ptr<TransporterInterface>;
  virtual ~TransporterInterface() = default;
  virtual bool open() = 0;
  virtual void close() = 0;
  virtual bool isOpen() = 0;
  virtual int read(void *buffer, size_t len) = 0;         //  返回recv len>0，如果错误返回<0
  virtual int write(const void *buffer, size_t len) = 0;  //  返回recv len>0，如果错误返回<0
  virtual std::string errorMessage() = 0;                 //  获取open（）返回false时的错误消息
};
}  // namespace fyt::serial_driver
#endif  // SERIAL_DRIVER_TRANSPORTER_INTERFACE_HPP_
