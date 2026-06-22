#ifndef SERIAL_DRIVER_VARIABLE_PACKET_HPP_
#define SERIAL_DRIVER_VARIABLE_PACKET_HPP_

// std
#include <cstring>
#include <memory>
#include <vector>

namespace fyt::serial_driver
{
//  变长数据包封装
//  [head_byte(0xff), packet_id, ...(data_bytes)..., tail_byte(0x0d)]
//  数据包长度 = 1(帧头) + 1(packet_id) + data_size + 1(帧尾)
class VariablePacket
{
public:
  using SharedPtr = std::shared_ptr<VariablePacket>;
  // 构造函数：根据数据大小创建数据包
  explicit VariablePacket(size_t data_size = 0)
  {
    // 最小长度：帧头(1) + packet_id(1) + 帧尾(1) = 3
    size_t total_size = 3 + data_size;
    buffer_.resize(total_size);
    buffer_[0] = 0xff;                    // 帧头
    buffer_[total_size - 1] = 0x0d;       // 帧尾
    // 中间部分初始化为0
    if (data_size > 0)
    {
      memset(buffer_.data() + 2, 0, data_size);
    }
  }
  
  // 从字节流构造（用于接收）
  VariablePacket(const uint8_t* data, size_t len)
  {
    buffer_.assign(data, data + len);
  }

public:
  // 获取数据包总长度
  size_t size() const
  {
    return buffer_.size();
  }
  
  // 获取数据部分长度（不包括帧头、packet_id和帧尾）
  size_t dataSize() const
  {
    if (buffer_.size() < 3)
      return 0;
    return buffer_.size() - 3;  // 总长度 - 帧头(1) - packet_id(1) - 帧尾(1)
  }
  
  // 清除数据部分（保留帧头帧尾）
  void clear()
  {
    if (buffer_.size() >= 3)
    {
      memset(buffer_.data() + 2, 0, buffer_.size() - 3);
    }
  }
  
  // 从字节流复制
  void copyFrom(const void* src, size_t len)
  {
    buffer_.resize(len);
    memcpy(buffer_.data(), src, len);
  }
  
  // 获取缓冲区指针
  const uint8_t* buffer() const
  {
    return buffer_.data();
  }
  
  uint8_t* buffer()
  {
    return buffer_.data();
  }
  
  // 设置 packet_id
  void setPacketId(uint8_t packet_id)
  {
    if (buffer_.size() >= 2)
    {
      buffer_[1] = packet_id;
    }
  }
  
  // 获取 packet_id
  uint8_t getPacketId() const
  {
    if (buffer_.size() >= 2)
    {
      return buffer_[1];
    }
    return 0;
  }
  
  // 装载数据（从指定索引开始）
  template <typename T>
  bool loadData(T const &data, size_t index)
  {
    size_t data_len = sizeof(T);
    // index 是相对于数据部分的索引（不包括帧头和packet_id）
    // 实际缓冲区位置 = 2(帧头+packet_id) + index
    size_t actual_index = 2 + index;
    if (actual_index + data_len <= buffer_.size() - 1)  // -1 因为要保留帧尾
    {
      memcpy(buffer_.data() + actual_index, &data, data_len);
      return true;
    }
    return false;
  }
  
  // 解析数据（从指定索引开始）
  template <typename T>
  bool unloadData(T &data, size_t index) const
  {
    size_t data_len = sizeof(T);
    // index 是相对于数据部分的索引（不包括帧头和packet_id）
    // 实际缓冲区位置 = 2(帧头+packet_id) + index
    size_t actual_index = 2 + index;
    if (actual_index + data_len <= buffer_.size() - 1)  // -1 因为要保留帧尾
    {
      memcpy(&data, buffer_.data() + actual_index, data_len);
      return true;
    }
    return false;
  }
  
  // 从结构体直接装载数据（自动设置数据包大小）
  template <typename T>
  void loadFromStruct(uint8_t packet_id, const T& data_struct)
  {
    size_t data_size = sizeof(T);
    buffer_.resize(3 + data_size);  // 帧头 + packet_id + 数据 + 帧尾
    buffer_[0] = 0xff;
    buffer_[1] = packet_id;
    memcpy(buffer_.data() + 2, &data_struct, data_size);
    buffer_[buffer_.size() - 1] = 0x0d;
  }
  
  // 解析数据到结构体
  template <typename T>
  bool unloadToStruct(T& data_struct) const
  {
    size_t data_size = sizeof(T);
    if (buffer_.size() < 3 + data_size)
    {
      return false;
    }
    memcpy(&data_struct, buffer_.data() + 2, data_size);
    return true;
  }

private:
  std::vector<uint8_t> buffer_;
};

}  // namespace fyt::serial_driver

#endif  // SERIAL_DRIVER_VARIABLE_PACKET_HPP_
