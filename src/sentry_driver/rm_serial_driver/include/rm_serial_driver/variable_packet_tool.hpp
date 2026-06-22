#ifndef SERIAL_DRIVER_VARIABLE_PACKET_TOOL_HPP_
#define SERIAL_DRIVER_VARIABLE_PACKET_TOOL_HPP_

// std
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
// project
#include "rm_serial_driver/variable_packet.hpp"
#include "rm_serial_driver/transporter_interface.hpp"
#include "rm_utils/logger/log.hpp"

//  变长串口包工具

namespace fyt::serial_driver
{
class VariablePacketTool
{
public:
  using SharedPtr = std::shared_ptr<VariablePacketTool>;
  
  VariablePacketTool() = delete;
  explicit VariablePacketTool(std::shared_ptr<TransporterInterface> transporter) 
    : transporter_(transporter)
  {
    if (!transporter)
    {
      throw std::invalid_argument("transporter is nullptr");
    }
    FYT_REGISTER_LOGGER("serial_driver", "~/fyt2024-log", INFO);
    recv_buf_len_ = 0;
    recv_buffer_.resize(256);  // 接收缓存区，最大256字节
  }
  
  ~VariablePacketTool()
  {
    enableRealtimeSend(false);
  }
  
  bool isOpen()
  {
    return transporter_->isOpen();
  }
  
  bool open()
  {
    if (transporter_->isOpen())
    {
      return true;
    }
    return transporter_->open();
  }
  
  void enableRealtimeSend(bool enable);
  void enableDataPrint(bool enable)
  {
    use_data_print_ = enable;
  }
  
  bool sendPacket(const VariablePacket &packet);
  bool recvPacket(VariablePacket &packet);
  
  std::string getErrorMessage()
  {
    return transporter_->errorMessage();
  }

private:
  bool findPacketInBuffer(size_t& packet_start, size_t& packet_len);
  bool simpleSendPacket(const VariablePacket &packet);

private:
  std::shared_ptr<TransporterInterface> transporter_;
  // 数据
  uint8_t tmp_buffer_[256];        // 临时缓存区
  std::vector<uint8_t> recv_buffer_;  // 接收缓存区
  size_t recv_buf_len_;             // 接收数据长度
  // 实时数据发送
  bool use_realtime_send_{false};
  bool use_data_print_{false};
  std::mutex realtime_send_mut_;
  std::unique_ptr<std::thread> realtime_send_thread_;
  std::queue<VariablePacket> realtime_packets_;
};

// 在接收缓存中查找完整的数据包
// 返回：是否找到，packet_start=数据包起始位置，packet_len=数据包长度
inline bool VariablePacketTool::findPacketInBuffer(size_t& packet_start, size_t& packet_len)
{
  // 最小数据包长度：帧头(1) + packet_id(1) + 帧尾(1) = 3
  if (recv_buf_len_ < 3)
  {
    return false;
  }
  
  // 查找帧头 0xff
  for (size_t i = 0; i <= recv_buf_len_ - 3; ++i)
  {
    if (recv_buffer_[i] == 0xff)
    {
      // 找到帧头，继续查找帧尾 0x0d
      // 从帧头后至少2个字节开始查找（packet_id + 至少1字节数据）
      for (size_t j = i + 2; j < recv_buf_len_; ++j)
      {
        if (recv_buffer_[j] == 0x0d)
        {
          // 找到帧尾，计算数据包长度
          packet_start = i;
          packet_len = j - i + 1;
          
          // 验证：最小长度应该是3
          if (packet_len >= 3)
          {
            return true;
          }
        }
      }
    }
  }
  
  return false;
}

inline bool VariablePacketTool::simpleSendPacket(const VariablePacket &packet)
{
  size_t packet_size = packet.size();
  if (transporter_->write(packet.buffer(), packet_size) == static_cast<int>(packet_size))
  {
    return true;
  }
  else
  {
    FYT_ERROR("serial_driver", "transporter_->write() failed");
    transporter_->close();
    transporter_->open();
    return false;
  }
}

inline void VariablePacketTool::enableRealtimeSend(bool enable)
{
  if (enable == use_realtime_send_)
  {
    return;
  }
  if (enable)
  {
    use_realtime_send_ = true;
    realtime_send_thread_ = std::make_unique<std::thread>([&]()
    {
      VariablePacket packet(0);
      while (use_realtime_send_)
      {
        bool empty = true;
        {
          std::lock_guard<std::mutex> lock(realtime_send_mut_);
          empty = realtime_packets_.empty();
          if (!empty)
          {
            packet = realtime_packets_.front();
            realtime_packets_.pop();
          }
        }
        if (!empty)
        {
          simpleSendPacket(packet);
        }
        else
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    });
  }
  else
  {
    use_realtime_send_ = false;
    if (realtime_send_thread_)
    {
      realtime_send_thread_->join();
      realtime_send_thread_.reset();
    }
  }
}

inline bool VariablePacketTool::sendPacket(const VariablePacket &packet)
{
  if (use_realtime_send_)
  {
    std::lock_guard<std::mutex> lock(realtime_send_mut_);
    realtime_packets_.push(packet);
    return true;
  }
  else
  {
    return simpleSendPacket(packet);
  }
}

//  接收数据包
inline bool VariablePacketTool::recvPacket(VariablePacket &packet)
{
  // 先尝试从缓存中查找完整的数据包
  size_t packet_start = 0;
  size_t packet_len = 0;
  if (findPacketInBuffer(packet_start, packet_len))
  {
    // 找到完整数据包，提取出来
    packet.copyFrom(recv_buffer_.data() + packet_start, packet_len);
    
    // 更新接收缓存：移除已处理的数据包
    size_t remaining = recv_buf_len_ - (packet_start + packet_len);
    if (remaining > 0)
    {
      memmove(recv_buffer_.data(),recv_buffer_.data() + packet_start + packet_len,remaining);
    }
    recv_buf_len_ = remaining;
    return true;
  }
  
  // 缓存中没有完整数据包，尝试从串口读取
  int recv_len = transporter_->read(tmp_buffer_, 256);
  if (recv_len > 0)
  {
    // 打印数据（如果启用）
    if (use_data_print_)
    {
      for (int i = 0; i < recv_len; i++)
      {
        std::cout << std::hex << static_cast<int>(tmp_buffer_[i]) << " ";
      }
      std::cout << "\n";
    }
    
    // 检查缓存区是否足够大
    if (recv_buf_len_ + recv_len > recv_buffer_.size())
    {
      // 缓存溢出，保留最后一部分数据
      if (recv_buf_len_ > 0)
      {
        // 尝试在现有缓存中查找数据包
        if (findPacketInBuffer(packet_start, packet_len))
        {
          packet.copyFrom(recv_buffer_.data() + packet_start, packet_len);
          size_t remaining = recv_buf_len_ - (packet_start + packet_len);
          if (remaining > 0)
          {
            memmove(recv_buffer_.data(),recv_buffer_.data() + packet_start + packet_len,remaining);
          }
          recv_buf_len_ = remaining;
          
          // 将新接收的数据添加到缓存
          if (recv_buf_len_ + recv_len <= recv_buffer_.size())
          {
            memcpy(recv_buffer_.data() + recv_buf_len_, tmp_buffer_, recv_len);
            recv_buf_len_ += recv_len;
          }
          return true;
        }
      }
      
      // 缓存溢出且未找到数据包，清空缓存
      FYT_WARN("serial_driver", "Receive buffer overflow, clearing buffer");
      recv_buf_len_ = 0;
    }
    
    // 将新接收的数据添加到缓存
    memcpy(recv_buffer_.data() + recv_buf_len_, tmp_buffer_, recv_len);
    recv_buf_len_ += recv_len;
    
    // 再次尝试查找完整数据包
    if (findPacketInBuffer(packet_start, packet_len))
    {
      packet.copyFrom(recv_buffer_.data() + packet_start, packet_len);
      
      // 更新接收缓存
      size_t remaining = recv_buf_len_ - (packet_start + packet_len);
      if (remaining > 0)
      {
        memmove(recv_buffer_.data(),recv_buffer_.data() + packet_start + packet_len,remaining);
      }
      recv_buf_len_ = remaining;
      return true;
    }
    
    // 仍未找到完整数据包，返回false
    return false;
  }
  else if (recv_len < 0)
  {
    FYT_ERROR("serial_driver", "transporter_->read() failed");
    // reconnect
    transporter_->close();
    transporter_->open();
    return false;
  }
  
  return false;
}

}  // namespace fyt::serial_driver

#endif  // SERIAL_DRIVER_VARIABLE_PACKET_TOOL_HPP_