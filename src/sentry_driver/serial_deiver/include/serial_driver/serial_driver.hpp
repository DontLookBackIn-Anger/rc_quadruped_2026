#ifndef IO__SERIAL_DRIVER_HPP
#define IO__SERIAL_DRIVER_HPP

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace io
{

#pragma pack(push, 1)
// ROS 2 下发给底盘的控制帧 (共 14 bytes)
// 协议: 0xFF + vx(4) + wz(4) + left_air_pump(1) + right_air_pump(1) + left_arm(1) + right_arm(1) + 0x0D
struct CmdToEcuFrame
{
  uint8_t head;              // 0xFF (1字节)
  float vx;                  // 线速度 linear.x (4字节)
  float wz;                  // 角速度 angular.z (4字节)
  uint8_t left_air_pump;     // 左气泵 0=松 1=吸 (1字节)
  uint8_t right_air_pump;    // 右气泵 0=松 1=吸 (1字节)
  uint8_t left_arm;          // 左臂 0=抬起 1=放下 (1字节)
  uint8_t right_arm;         // 右臂 0=抬起 1=放下 (1字节)
  uint8_t tail;              // 0x0D (1字节)
};

// 底盘上传给 ROS 2 的状态帧 (共 4 bytes)
struct EcuToVisionFrame
{
  uint8_t head;          // 0xFF
  uint8_t left_object;   // 左吸盘吸取物体
  uint8_t right_object;  // 右吸盘吸取物体
  uint8_t tail;          // 0x0D
};
#pragma pack(pop)

static_assert(sizeof(CmdToEcuFrame) == 14, "CmdToEcuFrame layout must be 14 bytes");
static_assert(sizeof(EcuToVisionFrame) == 4, "EcuToVisionFrame layout must be 4 bytes");

class SerialDriver
{
public:
  explicit SerialDriver(const std::string & port, bool trace_tx = false, bool trace_rx = false);
  ~SerialDriver();

  SerialDriver(const SerialDriver &) = delete;
  SerialDriver & operator=(const SerialDriver &) = delete;

  bool isOpen() const { return open_; }

  // 发送 vx, wz 和 气泵/臂控制标志位
  void send(float vx, float wz, uint8_t left_air_pump, uint8_t right_air_pump,
            uint8_t left_arm, uint8_t right_arm);

  // 获取左右吸盘状态
  uint8_t get_left_object() const { return left_object_.load(std::memory_order_acquire); }
  uint8_t get_right_object() const { return right_object_.load(std::memory_order_acquire); }

  // 获取最近一次接收帧的原始字节（用于调试输出）
  // 返回 true 表示有合法帧数据，buf 至少需要 4 字节
  bool get_last_rx_frame(uint8_t * buf) const;

private:
  void read_thread();
  bool read_exact(uint8_t * buf, size_t n);
  void try_parse_after_head();

  std::string port_;
  int fd_ = -1; 

  std::atomic<bool> quit_{false};
  std::thread thread_;
  mutable std::mutex send_mutex_;

  std::atomic<uint8_t> left_object_{0};
  std::atomic<uint8_t> right_object_{0};

  // 最近一次接收帧原始字节: [0xFF, left, right, 0x0D]
  uint8_t last_rx_frame_[4] = {0, 0, 0, 0};
  mutable std::mutex rx_frame_mutex_;

  bool trace_tx_ = false;
  bool trace_rx_ = false;
  bool open_ = false;
};

}  // namespace io

#endif