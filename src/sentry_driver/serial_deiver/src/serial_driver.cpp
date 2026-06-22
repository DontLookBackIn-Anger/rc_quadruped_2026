#include "serial_driver/serial_driver.hpp"

#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace io
{

SerialDriver::SerialDriver(const std::string & port, bool trace_tx, bool trace_rx)
  : port_(port), trace_tx_(trace_tx), trace_rx_(trace_rx)
{
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY);
  if (fd_ < 0) {
    const int err = errno;
    std::string msg = "SerialDriver: cannot open " + port_ + " errno=" + std::to_string(err);
    if (err == EBUSY) msg += " (EBUSY: 串口已被占用)";
    else if (err == EACCES) msg += " (EACCES: 权限不足)";
    throw std::runtime_error(msg);
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) throw std::runtime_error("tcgetattr failed");
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag |= CREAD | CLOCAL;
  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY | INLCR | IGNCR | ICRNL);
  tty.c_oflag &= ~OPOST;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 2;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) throw std::runtime_error("tcsetattr failed");
  open_ = true;
  thread_ = std::thread(&SerialDriver::read_thread, this);
}

SerialDriver::~SerialDriver()
{
  quit_.store(true, std::memory_order_release);
  if (thread_.joinable()) thread_.join();
  if (fd_ >= 0) ::close(fd_);
  open_ = false;
}

void SerialDriver::send(float vx, float wz, uint8_t left_air_pump, uint8_t right_air_pump,
                        uint8_t left_arm, uint8_t right_arm)
{
  if (!open_) return;

  std::lock_guard<std::mutex> lock(send_mutex_);

  CmdToEcuFrame f{};
  f.head = 0xFF;
  f.vx = vx;
  f.wz = wz;
  f.left_air_pump = left_air_pump;
  f.right_air_pump = right_air_pump;
  f.left_arm = left_arm;
  f.right_arm = right_arm;
  f.tail = 0x0D;

  const uint8_t * p = reinterpret_cast<const uint8_t *>(&f);
  size_t left = sizeof(f);
  while (left > 0)
  {
    const ssize_t n = ::write(fd_, p, left);
    if (n <= 0) return;
    p += static_cast<size_t>(n);
    left -= static_cast<size_t>(n);
  }

  // 调试：打印原始发送帧十六进制 + 解析字段
  if (trace_tx_) {
    std::fprintf(stderr, "[TX] raw(%zu):", sizeof(f));
    const uint8_t * raw = reinterpret_cast<const uint8_t *>(&f);
    for (size_t i = 0; i < sizeof(f); ++i) {
      std::fprintf(stderr, " %02x", static_cast<unsigned>(raw[i]));
    }
    std::fprintf(stderr, " | vx=%.3f wz=%.3f L_pump=%u R_pump=%u L_arm=%u R_arm=%u\n",
                 static_cast<double>(vx), static_cast<double>(wz),
                 static_cast<unsigned>(left_air_pump), static_cast<unsigned>(right_air_pump),
                 static_cast<unsigned>(left_arm), static_cast<unsigned>(right_arm));
    std::fflush(stderr);
  }
}

bool SerialDriver::read_exact(uint8_t * buf, size_t n)
{
  size_t off = 0;
  while (off < n && !quit_.load(std::memory_order_acquire)) {
    const ssize_t r = ::read(fd_, buf + off, n - off);
    if (r < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (r == 0) continue;
    off += static_cast<size_t>(r);
  }
  return off == n;
}

void SerialDriver::try_parse_after_head()
{
  uint8_t left = 0, right = 0, tail = 0;

  if (!read_exact(&left, 1)) return;
  if (!read_exact(&right, 1)) return;
  if (!read_exact(&tail, 1)) return;

  // 帧尾校验
  if (tail != 0x0D) return;

  left_object_.store(left, std::memory_order_release);
  right_object_.store(right, std::memory_order_release);

  // 存储原始帧字节: [0xFF, left, right, 0x0D]
  {
    std::lock_guard<std::mutex> lock(rx_frame_mutex_);
    last_rx_frame_[0] = 0xFF;
    last_rx_frame_[1] = left;
    last_rx_frame_[2] = right;
    last_rx_frame_[3] = 0x0D;
  }

  // 调试：打印原始接收帧十六进制 + 解析字段
  if (trace_rx_) {
    std::fprintf(stderr, "[RX] raw(4): ff %02x %02x 0d | left_object=%u right_object=%u\n",
                 static_cast<unsigned>(left), static_cast<unsigned>(right),
                 static_cast<unsigned>(left), static_cast<unsigned>(right));
    std::fflush(stderr);
  }
}

void SerialDriver::read_thread()
{
  uint8_t b = 0;
  while (!quit_.load(std::memory_order_acquire)) {
    if (!read_exact(&b, 1)) continue;
    if (b == 0xFF) try_parse_after_head();
  }
}

bool SerialDriver::get_last_rx_frame(uint8_t * buf) const
{
  std::lock_guard<std::mutex> lock(rx_frame_mutex_);
  if (last_rx_frame_[0] == 0) return false;  // 尚未收到合法帧
  std::memcpy(buf, last_rx_frame_, 4);
  return true;
}

}  // namespace io
