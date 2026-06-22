#include "rm_serial_driver/protocol/variable_robot_protocol.hpp"
#include "rm_serial_driver/uart_transporter.hpp"
#include "rm_utils/logger/log.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <cstring>
#include <chrono>
#include <thread>

namespace fyt::serial_driver::protocol
{

ProtocolVariableRobotPp::ProtocolVariableRobotPp(std::string_view port_name, bool enable_data_print)
  : enable_data_print_(enable_data_print), enable_send_debug_print_(false), thread_running_(true)
{
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] ProtocolVariableRobotPp constructor: port=" << port_name << std::endl;
    std::cout.flush();
  }
  
  auto uart_transporter = std::make_shared<UartTransporter>(std::string(port_name));// 创建串口传输器
  packet_tool_ = std::make_shared<VariablePacketTool>(uart_transporter);            // 创建变长数据包工具
  packet_tool_->enableDataPrint(enable_data_print);
  if (!packet_tool_->isOpen())// 打开串口
  {
    if (enable_data_print_)
    {
      std::cout << "[serial_driver] WARN: Serial port not open, will be opened on first use" << std::endl;
      std::cout.flush();
    }
    FYT_WARN("serial_driver", "Serial port not open, will be opened on first use");
  }
  
  // 初始化发送数据
  std::memset(&send_robot_cmd_data_, 0, sizeof(send_robot_cmd_data_));
  send_robot_cmd_data_.vx = 0.0f;
  send_robot_cmd_data_.vy = 0.0f;
  send_robot_cmd_data_.wz = 0.0f;
  
  // 启动发送线程
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Starting send data thread..." << std::endl;
    std::cout.flush();
  }
  send_thread_ = std::thread(&ProtocolVariableRobotPp::sendDataThread, this);
  FYT_INFO("serial_driver", "Send data thread started");
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Send data thread started" << std::endl;
    std::cout.flush();
  }
  
  // 启动接收线程
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Starting receive data thread..." << std::endl;
    std::cout.flush();
  }
  receive_thread_ = std::thread(&ProtocolVariableRobotPp::receiveDataThread, this);
  FYT_INFO("serial_driver", "Receive data thread started");
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Receive data thread started" << std::endl;
    std::cout.flush();
  }
}

ProtocolVariableRobotPp::~ProtocolVariableRobotPp()
{
  // 停止发送线程
  thread_running_ = false;
  if (send_thread_.joinable())
  {
    send_thread_.join();
    FYT_INFO("serial_driver", "Send data thread stopped");
  }
  
  // 停止接收线程
  if (receive_thread_.joinable())
  {
    receive_thread_.join();
    FYT_INFO("serial_driver", "Receive data thread stopped");
  }
}

void ProtocolVariableRobotPp::send(const rm_interfaces::msg::GimbalCmd &data)
{
  // 这个方法用于兼容 Protocol 接口
  // 实际应该使用 sendRobotCmd 方法
  FYT_WARN("serial_driver", "send(GimbalCmd) called, consider using sendRobotCmd instead");
}

void ProtocolVariableRobotPp::sendRobotCmd(const variable_robot_ros2::SendRobotCmdData &cmd_data)
{
  // 更新待发送的数据（线程安全）
  std::lock_guard<std::mutex> lock(send_data_mutex_);
  send_robot_cmd_data_ = cmd_data;
}

void ProtocolVariableRobotPp::sendDataThread()
{
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Send data thread running (entered sendDataThread)" << std::endl;
    std::cout.flush();
  }
  FYT_INFO("serial_driver", "Send data thread started");
  
  constexpr int SEND_INTERVAL_MS = 5;  // 发送间隔：5ms（200Hz）
  constexpr int STATS_INTERVAL_MS = 1000;  // 统计输出间隔：1000ms（1秒）
  
  // 用于统计输出的变量
  auto last_stats_time = std::chrono::steady_clock::now();
  int send_count = 0;
  
  while (thread_running_)
  {
    if (!packet_tool_->isOpen())
    {
      // 尝试打开串口
      if (!packet_tool_->open())
      {
        // 串口打开失败，等待后重试
        if (enable_data_print_)
        {
          static int retry_count = 0;
          if (retry_count % 200 == 0)
          {
            std::cout << "[serial_driver] Send: waiting for serial port to open... (retry " << retry_count << ")" << std::endl;
            std::cout.flush();
          }
          retry_count++;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(SEND_INTERVAL_MS));
        continue;
      }
      else
      {
        if (enable_data_print_)
        {
          std::cout << "[serial_driver] Send: serial port opened successfully!" << std::endl;
          std::cout.flush();
        }
        FYT_INFO("serial_driver", "Send: serial port opened successfully!");
      }
    }
    
    try
    {
      // 复制待发送的数据（线程安全）
    variable_robot_ros2::SendRobotCmdData cmd_data_copy;
      {
        std::lock_guard<std::mutex> lock(send_data_mutex_);
        cmd_data_copy = send_robot_cmd_data_;
      }
      
    // 打包并发送数据（仅包含 vx, vy）
    VariablePacket packet;
    packSendData(cmd_data_copy, packet);
      
      if (!packet_tool_->sendPacket(packet))
      {
        FYT_ERROR("serial_driver", "Failed to send packet");
      }
      else
      {
        send_count++;
      }
      
      // 每秒输出一次统计信息
      if (enable_send_debug_print_)
      {
        auto current_time = std::chrono::steady_clock::now();
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - last_stats_time).count();
        if (elapsed_ms >= STATS_INTERVAL_MS)
        {
          std::cout << "[serial_driver] Send stats (last " << elapsed_ms << "ms): "
                    << "sent_count=" << send_count
                    << ", vx=" << cmd_data_copy.vx
                    << ", vy=" << cmd_data_copy.vy
                    << ", wz=" << cmd_data_copy.wz
                    << ", send_rate=" << (send_count * 1000.0 / elapsed_ms) << " Hz"
                    << std::endl;
          std::cout.flush();
          last_stats_time = current_time;
          send_count = 0;
        }
      }
    }
    catch (const std::exception &ex)
    {
      FYT_ERROR("serial_driver", "Error sending data: {}", ex.what());
    }
    
    // 等待发送间隔
    std::this_thread::sleep_for(std::chrono::milliseconds(SEND_INTERVAL_MS));
  }
  
  FYT_INFO("serial_driver", "Send data thread exited");
}



// 发送数据包

void ProtocolVariableRobotPp::packSendData(const variable_robot_ros2::SendRobotCmdData &cmd_data, VariablePacket &packet)
{
  // 变长数据包：根据结构体大小自动确定长度
  // 发送底盘速度指令：vx、vy（线速度）和 wz（角速度），来自上层 cmd_vel
  // 数据包格式：[0xff][packet_id][vx(4)][vy(4)][wz(4)][0x0d]
  // 长度 = 1(帧头) + 1(packet_id) + 12(数据) + 1(帧尾) = 15字节
  
  // 创建数据结构（不包含时间戳），包含 vx、vy、wz
  struct SendDataStruct
  {
    float speed_vector_vx;  // X方向线速度 (m/s)
    float speed_vector_vy;  // Y方向线速度 (m/s)
    float speed_vector_wz;  // Z轴角速度 (rad/s)
  } __attribute__((packed)) send_data;
  
  // 填充数据
  send_data.speed_vector_vx = cmd_data.vx;
  send_data.speed_vector_vy = cmd_data.vy;
  send_data.speed_vector_wz = cmd_data.wz;
  
  // 使用 loadFromStruct 自动创建变长数据包
  uint8_t packet_id = variable_robot_ros2::ID_ROBOT_CMD;
  packet.loadFromStruct(packet_id, send_data);
}

void ProtocolVariableRobotPp::receiveDataThread()
{
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Receive data thread running (entered receiveDataThread)" << std::endl;
    std::cout.flush();
  }
  FYT_INFO("serial_driver", "Receive data thread started");
  
  constexpr int RECEIVE_RETRY_INTERVAL_MS = 1000;  // 串口未打开时重试间隔：1秒
  int retry_count = 0;
  auto last_warn_time = std::chrono::steady_clock::now();
  constexpr int WARN_INTERVAL_MS = 5000;  // 警告日志间隔：5秒
  
  while (thread_running_)
  {
    if (!packet_tool_->isOpen())
    {
      // 尝试打开串口
      if (!packet_tool_->open())
      {
        // 节流警告日志：每5秒打印一次
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_warn_time).count();
        if (elapsed >= WARN_INTERVAL_MS)
        {
          if (enable_data_print_)
          {
            std::cout << "[serial_driver] Receive: serial port not open! Retry count: " << retry_count 
                      << ". Error: " << packet_tool_->getErrorMessage() << std::endl;
            std::cout.flush();
          }
          FYT_WARN("serial_driver", "Receive: serial port not open! Retry count: {}. Error: {}", 
                   retry_count++, packet_tool_->getErrorMessage());
          last_warn_time = now;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(RECEIVE_RETRY_INTERVAL_MS));
        continue;
      }
      else
      {
        if (enable_data_print_)
        {
          std::cout << "[serial_driver] Receive: serial port opened successfully!" << std::endl;
          std::cout.flush();
        }
        FYT_INFO("serial_driver", "Receive: serial port opened successfully!");
        retry_count = 0;
      }
    }
    
    try
    {
      // 使用 VariablePacketTool 接收数据包
      VariablePacket packet;
      if (packet_tool_->recvPacket(packet))
      {
        uint8_t packet_id = packet.getPacketId();  // 提取 packet_id
        
        // 通过回调函数处理数据包（如果已注册）
        // 回调函数会解析数据包并通过话题发布
        if (receive_callback_)
        {
          receive_callback_(packet_id, packet);
        }
        
        // 重置重试计数
        retry_count = 0;
        
        // 首次接收到数据包时输出调试信息
        if (enable_data_print_)
        {
          static bool first_packet = true;
          if (first_packet)
          {
            std::cout << "[serial_driver] Receive: first packet received! packet_id=" << static_cast<int>(packet_id) << std::endl;
            std::cout.flush();
            first_packet = false;
          }
        }
      }
      // 如果没有收到数据包，继续循环（不阻塞）
    }
    catch (const std::exception &ex)
    {
      FYT_ERROR("serial_driver", "Error receiving data: {}", ex.what());
      std::this_thread::sleep_for(std::chrono::milliseconds(RECEIVE_RETRY_INTERVAL_MS));
    }
  }
  
  FYT_INFO("serial_driver", "Receive data thread exited");
}

//
bool ProtocolVariableRobotPp::receive(rm_interfaces::msg::SerialReceiveData &data)
{
  // 接收线程已经在独立运行，这个方法保留用于兼容 Protocol 接口
  // 实际的数据接收在 receiveDataThread() 中完成
  // 如果需要，可以在这里返回 false 表示不通过此方法接收
  return false;
}

bool ProtocolVariableRobotPp::unpackReceiveData(VariablePacket &packet, uint8_t &packet_id, std::vector<uint8_t> &data)
{
  // 从 VariablePacket 中提取数据
  packet_id = packet.getPacketId();
  
  // 提取所有数据（从数据部分开始，不包括帧头和packet_id）
  size_t data_size = packet.dataSize();
  data.resize(data_size);
  if (data_size > 0)
  {
    memcpy(data.data(), packet.buffer() + 2, data_size);
  }
  return true;
}
// ============================================================================
// 解析 Rmul2026 数据包 (ReceiveRmul2026Data = 0x03)
// ============================================================================
bool ProtocolVariableRobotPp::unpackRmul2026Data(VariablePacket &packet, variable_robot_ros2::ReceiveRmul2026Data &rmul2026_data)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x03][game_progress(1)][stage_remain_time(4)][current_hp(2)][0x0d]
  // 总长度 = 3 + 7 = 10 字节
  
  // 注意：MCU发送的数据区只有7字节，与结构体大小匹配
  struct Rmul2026DataStruct
  {
    uint8_t game_progress;
    // int32_t stage_remain_time;
    uint16_t current_hp;
  } __attribute__((packed)) rmul2026_struct;
  
  if (!packet.unloadToStruct(rmul2026_struct))
  {
    return false;
  }
  
  // 赋值给结构体
  rmul2026_data.time_stamp = 0;
  rmul2026_data.data.game_progress      = rmul2026_struct.game_progress;
  // rmul2026_data.data.stage_remain_time  = rmul2026_struct.stage_remain_time;
  rmul2026_data.data.current_hp         = rmul2026_struct.current_hp;
  return true;
}


// ============================================================================
// 解析 IMU 数据包 (ID_IMU = 0x04)
// ============================================================================

bool ProtocolVariableRobotPp::unpackImuData(VariablePacket &packet, variable_robot_ros2::ReceiveImuData &imu_data)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x04][yaw(4)][pitch(4)][roll(4)][yaw_vel(4)][pitch_vel(4)][roll_vel(4)][0x0d]
  // 总长度 = 3 + 24 = 27 字节
  
  // 使用 unloadToStruct 直接解析到结构体
  struct ImuDataStruct
  {
    float yaw;
    float pitch;
    float roll;
    float yaw_vel;
    float pitch_vel;
    float roll_vel;
  } __attribute__((packed)) imu_struct;
  
  if (!packet.unloadToStruct(imu_struct))
  {
    return false;
  }
  // 赋值给结构体
  imu_data.time_stamp = 0;
  imu_data.data.yaw = imu_struct.yaw;
  imu_data.data.pitch = imu_struct.pitch;
  imu_data.data.roll = imu_struct.roll;
  imu_data.data.yaw_vel = imu_struct.yaw_vel;
  imu_data.data.pitch_vel = imu_struct.pitch_vel;
  imu_data.data.roll_vel = imu_struct.roll_vel;
  return true;
}

// ============================================================================
// 解析比赛状态数据包 (ID_GAME_STATUS = 0x05)
// ============================================================================

bool ProtocolVariableRobotPp::unpackGameStatusData(VariablePacket &packet, variable_robot_ros2::ReceiveGameStatusData &game_status)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x05][game_progress(1)][stage_remain_time(4)][0x0d]
  // 总长度 = 3 + 5 = 8 字节
  struct GameStatusDataStruct
  {
    uint8_t game_progress;
    int32_t stage_remain_time;
  } __attribute__((packed)) status_struct;

  if (!packet.unloadToStruct(status_struct))
  {
    return false;
  }

  game_status.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包
  game_status.data.game_progress = status_struct.game_progress;
  game_status.data.stage_remain_time = status_struct.stage_remain_time;
  return true;
}

// ============================================================================
// 解析事件数据包 (ID_EVENT_DATA = 0x06)
// ============================================================================

bool ProtocolVariableRobotPp::unpackEventData(VariablePacket &packet, variable_robot_ros2::ReceiveEventData &event_data)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x06][data(3)][0x0d]
  // 总长度 = 3 + 3 = 6 字节
  struct EventDataStruct
  {
    uint8_t data_raw[3];
  } __attribute__((packed)) event_struct;
  
  if (!packet.unloadToStruct(event_struct))
  {
    return false;
  }
  
  event_data.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包
  std::memcpy(&event_data.data, event_struct.data_raw, sizeof(event_struct.data_raw));
  
  return true;
}

// ============================================================================
// 解析所有机器人血量数据包 (ID_ALL_ROBOT_HP = 0x08)
// ============================================================================

bool ProtocolVariableRobotPp::unpackAllRobotHpData(VariablePacket &packet, variable_robot_ros2::ReceiveAllRobotHpData &all_robot_hp)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x08][14个uint16_t(28)][0x0d]
  // 总长度 = 3 + 28 = 31 字节
  
  struct AllRobotHpDataStruct
  {
    uint16_t red_1;
    uint16_t red_2;
    uint16_t red_3;
    uint16_t red_4;
    uint16_t red_7;
    uint16_t red_outpost;
    uint16_t red_base;
    uint16_t blue_1;
    uint16_t blue_2;
    uint16_t blue_3;
    uint16_t blue_4;
    uint16_t blue_7;
    uint16_t blue_outpost;
    uint16_t blue_base;
  } __attribute__((packed)) hp_struct;
  
  if (!packet.unloadToStruct(hp_struct))
  {
    return false;
  }
  
  all_robot_hp.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包
  all_robot_hp.data.red_1_robot_hp = hp_struct.red_1;
  all_robot_hp.data.red_2_robot_hp = hp_struct.red_2;
  all_robot_hp.data.red_3_robot_hp = hp_struct.red_3;
  all_robot_hp.data.red_4_robot_hp = hp_struct.red_4;
  all_robot_hp.data.red_7_robot_hp = hp_struct.red_7;
  all_robot_hp.data.red_outpost_hp = hp_struct.red_outpost;
  all_robot_hp.data.red_base_hp = hp_struct.red_base;
  all_robot_hp.data.blue_1_robot_hp = hp_struct.blue_1;
  all_robot_hp.data.blue_2_robot_hp = hp_struct.blue_2;
  all_robot_hp.data.blue_3_robot_hp = hp_struct.blue_3;
  all_robot_hp.data.blue_4_robot_hp = hp_struct.blue_4;
  all_robot_hp.data.blue_7_robot_hp = hp_struct.blue_7;
  all_robot_hp.data.blue_outpost_hp = hp_struct.blue_outpost;
  all_robot_hp.data.blue_base_hp = hp_struct.blue_base;
  
  return true;
}

// ============================================================================
// 解析地面机器人位置数据包 (ID_GROUND_ROBOT_POSITION = 0x0B)
// ============================================================================

bool ProtocolVariableRobotPp::unpackGroundRobotPositionData(VariablePacket &packet, variable_robot_ros2::ReceiveGroundRobotPosition &ground_robot_position)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x0B][10个float(40)][0x0d]
  // 总长度 = 3 + 40 = 43 字节
  
  struct GroundRobotPositionDataStruct
  {
    float hero_x;
    float hero_y;
    float engineer_x;
    float engineer_y;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float reserved1;
    float reserved2;
  } __attribute__((packed)) position_struct;
  
  if (!packet.unloadToStruct(position_struct))
  {
    return false;
  }
  
  ground_robot_position.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包
  ground_robot_position.data.hero_x = position_struct.hero_x;
  ground_robot_position.data.hero_y = position_struct.hero_y;
  ground_robot_position.data.engineer_x = position_struct.engineer_x;
  ground_robot_position.data.engineer_y = position_struct.engineer_y;
  ground_robot_position.data.standard_3_x = position_struct.standard_3_x;
  ground_robot_position.data.standard_3_y = position_struct.standard_3_y;
  ground_robot_position.data.standard_4_x = position_struct.standard_4_x;
  ground_robot_position.data.standard_4_y = position_struct.standard_4_y;
  ground_robot_position.data.reserved1 = position_struct.reserved1;
  ground_robot_position.data.reserved2 = position_struct.reserved2;
  
  return true;
}

// ============================================================================
// 解析 RFID 状态数据包 (ID_RFID_STATUS = 0x0C)
// ============================================================================

bool ProtocolVariableRobotPp::unpackRfidStatusData(VariablePacket &packet, variable_robot_ros2::ReceiveRfidStatus &rfid_status)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x0C][data(4)][0x0d]
  // 总长度 = 3 + 4 = 7 字节
  struct RfidStatusDataStruct
  {
    uint32_t data_raw;
  } __attribute__((packed)) rfid_struct;
  if (!packet.unloadToStruct(rfid_struct))
  {
    return false;
  }
  rfid_status.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包
  std::memcpy(&rfid_status.data, &rfid_struct.data_raw, sizeof(rfid_struct.data_raw));
  return true;
}

// ============================================================================
// 解析机器人状态数据包 (ID_ROBOT_STATUS = 0x0D)
// ============================================================================

bool ProtocolVariableRobotPp::unpackRobotStatusData(VariablePacket &packet, variable_robot_ros2::ReceiveRobotStatus &robot_status)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x0D][...其他字段...][0x0d]
  // 总长度 = 3 + 数据长度（不含时间戳）
  
  struct RobotStatusDataStruct
  {
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_up;
    uint16_t maximum_hp;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t shooter_17mm_1_barrel_heat;
    float robot_pos_x;
    float robot_pos_y;
    float robot_pos_angle;
    uint8_t armor_hp_raw;
    uint16_t projectile_allowance_17mm;
    uint16_t remaining_gold_coin;
  } __attribute__((packed)) status_struct;
  
  if (!packet.unloadToStruct(status_struct))
  {
    return false;
  }
  robot_status.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包

  robot_status.data.robot_id = status_struct.robot_id;
  robot_status.data.robot_level = status_struct.robot_level;
  robot_status.data.current_up = status_struct.current_up;
  robot_status.data.maximum_hp = status_struct.maximum_hp;
  robot_status.data.shooter_barrel_cooling_value = status_struct.shooter_barrel_cooling_value;
  robot_status.data.shooter_barrel_heat_limit = status_struct.shooter_barrel_heat_limit;
  robot_status.data.shooter_17mm_1_barrel_heat = status_struct.shooter_17mm_1_barrel_heat;
  robot_status.data.robot_pos_x = status_struct.robot_pos_x;
  robot_status.data.robot_pos_y = status_struct.robot_pos_y;
  robot_status.data.robot_pos_angle = status_struct.robot_pos_angle;
  robot_status.data.armor_id = (status_struct.armor_hp_raw & 0x0F);
  robot_status.data.hp_deduction_reason = ((status_struct.armor_hp_raw >> 4) & 0x0F);
  robot_status.data.projectile_allowance_17mm = status_struct.projectile_allowance_17mm;
  robot_status.data.remaining_gold_coin = status_struct.remaining_gold_coin;
  
  return true;
}

// ============================================================================
// 解析增益和能量数据包 (ID_BUFF = 0x0F)
// ============================================================================

bool ProtocolVariableRobotPp::unpackBuffData(VariablePacket &packet, variable_robot_ros2::ReceiveBuff &buff)
{
  // 变长数据包布局（不包含时间戳）：
  // [0xff][0x0F][...其他字段...][0x0d]
  // 总长度 = 3 + 数据长度（不含时间戳）
  
  struct BuffDataStruct
  {
    uint8_t recovery_buff;
    uint8_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
    uint8_t remaining_energy;
  } __attribute__((packed)) buff_struct;
  
  if (!packet.unloadToStruct(buff_struct))
  {
    return false;
  }
  
  buff.time_stamp = 0;  // 上位机接收时的时间戳，不来自数据包
  buff.data.recovery_buff = buff_struct.recovery_buff;
  buff.data.cooling_buff = buff_struct.cooling_buff;
  buff.data.defence_buff = buff_struct.defence_buff;
  buff.data.vulnerability_buff = buff_struct.vulnerability_buff;
  buff.data.attack_buff = buff_struct.attack_buff;
  buff.data.remaining_energy = buff_struct.remaining_energy;
  
  return true;
}
// ============================================================================
// 统一的解析接口：根据 packet_id 解析数据包
// ============================================================================
bool ProtocolVariableRobotPp::parsePacket(uint8_t packet_id, VariablePacket &packet, void *data_struct)
{
  if (data_struct == nullptr)
  {
    return false;
  }
  switch (packet_id)
  {
    // Rmul2026 联盟赛专用数据包
    case variable_robot_ros2::ID_RMUL2026:
      return unpackRmul2026Data(packet, *static_cast<variable_robot_ros2::ReceiveRmul2026Data*>(data_struct));
    // IMU 数据包
    case variable_robot_ros2::ID_IMU:
      return unpackImuData(packet, *static_cast<variable_robot_ros2::ReceiveImuData*>(data_struct));
    // 比赛状态数据包
    case variable_robot_ros2::ID_GAME_STATUS:
      return unpackGameStatusData(packet, *static_cast<variable_robot_ros2::ReceiveGameStatusData*>(data_struct));
    // 事件数据数据包
    case variable_robot_ros2::ID_EVENT_DATA:
      return unpackEventData(packet, *static_cast<variable_robot_ros2::ReceiveEventData*>(data_struct));
    // 全场机器人hp信息数据包
    case variable_robot_ros2::ID_ALL_ROBOT_HP:
      return unpackAllRobotHpData(packet, *static_cast<variable_robot_ros2::ReceiveAllRobotHpData*>(data_struct));
    // 地面机器人位置数据包
    case variable_robot_ros2::ID_GROUND_ROBOT_POSITION:
      return unpackGroundRobotPositionData(packet, *static_cast<variable_robot_ros2::ReceiveGroundRobotPosition*>(data_struct));
    // RFID 状态数据包
    case variable_robot_ros2::ID_RFID_STATUS:
      return unpackRfidStatusData(packet, *static_cast<variable_robot_ros2::ReceiveRfidStatus*>(data_struct));
    // 机器人状态数据包
    case variable_robot_ros2::ID_ROBOT_STATUS:
      return unpackRobotStatusData(packet, *static_cast<variable_robot_ros2::ReceiveRobotStatus*>(data_struct));
    // 增益和能量数据包
    case variable_robot_ros2::ID_BUFF:
      return unpackBuffData(packet, *static_cast<variable_robot_ros2::ReceiveBuff*>(data_struct));
    default:
      FYT_WARN("serial_driver", "Unknown packet_id: 0x%02X", packet_id);
      return false;
  }
}


// ============================================================================
// 获取订阅者列表
// ============================================================================

std::vector<rclcpp::SubscriptionBase::SharedPtr> ProtocolVariableRobotPp::getSubscriptions(rclcpp::Node::SharedPtr node)
{
  // 订阅 cmd_vel 话题，将速度指令转换为发送数据
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  
  auto cmd_vel_sub = node->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel",
    rclcpp::SensorDataQoS(),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg)
    {
      // 将 cmd_vel 数据转换为 SendRobotCmdData
      variable_robot_ros2::SendRobotCmdData cmd_data;
      cmd_data.vx = msg->linear.x;   // X方向线速度 (m/s)
      cmd_data.vy = msg->linear.y;   // Y方向线速度 (m/s)
      cmd_data.wz = msg->angular.z;  // Z轴角速度 (rad/s)
      // cmd_data.vx = -2.0;   // X方向线速度 (m/s)
      // cmd_data.vy = -3.0;   // Y方向线速度 (m/s)
      // cmd_data.wz =  1.0;  // Z轴角速度 (rad/s)
      
      // 调用 sendRobotCmd 更新待发送数据
      this->sendRobotCmd(cmd_data);
    });
  
  subscriptions.push_back(cmd_vel_sub);
  return subscriptions;
}

// ============================================================================
// 获取客户端列表
// ============================================================================

std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr> ProtocolVariableRobotPp::getClients(rclcpp::Node::SharedPtr node) const
{
  // 返回空的客户端列表
  return {};
}

}  // namespace fyt::serial_driver::protocol
