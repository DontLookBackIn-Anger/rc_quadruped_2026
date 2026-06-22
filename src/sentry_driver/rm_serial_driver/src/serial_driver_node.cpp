#include "rm_serial_driver/serial_driver_node.hpp"

#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "rm_serial_driver/uart_transporter.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_serial_driver/variable_robot_packet_typedef.hpp"

namespace fyt::serial_driver
{
SerialDriverNode::SerialDriverNode(const rclcpp::NodeOptions &options) : Node("serial_driver", options)
{
  FYT_REGISTER_LOGGER("serial_driver", "~/fyt2024-log", INFO);
  enable_data_print_ = true;
  enable_publish_debug_print_ = true;
  
  // Task thread
  listen_thread_ = std::make_unique<std::thread>(&SerialDriverNode::listenLoop, this);
}
//  初始化
void SerialDriverNode::init()
{
  // Init
  target_frame_               = this->declare_parameter("target_frame", "odom");                  //  目标坐标系
  std::string port_name       = this->declare_parameter("port_name", "/dev/ttyACM0");             //  端口名
  protocol_type_              = this->declare_parameter("protocol", "variable_robot_pp");         //  通信协议
  enable_data_print_          = this->declare_parameter("enable_data_print", true);               //  打印数据与否
  enable_publish_debug_print_ = this->declare_parameter("enable_publish_debug_print", true);      // 是否打印 publish 调试信息
  enable_send_debug_print_    = this->declare_parameter("enable_send_debug_print", false);        // 是否打印发送数据调试信息（每秒统计输出）
  
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Initializing SerialDriverNode!" << std::endl;
    std::cout.flush();
  }
  FYT_INFO("serial_driver", "Initializing SerialDriverNode!");
  
  // Create Protocol
  protocol_ = ProtocolFactory::createProtocol(protocol_type_, port_name, enable_data_print_);
  if (protocol_ == nullptr)
  {
    if (enable_data_print_)
    {
      std::cout << "[serial_driver] FATAL: Failed to create protocol with type: " << protocol_type_ << std::endl;
      std::cout.flush();
    }
    FYT_FATAL("serial_driver", "Failed to create protocol with type: {}", protocol_type_);
    rclcpp::shutdown();
    return;
  }
  if (enable_data_print_)
  {
    std::cout << "[serial_driver] Protocol has been created with type: " << protocol_type_
              << ", port: " << port_name << std::endl;
    std::cout.flush();
  }
  FYT_INFO("serial_driver", "Protocol has been created with type: {}, port: {}", protocol_type_, port_name);
  
  // 如果是 variable_robot_pp 协议，创建专用的 publisher 并注册回调
  if (protocol_type_ == "variable_robot_pp")
  {
    createVariableRobotPpPublishers();
    registerVariableRobotPpCallback();
    // 设置发送调试输出标志
    auto* variable_robot_pp_protocol = dynamic_cast<protocol::ProtocolVariableRobotPp*>(protocol_.get());
    if (variable_robot_pp_protocol != nullptr)
    {
      variable_robot_pp_protocol->setEnableSendDebugPrint(enable_send_debug_print_);
    }
  }

  // Subscriptions
  subscriptions_ = protocol_->getSubscriptions(this->shared_from_this());
  for (auto sub : subscriptions_)
  {
    FYT_INFO("serial_driver", "Subscribe to topic: {}", sub->get_topic_name());
  }
  // Publisher
  serial_receive_data_pub_ = this->create_publisher<rm_interfaces::msg::SerialReceiveData>("serial/receive", rclcpp::SensorDataQoS());

  // timestamp_offset 参数（保留)
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);

  // Param client
  for (auto client : protocol_->getClients(this->shared_from_this()))
  {
    std::string name = client->get_service_name();
    set_mode_clients_.emplace(name, client);
    FYT_INFO("serial_driver", "Create client for service: {}", name);
  }

  // Heartbeat
  heartbeat_ = HeartBeatPublisher::create(this);

  if (enable_data_print_)
  {
    std::cout << "[serial_driver] SerialDriverNode has been initialized!" << std::endl;
    std::cout.flush();
  }
  FYT_INFO("serial_driver", "SerialDriverNode has been initialized!");
}

// 创建 variable_robot_pp 协议的专用 publisher
void SerialDriverNode::createVariableRobotPpPublishers()
{
  FYT_INFO("serial_driver", "Creating publishers for variable_robot_pp protocol");
  imu_pub_              = this->create_publisher<sensor_msgs::msg::Imu>("serial/imu", 10);
  joint_state_pub_      = this->create_publisher<sensor_msgs::msg::JointState>("serial/gimbal_joint_state", 10);

  game_status_pub_      = this->create_publisher<sentry_interfaces::msg::GameStatus>("game_status", 10);
  robot_event_pub_      = this->create_publisher<sentry_interfaces::msg::RobotEvent>("robot_event", 10);
  robot_hp_pub_         = this->create_publisher<sentry_interfaces::msg::RobotHp>("robot_hp", 10);
  robot_rfid_pub_       = this->create_publisher<sentry_interfaces::msg::RobotRfid>("robot_rfid_status", 10);
  robot_status_pub_     = this->create_publisher<sentry_interfaces::msg::RobotStatus>("robot_status", 10);
  robot_buff_pub_       = this->create_publisher<sentry_interfaces::msg::RobotBuff>("robot_buff", 10);
  robot_position_pub_   = this->create_publisher<sentry_interfaces::msg::RobotPosition>("robot_position", 10);
  rmul2026_data_pub_   = this->create_publisher<sentry_interfaces::msg::Rmul2026Data>("rmul2026_data", 10);
}

// 注册 variable_robot_pp 协议的回调函数
void SerialDriverNode::registerVariableRobotPpCallback()
{
  auto* variable_robot_pp_protocol = dynamic_cast<protocol::ProtocolVariableRobotPp*>(protocol_.get());
  if (variable_robot_pp_protocol != nullptr)
  {
    FYT_INFO("serial_driver", "Registering callback for variable_robot_pp protocol");
    variable_robot_pp_protocol->registerReceiveCallback([this](uint8_t id, fyt::serial_driver::VariablePacket &packet)
    {
      this->handleReceiveVariablePacket(id, packet);
    });
  }
  else
  {
    FYT_ERROR("serial_driver", "Failed to cast protocol to ProtocolVariableRobotPp");
  }
}
//  析构函数
SerialDriverNode::~SerialDriverNode()
{
  FYT_INFO("serial_driver", "Destroy SerialDriverNode!");
  rclcpp::shutdown();
  if (listen_thread_ != nullptr)
  {
    listen_thread_->join();
  }
}
//  监听循环
void SerialDriverNode::listenLoop()
{
  FYT_INFO("serial_driver", "listenLoop thread started");
  
  // 等待一下，确保 ROS2 节点完全初始化
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  
  if (protocol_ == nullptr)
  {
    //  惰性init，因为shared_from_this（）在构造函数中不可用
    FYT_INFO("serial_driver", "Calling init() from listenLoop");
    init();
  }
  
  // 对于 variable_robot_pp 协议，接收已在独立线程中完成
  // 不需要在这里调用 receive()
  if (protocol_type_ == "variable_robot_pp")
  {
    if (enable_data_print_)
    {
      std::cout << "[serial_driver] Protocol " << protocol_type_
                << " uses independent receive thread, skipping listenLoop receive" << std::endl;
      std::cout.flush();
    }
    FYT_INFO("serial_driver", "Protocol {} uses independent receive thread, skipping listenLoop receive", protocol_type_);
    // 保持线程运行，但不再调用 receive()
    while (rclcpp::ok())
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return;
  }
  
  rm_interfaces::msg::SerialReceiveData receive_data;
  while (rclcpp::ok())
  {
    if (protocol_->receive(receive_data))
    {
      // 对于 variable_robot_pp 协议，所有数据包处理都在回调函数中完成
      // 回调函数会解析数据并直接发布到对应的 topic（如 serial/imu, serial/gimbal_joint_state 等）
      // 不需要在这里发布 SerialReceiveData 或 TF
      
      // 注意：variable_robot_pp 协议已经有独立的发送线程持续发送
      // 这里不处理发送逻辑（发送线程以 200Hz 自动发送最新数据）
      
      // 对于其他协议，可能需要发布 SerialReceiveData
      if (protocol_type_ != "variable_robot_pp")
      {
        receive_data.header.stamp     = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
        receive_data.header.frame_id  = target_frame_;
        serial_receive_data_pub_->publish(receive_data);
        
        // 处理模式设置
        for (auto &[service_name, client] : set_mode_clients_)
        {
          if (client.mode.load() != receive_data.mode && !client.on_waiting.load())
          {
            setMode(client, receive_data.mode);
          }
        }
      }
    }
    else
    {
      auto error_message = protocol_->getErrorMessage();
      error_message = error_message.empty() ? "unknown" : error_message;
      FYT_WARN("serial_driver", "Failed to reveive packet! error message :{}", error_message);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
}
//  设置模式
void SerialDriverNode::setMode(SetModeClient &client, const uint8_t mode)
{
  using namespace std::chrono_literals;
  std::string service_name = client.ptr->get_service_name();
  // Wait for service
  while (!client.ptr->wait_for_service(1s))
  {
    if (!rclcpp::ok())
    {
      FYT_ERROR("serial_driver", "Interrupted while waiting for the service {}. Exiting.", service_name);
      return;
    }
    FYT_INFO("serial_driver", "Service {} not available, waiting again...", service_name);
  }
  if (!client.ptr->service_is_ready())
  {
    FYT_WARN("serial_driver", "Service: {} is not available!", service_name);
    return;
  }
  // Send request
  auto req = std::make_shared<rm_interfaces::srv::SetMode::Request>();
  req->mode = mode;

  client.on_waiting.store(true);
  auto result = client.ptr->async_send_request(req, [mode, &client](rclcpp::Client<rm_interfaces::srv::SetMode>::SharedFuture result)
  {
    client.on_waiting.store(false);
    if (result.get()->success)
    {
      client.mode.store(mode);
    }
  });
}

// ============================================================================
// variable_robot_pp 协议的数据处理函数（变长数据包）
// ============================================================================

void SerialDriverNode::handleReceiveVariablePacket(uint8_t packet_id, fyt::serial_driver::VariablePacket &packet)
{
  auto* variable_robot_pp_protocol = dynamic_cast<protocol::ProtocolVariableRobotPp*>(protocol_.get());
  if (variable_robot_pp_protocol == nullptr)
  {
    return;
  }
  // 根据 packet_id 解析不同的数据包类型并发布
  // 变长协议使用相同的数据结构，可以复用发布函数
  switch (packet_id)
  {
    case variable_robot_ros2::ID_RMUL2026:
    {
      variable_robot_ros2::ReceiveRmul2026Data rmul2026_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &rmul2026_data))
      {
        publishRmul2026Data(rmul2026_data);
      }
    } break;

    // 
    case variable_robot_ros2::ID_IMU:
    {
      variable_robot_ros2::ReceiveImuData imu_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &imu_data))
      {
        publishImuYaw0Data(imu_data);
      }
    } break;

    // ID_GAME_STATUS (0x05) - 比赛状态
    case variable_robot_ros2::ID_GAME_STATUS:
    {
      variable_robot_ros2::ReceiveGameStatusData game_status_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &game_status_data))
      {
        publishGameStatus(game_status_data);
      }
    } break;
    
    // ID_EVENT_DATA (0x06) - 事件数据
    case variable_robot_ros2::ID_EVENT_DATA:
    {
      variable_robot_ros2::ReceiveEventData event_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &event_data))
      {
        publishEventData(event_data);
      }
    } break;

    // ID_ALL_ROBOT_HP (0x08) - 所有机器人血量
    case variable_robot_ros2::ID_ALL_ROBOT_HP:
    {
      variable_robot_ros2::ReceiveAllRobotHpData all_robot_hp_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &all_robot_hp_data))
      {
        publishAllRobotHp(all_robot_hp_data);
      }
    } break;
    
    // ID_GROUND_ROBOT_POSITION (0x0B) - 地面机器人位置
    case variable_robot_ros2::ID_GROUND_ROBOT_POSITION:
    {
      variable_robot_ros2::ReceiveGroundRobotPosition ground_robot_position_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &ground_robot_position_data))
      {
        publishGroundRobotPosition(ground_robot_position_data);
      }
    } break;
    
    // ID_RFID_STATUS (0x0C) - RFID状态
    case variable_robot_ros2::ID_RFID_STATUS:
    {
      variable_robot_ros2::ReceiveRfidStatus rfid_status_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &rfid_status_data))
      {
        publishRfidStatus(rfid_status_data);
      }
    } break;
    
    // ID_ROBOT_STATUS (0x0D) - 机器人状态
    case variable_robot_ros2::ID_ROBOT_STATUS:
    {
      variable_robot_ros2::ReceiveRobotStatus robot_status_data;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &robot_status_data))
      {
        publishRobotStatus(robot_status_data);
      }
    } break;
    
    // ID_BUFF (0x0F) - BUFF增益数据
    case variable_robot_ros2::ID_BUFF:
    {
      variable_robot_ros2::ReceiveBuff buff;
      if (variable_robot_pp_protocol->parsePacket(packet_id, packet, &buff))
      {
        publishBuff(buff);
      }
    } break;
    
    default:
    {
      FYT_WARN("serial_driver", "Unknown packet id (variable_robot_pp): %d", packet_id);
    } break;
  }
  
  // 注意：variable_robot_pp 协议已经有独立的发送线程持续以 200Hz 频率发送数据
  // 不需要在这里调用 sendRobotCmd()，因为发送线程会自动发送最新的数据
}

// ============================================================================
// 发布的IMU数据
// ============================================================================


// ============================================================================
// 发布的IMU数据
// ============================================================================

void SerialDriverNode::publishImuYaw0Data(const variable_robot_ros2::ReceiveImuData &imu_data)
{
  sensor_msgs::msg::Imu imu_msg;

  imu_msg.header.stamp = now();
  imu_msg.header.frame_id = "gimbal_pitch_odom";
  // 由C板发送来的大yaw数据roll和yaw是要互换一下
  tf2::Quaternion q;
  // q.setRPY(imu_data.data.roll, imu_data.data.pitch, imu_data.data.yaw);
  q.setRPY(imu_data.data.yaw, imu_data.data.pitch, imu_data.data.roll);
  imu_msg.orientation = tf2::toMsg(q);
  imu_msg.angular_velocity.x = imu_data.data.roll_vel;
  imu_msg.angular_velocity.y = imu_data.data.pitch_vel;
  imu_msg.angular_velocity.z = imu_data.data.yaw_vel;

  imu_pub_->publish(imu_msg);

  double current_yaw0 = imu_data.data.roll;
  imu_yaw0_yaw_ = current_yaw0;  // yaw0的IMU的yaw = yaw0（瞬时角度）
  imu_yaw0_yaw_updated_ = true;   // 标记yaw0已更新

  // M6020电机发送的yaw0是绝对角度（累积角度），直接使用作为odom_joint
  // last_gimbal_yaw0_odom_joint_ = current_yaw0;  // 直接使用M6020的绝对角度

  // 调试输出：yaw0 IMU
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] IMU(yaw0) parsed: "
              << "yaw=" << imu_data.data.roll
              << " rad (" << (imu_data.data.yaw * 180.0 / M_PI) << "°)"
              << ", pitch=" << imu_data.data.pitch
              << ", roll=" << imu_data.data.yaw
              << ", yaw_vel=" << imu_data.data.yaw_vel
              << ", pitch_vel=" << imu_data.data.pitch_vel
              << ", roll_vel=" << imu_data.data.roll_vel
              << " | odom_joint=" << last_gimbal_yaw0_odom_joint_
              << std::endl;
    std::cout.flush();
  }

  // 发布关节状态（使用IMU的数据）
  publishJointStateFromImus();
}

// ============================================================================
// 发布关节状态（使用IMU的数据）
// ============================================================================

void SerialDriverNode::publishJointStateFromImus()
{
  sensor_msgs::msg::JointState joint_msg;

  joint_msg.header.stamp = now();
  joint_msg.name =
  {
    "gimbal_pitch_joint",
    "gimbal_yaw0_joint",
    "gimbal_yaw1_joint",
    "gimbal_pitch_odom_joint",
    "gimbal_yaw0_odom_joint",
    "gimbal_yaw1_odom_joint",
  };
  
  // 如果IMU数据还未更新，使用last_gimbal_*_odom_joint_作为备用
  // 使用标志位判断是否已更新，避免0.0值被误判为未更新
  double pitch_value = imu_gimbal_pitch_;
  double yaw1_value  = imu_gimbal_yaw1_updated_ ? imu_gimbal_yaw1_ : last_gimbal_yaw1_odom_joint_;
  double yaw0_value  = imu_yaw0_yaw_updated_ ? imu_yaw0_yaw_ : last_gimbal_yaw0_odom_joint_;
  
  joint_msg.position =
  {
    pitch_value,                    // pitch关节角度（来自云台顶端IMU） + 云台顶端IMU的pitch = pitch关节角度
    yaw0_value,                     // yaw0关节角度（来自yaw0的IMU） + yaw0的IMU的yaw = yaw0关节角度
    yaw1_value,                     // yaw1关节角度（来自云台顶端IMU） + 云台顶端IMU的yaw = yaw1关节角度
    last_gimbal_pitch_odom_joint_,  // pitch累积角度
    last_gimbal_yaw0_odom_joint_,   // yaw0累积角度
    last_gimbal_yaw1_odom_joint_,   // yaw1累积角度
  };
  
  joint_state_pub_->publish(joint_msg);
}

// ============================================================================
// 发布事件数据
// ============================================================================

void SerialDriverNode::publishEventData(const variable_robot_ros2::ReceiveEventData &event_data)
{
  sentry_interfaces::msg::RobotEvent msg;

  msg.non_overlapping_supply_zone = event_data.data.non_overlapping_supply_zone;
  msg.overlapping_supply_zone     = event_data.data.overlapping_supply_zone;
  msg.supply_zone                 = event_data.data.supply_zone;
  msg.small_energy                = event_data.data.small_energy;
  msg.big_energy                  = event_data.data.big_energy;
  msg.central_highland            = event_data.data.central_highland;
  msg.trapezoidal_highland        = event_data.data.trapezoidal_highland;
  msg.center_gain_zone            = event_data.data.center_gain_zone;

  robot_event_pub_->publish(msg);

  // 调试输出：事件数据
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] EventData parsed: "
              << "non_overlap_supply=" << static_cast<int>(msg.non_overlapping_supply_zone)
              << ", overlap_supply=" << static_cast<int>(msg.overlapping_supply_zone)
              << ", supply_zone=" << static_cast<int>(msg.supply_zone)
              << ", small_energy=" << static_cast<int>(msg.small_energy)
              << ", big_energy=" << static_cast<int>(msg.big_energy)
              << ", central_highland=" << static_cast<int>(msg.central_highland)
              << ", trapezoidal_highland=" << static_cast<int>(msg.trapezoidal_highland)
              << ", center_gain_zone=" << static_cast<int>(msg.center_gain_zone)
              << std::endl;
    std::cout.flush();
  }
}

// ============================================================================
// 发布比赛状态 (GameStatus)
// ============================================================================

void SerialDriverNode::publishGameStatus(const variable_robot_ros2::ReceiveGameStatusData &game_status_data)
{
  sentry_interfaces::msg::GameStatus msg;

  msg.game_progress = game_status_data.data.game_progress;
  msg.stage_remain_time = game_status_data.data.stage_remain_time;

  game_status_pub_->publish(msg);

  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] GameStatus parsed: "
              << "game_progress=" << static_cast<int>(msg.game_progress)
              << ", stage_remain_time=" << msg.stage_remain_time
              << std::endl;
    std::cout.flush();
  }
}

// ============================================================================
// 发布所有机器人血量
// ============================================================================

void SerialDriverNode::publishAllRobotHp(const variable_robot_ros2::ReceiveAllRobotHpData &all_robot_hp)
{
  sentry_interfaces::msg::RobotHp msg;

  msg.red_1_robot_hp = all_robot_hp.data.red_1_robot_hp;
  msg.red_2_robot_hp = all_robot_hp.data.red_2_robot_hp;
  msg.red_3_robot_hp = all_robot_hp.data.red_3_robot_hp;
  msg.red_4_robot_hp = all_robot_hp.data.red_4_robot_hp;
  msg.red_7_robot_hp = all_robot_hp.data.red_7_robot_hp;
  msg.red_outpost_hp = all_robot_hp.data.red_outpost_hp;
  msg.red_base_hp = all_robot_hp.data.red_base_hp;

  msg.blue_1_robot_hp = all_robot_hp.data.blue_1_robot_hp;
  msg.blue_2_robot_hp = all_robot_hp.data.blue_2_robot_hp;
  msg.blue_3_robot_hp = all_robot_hp.data.blue_3_robot_hp;
  msg.blue_4_robot_hp = all_robot_hp.data.blue_4_robot_hp;
  msg.blue_7_robot_hp = all_robot_hp.data.blue_7_robot_hp;
  msg.blue_outpost_hp = all_robot_hp.data.blue_outpost_hp;
  msg.blue_base_hp = all_robot_hp.data.blue_base_hp;

  robot_hp_pub_->publish(msg);

  // 调试输出：全场血量（简要）
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] AllRobotHp parsed: "
              << "R1=" << msg.red_1_robot_hp
              << ", R2=" << msg.red_2_robot_hp
              << ", R3=" << msg.red_3_robot_hp
              << ", R4=" << msg.red_4_robot_hp
              << ", B1=" << msg.blue_1_robot_hp
              << ", B2=" << msg.blue_2_robot_hp
              << ", B3=" << msg.blue_3_robot_hp
              << ", B4=" << msg.blue_4_robot_hp
              << std::endl;
    std::cout.flush();
  }
}



// ============================================================================
// 发布地面机器人位置
// ============================================================================

void SerialDriverNode::publishGroundRobotPosition(const variable_robot_ros2::ReceiveGroundRobotPosition &ground_robot_position)
{
  sentry_interfaces::msg::RobotPosition msg;

  msg.standard_1_position.x = ground_robot_position.data.hero_x;
  msg.standard_1_position.y = ground_robot_position.data.hero_y;
  msg.standard_2_position.x = ground_robot_position.data.engineer_x;
  msg.standard_2_position.y = ground_robot_position.data.engineer_y;
  msg.standard_3_position.x = ground_robot_position.data.standard_3_x;
  msg.standard_3_position.y = ground_robot_position.data.standard_3_y;
  msg.standard_4_position.x = ground_robot_position.data.standard_4_x;
  msg.standard_4_position.y = ground_robot_position.data.standard_4_y;

  robot_position_pub_->publish(msg);

  // 调试输出：地面机器人位置
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] RobotPosition parsed: "
              << "std1=(" << msg.standard_1_position.x << "," << msg.standard_1_position.y << ")"
              << ", std2=(" << msg.standard_2_position.x << "," << msg.standard_2_position.y << ")"
              << ", std3=(" << msg.standard_3_position.x << "," << msg.standard_3_position.y << ")"
              << ", std4=(" << msg.standard_4_position.x << "," << msg.standard_4_position.y << ")"
              << std::endl;
    std::cout.flush();
  }
}

// ============================================================================
// 发布RFID状态
// ============================================================================

void SerialDriverNode::publishRfidStatus(const variable_robot_ros2::ReceiveRfidStatus &rfid_status)
{
  sentry_interfaces::msg::RobotRfid msg;

  msg.base_gain_point = rfid_status.data.base_gain_point;
  msg.central_highland_gain_point = rfid_status.data.central_highland_gain_point;
  msg.enemy_central_highland_gain_point = rfid_status.data.enemy_central_highland_gain_point;
  msg.friendly_trapezoidal_highland_gain_point = rfid_status.data.friendly_trapezoidal_highland_gain_point;
  msg.enemy_trapezoidal_highland_gain_point = rfid_status.data.enemy_trapezoidal_highland_gain_point;
  msg.friendly_fly_ramp_front_gain_point = rfid_status.data.friendly_fly_ramp_front_gain_point;
  msg.friendly_fly_ramp_back_gain_point = rfid_status.data.friendly_fly_ramp_back_gain_point;
  msg.enemy_fly_ramp_front_gain_point = rfid_status.data.enemy_fly_ramp_front_gain_point;
  msg.enemy_fly_ramp_back_gain_point = rfid_status.data.enemy_fly_ramp_back_gain_point;
  msg.friendly_central_highland_lower_gain_point = rfid_status.data.friendly_central_highland_lower_gain_point;
  msg.friendly_central_highland_upper_gain_point = rfid_status.data.friendly_central_highland_upper_gain_point;
  msg.enemy_central_highland_lower_gain_point = rfid_status.data.enemy_central_highland_lower_gain_point;
  msg.enemy_central_highland_upper_gain_point = rfid_status.data.enemy_central_highland_upper_gain_point;
  msg.friendly_highway_lower_gain_point = rfid_status.data.friendly_highway_lower_gain_point;
  msg.friendly_highway_upper_gain_point = rfid_status.data.friendly_highway_upper_gain_point;
  msg.enemy_highway_lower_gain_point = rfid_status.data.enemy_highway_lower_gain_point;
  msg.enemy_highway_upper_gain_point = rfid_status.data.enemy_highway_upper_gain_point;
  msg.friendly_fortress_gain_point = rfid_status.data.friendly_fortress_gain_point;
  msg.friendly_outpost_gain_point = rfid_status.data.friendly_outpost_gain_point;
  msg.friendly_supply_zone_non_exchange = rfid_status.data.friendly_supply_zone_non_exchange;
  msg.friendly_supply_zone_exchange = rfid_status.data.friendly_supply_zone_exchange;
  msg.friendly_big_resource_island = rfid_status.data.friendly_big_resource_island;
  msg.enemy_big_resource_island = rfid_status.data.enemy_big_resource_island;
  msg.center_gain_point = rfid_status.data.center_gain_point;
  
  robot_rfid_pub_->publish(msg);

  // 调试输出：RFID 状态（只打印部分关键位）
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] RfidStatus parsed: "
              << "base_gain=" << static_cast<int>(msg.base_gain_point)
              << ", central_highland=" << static_cast<int>(msg.central_highland_gain_point)
              << ", fortress=" << static_cast<int>(msg.friendly_fortress_gain_point)
              << ", outpost=" << static_cast<int>(msg.friendly_outpost_gain_point)
              << ", center_gain=" << static_cast<int>(msg.center_gain_point)
              << std::endl;
    std::cout.flush();
  }
}

// ============================================================================
// 发布机器人状态
// ============================================================================

void SerialDriverNode::publishRobotStatus(const variable_robot_ros2::ReceiveRobotStatus &robot_status)
{
  sentry_interfaces::msg::RobotStatus msg;

  msg.robot_id = robot_status.data.robot_id;
  msg.robot_level = robot_status.data.robot_level;
  msg.current_hp = robot_status.data.current_up;
  msg.maximum_hp = robot_status.data.maximum_hp;
  msg.shooter_barrel_cooling_value = robot_status.data.shooter_barrel_cooling_value;
  msg.shooter_barrel_heat_limit = robot_status.data.shooter_barrel_heat_limit;
  msg.shooter_17mm_1_barrel_heat = robot_status.data.shooter_17mm_1_barrel_heat;
  msg.robot_pos.position.x = robot_status.data.robot_pos_x;
  msg.robot_pos.position.y = robot_status.data.robot_pos_y;
  msg.robot_pos.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), robot_status.data.robot_pos_angle));
  msg.armor_id = robot_status.data.armor_id;
  msg.hp_deduction_reason = robot_status.data.hp_deduction_reason;
  msg.projectile_allowance_17mm = robot_status.data.projectile_allowance_17mm;
  msg.remaining_gold_coin = robot_status.data.remaining_gold_coin;
  msg.is_hp_deduced = (last_hp_ > 0 && static_cast<uint16_t>(robot_status.data.current_up) < last_hp_);
  last_hp_ = robot_status.data.current_up;

  robot_status_pub_->publish(msg);

  // 调试输出：机器人状态
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] RobotStatus parsed: "
              << "id=" << static_cast<int>(msg.robot_id)
              << ", level=" << static_cast<int>(msg.robot_level)
              << ", hp=" << msg.current_hp << "/" << msg.maximum_hp
              << ", pos=(" << msg.robot_pos.position.x << "," << msg.robot_pos.position.y << ")"
              << ", yaw=" << robot_status.data.robot_pos_angle
              << ", armor_id=" << static_cast<int>(msg.armor_id)
              << ", reason=" << static_cast<int>(msg.hp_deduction_reason)
              << ", proj_allow=" << msg.projectile_allowance_17mm
              << ", coin=" << msg.remaining_gold_coin
              << std::endl;
    std::cout.flush();
  }
}

// ============================================================================
// 发布机器人状态
// ============================================================================

void SerialDriverNode::publishBuff(const variable_robot_ros2::ReceiveBuff &buff)
{
  sentry_interfaces::msg::RobotBuff msg;

  msg.recovery_buff       = buff.data.recovery_buff;
  msg.cooling_buff        = buff.data.cooling_buff;
  msg.defence_buff        = buff.data.defence_buff;
  msg.vulnerability_buff  = buff.data.vulnerability_buff;
  msg.attack_buff         = buff.data.attack_buff;
  msg.remaining_energy    = buff.data.remaining_energy;

  robot_buff_pub_->publish(msg);

  // 调试输出：Buff 信息
  if (enable_publish_debug_print_)
  {
    std::cout << "[serial_driver] Buff parsed: "
              << "recovery=" << static_cast<int>(msg.recovery_buff)
              << ", cooling=" << static_cast<int>(msg.cooling_buff)
              << ", defence=" << static_cast<int>(msg.defence_buff)
              << ", vulnerability=" << static_cast<int>(msg.vulnerability_buff)
              << ", attack=" << msg.attack_buff
              << ", energy=" << static_cast<int>(msg.remaining_energy)
              << std::endl;
    std::cout.flush();
  }
}

// ============================================================================
// 发布 Rmul2026 联盟赛专用数据 (比赛阶段、阶段剩余时间、自身血量)
// ============================================================================

void SerialDriverNode::publishRmul2026Data(const variable_robot_ros2::ReceiveRmul2026Data &rmul2026_data)
{
  sentry_interfaces::msg::Rmul2026Data msg;

  msg.game_progress = rmul2026_data.data.game_progress;
  // msg.stage_remain_time = rmul2026_data.data.stage_remain_time;
  msg.current_hp = rmul2026_data.data.current_hp;

  rmul2026_data_pub_->publish(msg);

  // 调试输出：Rmul2026 数据
  RCLCPP_INFO(this->get_logger(), "Rmul2026: game_progress=%u, current_hp=%u",
              msg.game_progress, msg.current_hp);
}

}  // namespace fyt::serial_driver
#include "rclcpp_components/register_node_macro.hpp"
//  用class_loader注册组件。
//  它作为一种入口点，允许组件在库中被发现
//  正在加载到正在运行的进程中。
RCLCPP_COMPONENTS_REGISTER_NODE(fyt::serial_driver::SerialDriverNode)