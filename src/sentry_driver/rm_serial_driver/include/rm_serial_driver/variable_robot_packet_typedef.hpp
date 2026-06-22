#ifndef RM_SERIAL_DRIVER__VARIABLE_ROBOT_PP_PACKET_TYPEDEF_HPP_
#define RM_SERIAL_DRIVER__VARIABLE_ROBOT_PP_PACKET_TYPEDEF_HPP_
/**
 * @brief  variable_robot_pp 协议专用的数据包类型定义（变长数据包）
 *
 * 设计目标：
 * - 和 MCU 侧的 variable_robot_pp 协议结构保持一一对应
 * - 仅用于 PC 上 variable_robot_protocol 的解析与收发
 */
#include <cstdint>
namespace variable_robot_ros2
{
// ============================================================================
// 数据包 ID 定义
// ============================================================================

// 接收数据包 ID
const uint8_t ID_RMUL2026              = 0x03;  // rmul2026
const uint8_t ID_IMU                   = 0x04;  // IMU 数据包
const uint8_t ID_GAME_STATUS           = 0x05;  // 比赛状态数据包
const uint8_t ID_EVENT_DATA            = 0x06;  // 事件数据包
const uint8_t ID_ALL_ROBOT_HP          = 0x08;  // 全场机器人hp信息数据包
const uint8_t ID_GROUND_ROBOT_POSITION = 0x0B;  // 地面机器人位置数据包
const uint8_t ID_RFID_STATUS           = 0x0C;  // RFID 增益点状态数据包
const uint8_t ID_ROBOT_STATUS          = 0x0D;  // 机器人状态数据包
const uint8_t ID_BUFF                  = 0x0F;  // 机器人增益和底盘能量数据包
// 发送数据包 ID
const uint8_t ID_ROBOT_CMD             = 0x01;  // 机器人控制指令数据包



// ============================================================================
// 注意：本文件适配 variable_robot_pp 协议
// - 帧头/帧尾由 VariablePacket 负责
// - 这里仅定义“数据区”的结构布局
// ============================================================================

#pragma pack(push, 1)
/********************************************************/
/* Receive data                                         */
/********************************************************/

// Rmul2026数据包
struct ReceiveRmul2026Data
{
  uint32_t time_stamp;
  struct
  {
    uint8_t game_progress;       // 比赛阶段 (NOT_START/PREPARATION/SELF_CHECKING/COUNT_DOWN/RUNNING/GAME_OVER)
    // int32_t stage_remain_time;   // 当前阶段剩余时间，单位：秒
    uint16_t current_hp;         // 当前自身血量
  }data;
};


// IMU 数据包
struct ReceiveImuData
{
  uint32_t time_stamp;
  struct
  {
    float yaw;        // rad
    float pitch;      // rad
    float roll;       // rad
    float yaw_vel;    // rad/s
    float pitch_vel;  // rad/s
    float roll_vel;   // rad/s
  } data;
};

// 比赛状态数据包
struct ReceiveGameStatusData
{
  uint32_t time_stamp;
  struct
  {
    uint8_t game_progress;       // 比赛阶段 (NOT_START/PREPARATION/SELF_CHECKING/COUNT_DOWN/RUNNING/GAME_OVER)
    int32_t stage_remain_time;   // 当前阶段剩余时间，单位：秒
  } data;
};

// 事件数据包
struct ReceiveEventData
{
  uint32_t time_stamp;

  struct
  {
    uint8_t non_overlapping_supply_zone : 1;  // 非重叠增益点
    uint8_t overlapping_supply_zone     : 1;  // 重叠增益点
    uint8_t supply_zone                 : 1;  // 增益点
    uint8_t small_energy                : 1;  // 小能量
    uint8_t big_energy                  : 1;  // 大能量
    uint8_t central_highland            : 2;  // 中心高地
    uint8_t reserved1                   : 1;  // 保留1
    uint8_t trapezoidal_highland        : 2;  // 梯形高地
    uint8_t center_gain_zone            : 2;  // 中心增益点
    uint8_t reserved2                   : 4;  // 保留2
  } data;
};

// 全场机器人hp信息数据包
struct ReceiveAllRobotHpData
{
  uint32_t time_stamp;
  struct
  {
    // 红方机器人hp
    uint16_t red_1_robot_hp;
    uint16_t red_2_robot_hp;
    uint16_t red_3_robot_hp;
    uint16_t red_4_robot_hp;
    uint16_t red_7_robot_hp;
    uint16_t red_outpost_hp;
    uint16_t red_base_hp;
    // 蓝方机器人hp
    uint16_t blue_1_robot_hp;
    uint16_t blue_2_robot_hp;
    uint16_t blue_3_robot_hp;
    uint16_t blue_4_robot_hp;
    uint16_t blue_7_robot_hp;
    uint16_t blue_outpost_hp;
    uint16_t blue_base_hp;
  } data;
};

// 地面机器人位置数据包
struct ReceiveGroundRobotPosition
{
  uint32_t time_stamp;
  struct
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
  } data;
};

// RFID 状态数据包
struct ReceiveRfidStatus
{
  uint32_t time_stamp;
  struct
  {
    uint32_t base_gain_point                            : 1;  // 基地增益点
    uint32_t central_highland_gain_point                : 1;  // 中心高地增益点
    uint32_t enemy_central_highland_gain_point          : 1;  // 敌方中心高地增益点
    uint32_t friendly_trapezoidal_highland_gain_point   : 1;  // 我方梯形高地增益点
    uint32_t enemy_trapezoidal_highland_gain_point      : 1;  // 敌方梯形高地增益点
    uint32_t friendly_fly_ramp_front_gain_point         : 1;  // 我方飞坡前增益点
    uint32_t friendly_fly_ramp_back_gain_point          : 1;  // 我方飞坡后增益点
    uint32_t enemy_fly_ramp_front_gain_point            : 1;  // 敌方飞坡前增益点
    uint32_t enemy_fly_ramp_back_gain_point             : 1;  // 敌方飞坡后增益点
    uint32_t friendly_central_highland_lower_gain_point : 1;  // 我方高地后增益点
    uint32_t friendly_central_highland_upper_gain_point : 1;  // 我方高地前增益点
    uint32_t enemy_central_highland_lower_gain_point    : 1;  // 敌方高地后增益点
    uint32_t enemy_central_highland_upper_gain_point    : 1;  // 敌方高地前增益点
    uint32_t friendly_highway_lower_gain_point          : 1;  // 我方公路后增益点
    uint32_t friendly_highway_upper_gain_point          : 1;  // 我方公路前增益点
    uint32_t enemy_highway_lower_gain_point             : 1;  // 敌方公路后增益点
    uint32_t enemy_highway_upper_gain_point             : 1;  // 敌方公路前增益点
    uint32_t friendly_fortress_gain_point               : 1;  // 我方要塞增益点
    uint32_t friendly_outpost_gain_point                : 1;  // 我方据点增益点
    uint32_t friendly_supply_zone_non_exchange          : 1;  // 我方非交换增益点
    uint32_t friendly_supply_zone_exchange              : 1;  // 我方交换增益点
    uint32_t friendly_big_resource_island               : 1;  // 我方大资源岛增益点
    uint32_t enemy_big_resource_island                  : 1;  // 敌方大资源岛增益点
    uint32_t center_gain_point                          : 1;  // 中心增益点
    uint32_t reserved                                   : 8;  // 保留
  } data;
};

// 机器人状态数据包
struct ReceiveRobotStatus
{
  uint32_t time_stamp;

  struct
  {
    uint8_t  robot_id;                      // 机器人id
    uint8_t  robot_level;                   // 机器人等级
    uint16_t current_up;                    // 当前能量
    uint16_t maximum_hp;                    // 最大血量
    uint16_t shooter_barrel_cooling_value;  // 弹仓冷却值
    uint16_t shooter_barrel_heat_limit;     // 弹仓热量上限
    uint16_t shooter_17mm_1_barrel_heat;    // 17mm 1弹仓热量

    float robot_pos_x;                      // 机器人x坐标
    float robot_pos_y;                      // 机器人y坐标
    float robot_pos_angle;                  // 机器人角度

    uint8_t armor_id           : 4;        // 装甲板id
    uint8_t hp_deduction_reason: 4;        // 血量扣除原因

    uint16_t projectile_allowance_17mm;    // 17mm 项目iles allowance
    uint16_t remaining_gold_coin;          // 剩余金币
  } data;
};
// 机器人增益和底盘能量数据包
struct ReceiveBuff
{
  uint32_t time_stamp;

  struct
  {
    uint8_t  recovery_buff;                // 回复增益
    uint8_t  cooling_buff;                 // 冷却增益
    uint8_t  defence_buff;                 // 防御增益
    uint8_t  vulnerability_buff;           // 취약增益
    uint16_t attack_buff;                  // 攻击增益
    uint8_t  remaining_energy;             // 剩余能量
  } data;
};

/********************************************************/
/* Send data                                            */
/********************************************************/

// 发送机器人控制指令
struct SendRobotCmdData
{
  // 如有需要可以在此处增加 time_stamp 等字段
  float vx;   // X方向线速度 (m/s)
  float vy;   // Y方向线速度 (m/s)
  float wz;   // Z轴角速度 (rad/s)
};
#pragma pack(pop)

}  // namespace variable_robot_ros2

#endif  // RM_SERIAL_DRIVER__VARIABLE_ROBOT_PP_PACKET_TYPEDEF_HPP_
