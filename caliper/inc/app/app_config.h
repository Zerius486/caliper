/**
 * @file app_config.h
 * @brief 机器人系统配置定义（对齐 DM-MC02 硬件端口与五任务调度拓扑）
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_kinetics.h"
#include "alg_power.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kAppBoardSingle = 0U,
    kAppBoardGimbal = 1U,
    kAppBoardChassis = 2U,
  } AppBoardRole;

  typedef enum
  {
    kAppControlRemote = 0U,
    kAppControlHost = 1U,
    kAppControlVision = 2U,
    kAppControlBoardLink = 3U,
  } AppControlSource;

  typedef struct
  {
    AppBoardRole board_role;
    AppControlSource chassis_source;
    AppControlSource gimbal_source;
    AppControlSource shoot_source;
  } AppRobotConfig;

  typedef struct
  {
    uint32_t supervisor_period_ms; // 安全监督任务周期（默认 5 ms）
    uint32_t gimbal_period_ms;     // 云台控制周期（默认 1 ms）
    uint32_t chassis_period_ms;    // 底盘控制周期（默认 1 ms）
    uint32_t shoot_period_ms;      // 发射控制周期（默认 1 ms）
    uint32_t comm_max_wait_ms;     // 通信任务最大唤醒等待周期（默认 10 ms）
    uint32_t iwdg_timeout_ms;      // 硬件看门狗超时阈值（默认 500 ms）
    uint32_t heartbeat_timeout_ms; // 活跃控制任务心跳停滞门限（默认 100 ms）
  } AppTaskConfig;

  typedef struct
  {
    bool enable_remote;
    BspUartId remote_uart_id;

    bool enable_referee;
    BspUartId referee_uart_id;

    bool enable_seria;
    BspUartId seria_uart_id;

    bool enable_vision;
    BspUartId vision_uart_id;

    bool enable_board_link;
    BspFdcanId board_link_can_id;
  } AppCommunicationConfig;

  typedef struct
  {
    BspFdcanId bus_id;
    uint32_t tx_id;
    uint32_t rx_id;
    float reduction_ratio;
    float zero_angle;
    int8_t direction;
    PowerSupplyDomain power_supply;
  } AppMotorConfig;

  typedef struct
  {
    ChassisType type;
    ChassisParams params;
    float wheel_radius;
    float max_speed;
    float max_omega;
    bool has_supercap;
  } AppChassisConfig;

  typedef struct
  {
    float yaw_min;
    float yaw_max;
    float pitch_min;
    float pitch_max;
  } AppGimbalConfig;

  typedef struct
  {
    float friction_omega;
    float feed_angle;
    float max_frequency;
  } AppShootConfig;

  extern const AppRobotConfig g_app_robot_config;
  extern const AppTaskConfig g_app_task_config;
  extern const AppCommunicationConfig g_app_communication_config;
  extern const AppChassisConfig g_app_chassis_config;
  extern const AppGimbalConfig g_app_gimbal_config;
  extern const AppShootConfig g_app_shoot_config;

  /**
 * @brief 初始化基础通信总线与默认协议栈（在启动 FreeRTOS 调度器前调用一次）
 */
  void AppConfigInit(void);

#ifdef __cplusplus
}
#endif

#endif // APP_CONFIG_H
