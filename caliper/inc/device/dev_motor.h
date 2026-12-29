/**
 * @file dev_motor.h
 * @brief 全系电机统一只读反馈快照定义（消除单圈/多圈角语义分歧）
 */

#ifndef DEV_MOTOR_H
#define DEV_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "dev_peripheral.h"

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief 大疆 / 达妙 / 瓴控电机统一无锁只读反馈快照（SI 单位制）
 */
  typedef struct
  {
    double continuous_angle_rad; // 多圈连续角（rad，双精度避免高速长时间旋转精度衰减）
    float single_turn_angle_rad; // 单圈/协议原始角（DJI/LK: [0, 2π)，DM: [-PMAX, +PMAX]）
    float omega_rad_s;           // 角速度（rad/s）
    float torque_nm;             // 力矩（N·m，DM 与配置了转矩常数的电机有效）
    float current_a;             // 电流（A，DJI/LK 有效）
    float temperature_c;         // 电机/转子温度（℃）
    float temperature_mos_c;     // MOS 温度（℃，DM 有效，其余为 0）
    uint32_t error_code;         // 驱动器原始错误码
    uint32_t rx_count;           // 累计合法反馈帧计数
    bool angle_initialized;      // 是否已收到首帧建立多圈基准
    bool is_enabled;             // 驱动器确认的使能状态
    PeripheralState guard_state; // PeripheralGuard 当前生命周期状态
  } MotorFeedback;

#ifdef __cplusplus
}
#endif

#endif // DEV_MOTOR_H
