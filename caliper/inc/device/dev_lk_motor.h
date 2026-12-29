/**
 * @file dev_lk_motor.h
 * @brief 瓴控（LK）CAN 电机驱动（绑定 BspFdcanBus、支持故障解析与安全分组发送）
 */

#ifndef DEV_LK_MOTOR_H
#define DEV_LK_MOTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bsp_critical.h"
#include "bsp_fdcan.h"
#include "dev_motor.h"
#include "dev_peripheral.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kLkMotorGroupTxId = 0x280U,
    kLkMotorSingleBaseId = 0x140U,
    kLkMotorDefaultCurrentLimitUnits = 2000,
    kLkMotorDefaultEncoderBits = 16U,
  };

  typedef struct
  {
    const char *name;
    BspFdcanBus *bus;
    uint8_t motor_id;                  // 1..4（群发 0x280）或 1..32（单发 0x140 + id）
    int8_t direction;                  // +1 或 -1（传 0 默认 +1）
    int16_t current_limit_units;       // 电流单位限幅（0 使用默认 2000）
    float torque_constant_nm_per_unit; // 单位值到力矩换算系数（<= 0 使用默认 0.003645f）
    uint8_t encoder_bits;              // 编码器位数（14..18，0 使用默认 16）
    uint32_t timeout_ms;               // 超时阈值（0 使用默认 50 ms）
  } LkMotorConfig;

  typedef struct
  {
    BspFdcanBus *bus;
    uint32_t std_id;
    uint8_t motor_id;
    int8_t direction;
    int16_t current_limit_units;
    float torque_constant_nm_per_unit;
    uint32_t encoder_counts;

    BspSeqlock seq;
    double continuous_angle_rad;
    float single_turn_angle_rad;
    uint32_t prev_encoder;
    int32_t total_rounds;
    float omega_rad_s;
    float torque_nm;
    float temperature_c;
    uint32_t error_code;
    uint32_t rx_count;
    bool angle_initialized;

    int16_t target_current_units;
    bool is_enabled;

    PeripheralGuard guard;
  } LkMotor;

  bool LkMotorInit(LkMotor *motor, const LkMotorConfig *cfg);
  void LkMotorDeinit(LkMotor *motor);
  bool LkMotorEnable(LkMotor *motor);
  void LkMotorDisable(LkMotor *motor);
  bool LkMotorSetCurrentUnits(LkMotor *motor, int16_t current_units);
  bool LkMotorSetTorqueNm(LkMotor *motor, float torque_nm);
  void LkMotorProcessFrame(LkMotor *motor, const uint8_t rx_data[8], uint32_t now_ms);
  bool LkMotorGetFeedback(const LkMotor *motor, MotorFeedback *out);

  /**
 * @brief 请求清除电机错误（发送 0x9B 命令帧）
 */
  bool LkMotorRequestClearFault(LkMotor *motor, uint32_t now_ms);

  /**
 * @brief 受 PeripheralGuard 保护的 4 电机群发打包（0x280）与发送
 */
  bool LkMotorPackGroup(LkMotor *const *motors, size_t count, uint8_t tx_data[8]);
  bool LkMotorGroupTransmit(BspFdcanBus *bus, LkMotor *const *motors, size_t count);

#ifdef __cplusplus
}
#endif

#endif // DEV_LK_MOTOR_H
