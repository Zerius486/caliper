/**
 * @file dev_dji_motor.h
 * @brief 大疆（DJI M2006/M3508/GM6020）纯粹执行器驱动（解耦控制律、绑定 BspFdcanBus）
 */

#ifndef DEV_DJI_MOTOR_H
#define DEV_DJI_MOTOR_H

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

  typedef enum
  {
    kDjiMotorTypeNone = 0U,
    kDjiMotorTypeM2006 = 1U,
    kDjiMotorTypeM3508 = 2U,
    kDjiMotorTypeGm6020 = 3U,
  } DjiMotorType;

  typedef struct
  {
    const char *name;    // 诊断名（如 "chassis_fl"）
    BspFdcanBus *bus;    // 绑定的 FDCAN 总线（NULL 仅用于离线单测）
    DjiMotorType type;   // M2006 / M3508 / GM6020
    uint8_t motor_id;    // 电机物理 ID：M2006/M3508 为 1..8，GM6020 为 1..7
    int8_t direction;    // 方向：+1 或 -1（传 0 默认 +1）
    uint32_t timeout_ms; // 超时阈值（0 使用默认 50 ms）
  } DjiMotorConfig;

  typedef struct
  {
    BspFdcanBus *bus;
    DjiMotorType type;
    uint32_t rx_std_id;
    uint32_t tx_group_id;
    uint8_t motor_id;
    uint8_t tx_slot; // 0..3
    int8_t direction;

    // 反馈状态（RX ISR 写，经 Seqlock 无锁发布）
    BspSeqlock seq;
    double continuous_angle_rad;
    float single_turn_angle_rad;
    float prev_single_turn_rad;
    int32_t total_rounds;
    float omega_rad_s;
    float current_a;
    float temperature_c;
    uint32_t rx_count;
    bool angle_initialized;

    // 控制目标（SI 安培，由临界区保护）
    float target_current_a;
    bool is_enabled;

    PeripheralGuard guard;
  } DjiMotor;

  /**
 * @brief 查询指定型号最大电流限幅（A）
 */
  float DjiMotorCurrentLimitA(DjiMotorType type);

  /**
 * @brief 初始化大疆电机并自动注册 FDCAN RX 分发回调
 */
  bool DjiMotorInit(DjiMotor *motor, const DjiMotorConfig *cfg);

  /**
 * @brief 注销 FDCAN RX 订阅并安全失能
 */
  void DjiMotorDeinit(DjiMotor *motor);

  /**
 * @brief 使能电机输出（受 PeripheralGuard 门禁保护）
 */
  bool DjiMotorEnable(DjiMotor *motor);

  /**
 * @brief 失能电机并将目标电流清零
 */
  void DjiMotorDisable(DjiMotor *motor);

  /**
 * @brief 设置目标电流（A，自动限幅；未使能或非有限值强制归零）
 */
  bool DjiMotorSetCurrent(DjiMotor *motor, float current_a);

  /**
 * @brief 解析 8 字节大疆反馈帧（供总线 RX 回调及主机单元测试调用）
 */
  void DjiMotorProcessFrame(DjiMotor *motor, const uint8_t rx_data[8], uint32_t now_ms);

  /**
 * @brief 无锁 Seqlock 读取统一只读反馈快照
 */
  bool DjiMotorGetFeedback(const DjiMotor *motor, MotorFeedback *out);

  /**
 * @brief 将一组属于同一 group_std_id 的大疆电机打包为 8 字节电流控制帧（支持任意数量）
 * @note 任何非 Enabled / 离线 / 故障电机均强制打包为 0
 */
  bool DjiMotorPackGroup(uint32_t group_std_id, DjiMotor *const *motors, size_t count,
                         uint8_t tx_data[8]);

  /**
 * @brief 聚合打包并经 bus 发送一组大疆电机电流帧（0x200 / 0x1FF / 0x1FE / 0x2FE）
 */
  bool DjiMotorGroupTransmit(BspFdcanBus *bus, uint32_t group_std_id, DjiMotor *const *motors,
                             size_t count);

#ifdef __cplusplus
}
#endif

#endif // DEV_DJI_MOTOR_H
