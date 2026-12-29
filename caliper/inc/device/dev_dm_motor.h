/**
 * @file dev_dm_motor.h
 * @brief 达妙（DM）全系 CAN 电机驱动（绑定 BspFdcanBus、RX 确认使能、Seqlock 快照）
 */

#ifndef DEV_DM_MOTOR_H
#define DEV_DM_MOTOR_H

#include <stdbool.h>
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
    kDmMotorTypeNone = 0U,
    kDmMotorTypeJ4310 = 1U,
    kDmMotorTypeJ4340 = 2U,
    kDmMotorTypeJ6248P = 3U,
    kDmMotorTypeJ8009P = 4U,
    kDmMotorTypeJ10010L = 5U,
  } DmMotorType;

  typedef enum
  {
    kDmMotorModeMit = 0x000U,
    kDmMotorModePositionVelocity = 0x100U,
    kDmMotorModeVelocity = 0x200U,
    kDmMotorModeForcePosition = 0x300U,
  } DmMotorMode;

  typedef enum
  {
    kDmMotorCommandEnable = 0xFCU,
    kDmMotorCommandDisable = 0xFDU,
    kDmMotorCommandZeroOffset = 0xFEU,
    kDmMotorCommandClearError = 0xFBU,
  } DmMotorCommand;

  typedef enum
  {
    kDmMotorErrorDisabled = 0x00U,
    kDmMotorErrorEnabled = 0x01U,
    kDmMotorErrorMotorUnidentified = 0x02U,
    kDmMotorErrorOutputShaftUnidentified = 0x03U,
    kDmMotorErrorEncoderRead5 = 0x05U,
    kDmMotorErrorEncoderRead7 = 0x07U,
    kDmMotorErrorOverVoltage = 0x08U,
    kDmMotorErrorUnderVoltage = 0x09U,
    kDmMotorErrorOverCurrent = 0x0AU,
    kDmMotorErrorMosOverTemp = 0x0BU,
    kDmMotorErrorRotorOverTemp = 0x0CU,
    kDmMotorErrorCommLost = 0x0DU,
    kDmMotorErrorOverload = 0x0EU,
  } DmMotorErrorCode;

  typedef struct
  {
    float position_max; // 位置协议量程 PMAX（rad，> 0）
    float velocity_max; // 速度协议量程 VMAX（rad/s，> 0）
    float torque_max;   // 力矩协议量程 TMAX（N·m，> 0）
  } DmMotorLimits;

  typedef struct
  {
    const char *name;            // 诊断名（如 "gimbal_pitch"）
    BspFdcanBus *bus;            // 绑定的 FDCAN 总线（为 NULL 时仅允许离线单测 ProcessFrame）
    DmMotorType type;            // 电机型号预设
    DmMotorMode mode;            // 控制模式（决定发送 CAN ID 偏移）
    uint32_t tx_id;              // 电机 CAN ID（不含模式偏移，tx_id + mode <= 0x7FF）
    uint32_t master_id;          // 反馈帧 Master ID（<= 0x7FF）
    int8_t direction;            // 方向：+1 或 -1（传 0 默认 +1）
    uint32_t timeout_ms;         // 超时阈值（0 使用默认 50 ms）
    const DmMotorLimits *limits; // 可选自定义量程（NULL 使用型号默认预设）
  } DmMotorConfig;

  typedef struct
  {
    BspFdcanBus *bus;
    DmMotorType type;
    DmMotorMode mode;
    DmMotorLimits limits;
    uint32_t tx_id;
    uint32_t master_id;
    int8_t direction;
    bool enable_requested;

    // 多圈展开与反馈状态（由 RX ISR 写，经 seqlock 发布只读快照）
    BspSeqlock seq;
    double continuous_angle_rad;
    float raw_angle_rad;
    float prev_raw_angle_rad;
    int32_t wraps;
    float omega_rad_s;
    float torque_nm;
    float temperature_mos_c;
    float temperature_rotor_c;
    uint32_t rx_count;
    uint8_t error_code;
    bool angle_initialized;
    bool driver_enabled;

    // DmMotorService 轻量化保活节流时间戳
    uint32_t last_cmd_ms;
    bool has_cmd_tx;

    PeripheralGuard guard;
  } DmMotor;

  /**
 * @brief 判断达妙反馈高 4 位 ERR 码是否为故障（仅 0x00 失能与 0x01 使能为正常）
 */
  bool DmMotorErrorIsFault(uint8_t error_code);

  /**
 * @brief 查询指定型号的默认协议量程预设
 */
  bool DmMotorGetDefaultLimits(DmMotorType type, DmMotorLimits *out);

  /**
 * @brief 初始化达妙电机并自动注册 FDCAN RX 回调
 */
  bool DmMotorInit(DmMotor *motor, const DmMotorConfig *cfg);

  /**
 * @brief 注销 FDCAN RX 订阅并失能守护
 */
  void DmMotorDeinit(DmMotor *motor);

  /**
 * @brief 原子更新协议量程（position_max 改变时自动重置多圈展开）
 */
  bool DmMotorSetLimits(DmMotor *motor, const DmMotorLimits *limits);

  /**
 * @brief 重置多圈展开状态
 */
  void DmMotorResetUnwrap(DmMotor *motor);

  /**
 * @brief 计算当前模式下的发送 CAN 标准帧 ID（tx_id + mode）
 */
  uint32_t DmMotorTxId(const DmMotor *motor);

  /**
 * @brief 按实例 torque_max 将目标力矩换算为力位混控电流限幅单位值 [-10000, 10000]
 */
  float DmMotorTorqueToCurrentUnits(const DmMotor *motor, float torque_nm);

  /**
 * @brief 按实例 torque_max 将力位混控电流单位值反算为力矩（N·m）
 */
  float DmMotorCurrentUnitsToTorque(const DmMotor *motor, float current_units);

  /**
 * @brief 解析 8 字节达妙反馈帧（供总线 RX 回调及主机单元测试调用）
 */
  void DmMotorProcessFrame(DmMotor *motor, const uint8_t rx_data[8], uint32_t now_ms);

  /**
 * @brief 无锁 Seqlock 读取统一只读反馈快照
 */
  bool DmMotorGetFeedback(const DmMotor *motor, MotorFeedback *out);

  /**
 * @brief 打包特殊控制指令帧（0xFC / 0xFD / 0xFE / 0xFB），不篡改状态机
 */
  void DmMotorPackCommand(DmMotorCommand command, uint8_t tx_data[8]);

  /**
 * @brief 下发使能请求（发 0xFC，严格等待 RX 回帧 ERR==0x01 后由守护确认 Enabled）
 */
  bool DmMotorRequestEnable(DmMotor *motor);

  /**
 * @brief 下发失能请求（立即失能守护并发送 0xFD）
 */
  bool DmMotorRequestDisable(DmMotor *motor);

  /**
 * @brief 下发清除故障指令（发 0xFB 并按新鲜度退回安全待命）
 */
  bool DmMotorRequestClearFault(DmMotor *motor, uint32_t now_ms);

  /**
 * @brief 下发保存当前位置为零点指令（仅在非离线/非故障且发送成功时重置多圈）
 */
  bool DmMotorRequestZeroOffset(DmMotor *motor);

  /**
 * @brief 打包并发送 MIT 控制帧（非 Enabled/非 MIT 模式或非有限输入强制发零力矩）
 */
  bool DmMotorSendMit(DmMotor *motor, float pos_rad, float vel_rad_s, float kp, float kd,
                      float torque_nm);

  /**
 * @brief 打包并发送位置速度模式控制帧（自动对 vel_limit 取绝对值）
 */
  bool DmMotorSendPosVel(DmMotor *motor, float pos_rad, float vel_limit_rad_s);

  /**
 * @brief 打包并发送速度模式控制帧
 */
  bool DmMotorSendVel(DmMotor *motor, float vel_rad_s);

  /**
 * @brief 打包并发送力位混控模式控制帧
 */
  bool DmMotorSendForcePos(DmMotor *motor, float pos_rad, float vel_limit_rad_s,
                           float torque_limit_nm);

  /**
 * @brief 全模式通用轻量周期保活/恢复服务（按 20/50/100 ms 节流发送 0xFD / 0xFC / 0xFB）
 * @note 处于 Enabled 态时本函数不发控制帧，由调用方按实际模式调用 DmMotorSend*()
 */
  void DmMotorService(DmMotor *motor, bool want_enable, bool want_clear_fault, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif // DEV_DM_MOTOR_H
