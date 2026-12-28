#ifndef DEV_DM_MOTOR_H
#define DEV_DM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "dev_peripheral.h"

enum
{
  kDmMotorCanDataLength = 8,                   // 达妙CAN数据帧长度
  kDmForcePositionDefaultVelocityLimit = 1200, // 力位混控默认速度限制
};

// J4310默认协议量程，应与电机端PMAX、VMAX、TMAX保持一致。
static const float kDmMotorPositionMin = -12.5f;
static const float kDmMotorPositionMax = 12.5f;
static const float kDmMotorVelocityMin = -30.0f;
static const float kDmMotorVelocityMax = 30.0f;
static const float kDmMotorKpMin = 0.0f;
static const float kDmMotorKpMax = 500.0f;
static const float kDmMotorKdMin = 0.0f;
static const float kDmMotorKdMax = 5.0f;
static const float kDmMotorTorqueMin = -10.0f;
static const float kDmMotorTorqueMax = 10.0f;
static const float kDmMotorCurrentUnitsMax = 10000.0f;

// J4340 (24V 默认) 协议量程预设（48V 版 VMAX 通常为 10 rad/s，可通过 DmMotorSetLimits 调整）。
static const float kDmMotorJ4340PositionMax = 12.5f;
static const float kDmMotorJ4340VelocityMax = 8.0f;
static const float kDmMotorJ4340TorqueMax = 28.0f;

// J6248P 协议量程预设（上电使能前请与达妙调试助手中的 PMAX/VMAX/TMAX 核对）。
static const float kDmMotorJ6248PPositionMax = 12.5f;
static const float kDmMotorJ6248PVelocityMax = 20.0f;
static const float kDmMotorJ6248PTorqueMax = 120.0f;

// J8009P协议量程预设，可通过电机对象按实际配置调整。
static const float kDmMotorJ8009PPositionMax = 12.5f;
static const float kDmMotorJ8009PVelocityMax = 45.0f;
static const float kDmMotorJ8009PTorqueMax = 54.0f;

// J10010L 协议量程预设（协议 TMAX 默认 200 Nm，机械峰值约 120 Nm）。
static const float kDmMotorJ10010LPositionMax = 12.5f;
static const float kDmMotorJ10010LVelocityMax = 25.0f;
static const float kDmMotorJ10010LTorqueMax = 200.0f;

// 达妙电机类型枚举
typedef enum
{
  kDmMotorTypeNone = 0, // 未指定型号
  kDmMotorTypeJ4310,    // J4310系列
  kDmMotorTypeJ8009P,   // J8009P系列
  kDmMotorTypeJ4340,    // J4340系列（DM4340）
  kDmMotorTypeJ6248P,   // J6248P系列（DM6248）
  kDmMotorTypeJ10010L,  // J10010L系列（DM10010L）
} DmMotorType;

// 达妙电机对称协议量程，与电机端配置保持一致，不代表机械限幅。
typedef struct
{
  float position_max; // 位置量程绝对值（rad）
  float velocity_max; // 速度量程绝对值（rad/s）
  float torque_max;   // 力矩量程绝对值（Nm）
} DmMotorLimits;

// 达妙电机控制模式枚举，数值为发送CAN ID偏移量。
typedef enum
{
  kDmMotorModeMit = 0x000,              // MIT模式
  kDmMotorModePositionVelocity = 0x100, // 位置速度模式
  kDmMotorModeVelocity = 0x200,         // 速度模式
  kDmMotorModeForcePosition = 0x300,    // 力位混控模式
} DmMotorMode;

// 达妙电机特殊控制命令
typedef enum
{
  kDmMotorCommandEnable = 0xFC,     // 进入电机模式
  kDmMotorCommandDisable = 0xFD,    // 退出电机模式
  kDmMotorCommandZeroOffset = 0xFE, // 保存当前位置为零点
  kDmMotorCommandClearError = 0xFB, // 清除电机错误
} DmMotorCommand;

// 达妙电机反馈错误码（高 4 位 ERR：仅 0x00/0x01 为正常态，其余均视为故障）
typedef enum
{
  kDmMotorErrorDisabled = 0x00,                // 失能（正常）
  kDmMotorErrorEnabled = 0x01,                 // 使能（正常）
  kDmMotorErrorMotorUnidentified = 0x02,       // 电机侧未识别
  kDmMotorErrorOutputShaftUnidentified = 0x03, // 输出轴未识别
  kDmMotorErrorEncoderRead5 = 0x05,            // 读取编码器错误（5）
  kDmMotorErrorEncoderRead7 = 0x07,            // 读取编码器错误（7）
  kDmMotorErrorOverVoltage = 0x08,             // 过压
  kDmMotorErrorUnderVoltage = 0x09,            // 欠压
  kDmMotorErrorOverCurrent = 0x0A,             // 过流
  kDmMotorErrorMosOverTemp = 0x0B,             // MOS 过温
  kDmMotorErrorRotorOverTemp = 0x0C,           // 转子/线圈过温
  kDmMotorErrorCommLost = 0x0D,                // 通信丢失
  kDmMotorErrorOverload = 0x0E,                // 过载
} DmMotorErrorCode;

// DM 电机通用服务周期配置（ms）
typedef struct
{
  uint32_t probe_period_ms;        // 探测/离线唤醒发送 0xFD 周期（默认 20ms）
  uint32_t safe_disable_period_ms; // 安全失能态发送 0xFD 保活周期（默认 20ms）
  uint32_t enable_retry_ms;        // 就绪待命态重试 0xFC 周期（默认 50ms）
  uint32_t clear_err_retry_ms;     // 故障态重试 0xFB 周期（默认 100ms）
} DmMotorServiceConfig;

// DM 电机通用服务发送节流状态
typedef struct
{
  uint32_t last_probe_ms;
  uint32_t last_disable_ms;
  uint32_t last_enable_ms;
  uint32_t last_clear_err_ms;
  bool has_probe_tx;
  bool has_disable_tx;
  bool has_enable_tx;
  bool has_clear_tx;
  bool was_enabled;
} DmMotorServiceTracker;

// 达妙电机状态结构体
typedef struct
{
  bool is_enabled;    // 电机使能标志
  uint32_t id;        // 电机发送ID
  uint32_t master_id; // 电机反馈ID
  uint8_t error_code; // 电机错误码

  float raw_angle;         // 当前协议原始角度（rad，[-position_max, +position_max]）
  float previous_raw_angle;// 上一帧协议原始角度（rad）
  double continuous_angle; // 多圈展开后的连续角度（rad，双精度防多圈精度损失）
  int32_t wraps;           // 协议边界跨圈计数（以 2 * position_max 为周期）
  bool angle_initialized;  // 多圈展开初始化标志

  float angle;             // 当前连续角度（rad，由 continuous_angle 转换）
  float omega;             // 当前角速度（rad/s）
  float torque;            // 当前力矩（Nm）
  float temperature_mos;   // MOS温度（℃）
  float temperature_rotor; // 转子温度（℃）

  float given_angle;  // 目标角度（rad）
  float given_omega;  // 目标角速度（rad/s）
  float given_torque; // 目标力矩（Nm）
  float kp;           // MIT模式比例增益
  float kd;           // MIT模式微分增益

  uint16_t velocity_limit; // 力位混控速度限制
  uint16_t current_limit;  // 力位混控电流限制
} DmMotorState;

// 达妙电机对象结构体
typedef struct
{
  DmMotorState state;    // 电机状态
  DmMotorType type;      // 电机类型
  DmMotorMode mode;      // 控制模式
  DmMotorLimits limits;  // 协议量程
  int8_t direction;      // 电机方向标志（+1 正向，-1 反向）
  PeripheralGuard guard; // 统一外设生命周期守护对象
} DmMotor;

// 达妙电机只读原子快照结构体
typedef struct
{
  float raw_angle;         // 协议原始角度（rad，[-position_max, +position_max]）
  double continuous_angle; // 多圈展开后的连续角度（rad）
  float angle;             // 当前连续角度（rad）
  float omega;             // 当前角速度（rad/s）
  float torque;            // 当前力矩（Nm）
  float temperature_mos;   // MOS温度（℃）
  float temperature_rotor; // 转子温度（℃）
  int32_t wraps;           // 协议边界跨圈计数
  uint8_t error_code;      // 电机错误码
  bool angle_initialized;  // 多圈展开初始化标志
  bool is_enabled;         // 电机使能标志
  PeripheralState guard_state; // 外设守护状态
} DmMotorSnapshot;

// API函数声明
// 以下两个无对象参数的单位值换算接口仅保留 J4310 兼容；跨型号请使用 *For 版本。
float DmMotorTorqueToCurrentUnits(float torque_nm);
float DmMotorCurrentUnitsToTorque(float current_units);
float DmMotorTorqueToCurrentUnitsFor(const DmMotor *motor, float torque_nm);
float DmMotorCurrentUnitsToTorqueFor(const DmMotor *motor,
                                     float current_units);
bool DmMotorErrorIsFault(uint8_t error_code);
bool DmMotorGetDefaultLimits(DmMotorType type, DmMotorLimits *out);
bool DmMotorSetLimits(DmMotor *motor, const DmMotorLimits *limits);
uint32_t DmMotorTxId(const DmMotor *motor);
void DmMotorInit(DmMotor *motor, DmMotorType type, DmMotorMode mode,
                 uint32_t id, uint32_t master_id);
void DmMotorSetDirection(DmMotor *motor, int8_t direction);
void DmMotorResetUnwrap(DmMotor *motor);
bool DmMotorGetSnapshot(const DmMotor *motor, DmMotorSnapshot *out);
void DmMotorUpdate(DmMotor *motor, const uint8_t rx_data[8]);
void DmMotorPackCommand(DmMotor *motor, DmMotorCommand command,
                        uint8_t tx_data[8]);
void DmMotorPackEnable(DmMotor *motor, uint8_t tx_data[8]);
void DmMotorPackDisable(DmMotor *motor, uint8_t tx_data[8]);
void DmMotorPackZeroOffset(DmMotor *motor, uint8_t tx_data[8]);
void DmMotorPackClearError(DmMotor *motor, uint8_t tx_data[8]);
void DmMotorSetMitTarget(DmMotor *motor, float angle, float omega_ff,
                         float torque_ff);
void DmMotorPackMit(const DmMotor *motor, uint8_t tx_data[8]);
void DmMotorPackPositionVelocity(const DmMotor *motor, uint8_t tx_data[8]);
void DmMotorPackVelocity(const DmMotor *motor, uint8_t tx_data[8]);
void DmMotorPackForcePosition(const DmMotor *motor, uint8_t tx_data[8]);

void DmMotorServiceConfigInit(DmMotorServiceConfig *config);
void DmMotorServiceReset(DmMotorServiceTracker *tracker);
bool DmMotorServiceStep(DmMotor *motor, DmMotorServiceTracker *tracker,
                        const DmMotorServiceConfig *config, bool active,
                        bool clear_fault_req, float kp, float kd, float angle,
                        float omega_ff, float torque_ff, uint32_t now_ms,
                        uint32_t *tx_id_out, uint8_t tx_data_out[8],
                        bool *should_tx_out);

#endif // DEV_DM_MOTOR_H
