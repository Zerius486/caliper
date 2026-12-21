#ifndef DEV_DJI_MOTOR_H
#define DEV_DJI_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_ladrc.h"
#include "alg_pid.h"
#include "dev_peripheral.h"

// DJI电机电流值限幅（单位值，原始CAN数据范围）
enum
{
  kDjiM2006MotorCurrentLimitU = 10000,
  kDjiM3508MotorCurrentLimitU = 16384,
  kDjiGm6020MotorCurrentLimitU = 16384,
};

// DJI电机电流值限幅（安培，SI单位制）
// GM6020需通过RoboMaster Assistant开启电流模式。
static const float kDjiM2006MotorCurrentLimitA = 10.0000f;
static const float kDjiM3508MotorCurrentLimitA = 20.0000f;
static const float kDjiGm6020MotorCurrentLimitA = 3.0000f;

// DJI电机默认 LADRC 控制增益估计 b0（可通过 DjiMotorLadrcConfig.b0 覆盖）
static const float kDjiM2006DefaultB0 = 200.0f;
static const float kDjiM3508DefaultB0 = 100.0f;
static const float kDjiGm6020DefaultB0 = 80.0f;

// DJI电机状态结构体
typedef struct
{
  bool is_enabled;           // 电机使能标志
  uint32_t id;               // 电机ID
  float angle;               // 当前单圈角度（rad）
  int32_t total_round;       // 多圈计数
  float continuous_angle;    // 当前连续角度（rad）
  float last_angle;          // 上一次单圈角度（rad）
  bool is_angle_initialized; // 连续角度初始化标志
  float given_angle;         // 目标角度（rad）
  float ff_omega;            // 速度前馈（rad/s，可选，默认0）
  float ff_accel;            // 参考加速度前馈（rad/s²，LADRC 模式入 u0）
  float ff_current;          // 扰动抵消/电流前馈（A，可选，默认0）
  float omega;               // 当前角速度（rad/s）
  float given_omega;         // 目标角速度（rad/s）
  float current;             // 当前电流（A）
  float given_current;       // 目标电流（A）
  float temperature;         // 温度（℃）
  union
  {
    struct
    {
      PidObject speed_loop;    // 速度环PID控制器
      PidObject position_loop; // GM6020位置环PID控制器
    };
    LadrcObject ladrc_loop;    // ZOH 离散 LADRC 控制器（速度环1阶 / 位置环2阶）
  };
} DjiMotorState;

// DJI电机类型枚举
typedef enum
{
  kDjiMotorNone = 0, // 无类型
  kDjiMotorM2006,    // M2006电机
  kDjiMotorM3508,    // M3508电机
  kDjiMotorGm6020,   // GM6020电机
} DjiMotorType;

// DJI电机控制模式枚举
typedef enum
{
  kDjiMotorModeSpeed = 1,    // 速度控制模式（PID速度环 / 1阶LADRC）
  kDjiMotorModePosition = 2, // 位置控制模式（GM6020串级PID / 2阶LADRC）
} DjiMotorMode;

// DJI电机控制器类型枚举
typedef enum
{
  kDjiMotorCtrlPid = 0,   // 传统串级 PID 控制（默认兼容）
  kDjiMotorCtrlLadrc = 1, // ZOH 离散线性自抗扰控制（LADRC）
} DjiMotorControllerType;

// DJI电机 LADRC 参数配置结构体
typedef struct
{
  float omega_0;      // 观测器带宽（rad/s，> 0）
  float omega_c;      // 控制器带宽（rad/s，> 0）
  float b0;           // 控制增益估计（<= 0 时使用型号标称默认值）
  uint32_t period_ms; // 离散控制周期（ms，> 0，绑定任务周期）
} DjiMotorLadrcConfig;

// DJI电机对象结构体
typedef struct
{
  DjiMotorState state;              // 电机状态
  DjiMotorType type;                // 电机类型
  DjiMotorMode mode;                // 控制模式
  DjiMotorControllerType ctrl_type; // 控制器类型（PID / LADRC）
  int8_t direction;                 // 电机方向标志（+1 正向，-1 反向）
  PeripheralGuard guard;            // 统一外设生命周期守护对象
} DjiMotor;

// DJI电机只读原子快照结构体
typedef struct
{
  float angle;                 // 当前单圈角度（rad）
  float continuous_angle;      // 当前连续角度（rad）
  int32_t total_round;         // 多圈计数
  float omega;                 // 当前角速度（rad/s）
  float current;               // 当前电流（A）
  float temperature;           // 温度（℃）
  bool is_angle_initialized;   // 连续角度初始化标志
  bool is_enabled;             // 电机使能标志
  PeripheralState guard_state; // 外设守护状态
} DjiMotorSnapshot;

// API函数声明
float DjiMotorCurrentUnitsToAmperes(DjiMotorType type, int16_t current_units);
int16_t DjiMotorCurrentAmperesToUnits(DjiMotorType type, float current_a);
float DjiMotorDefaultB0(DjiMotorType type);
void DjiMotorInit(DjiMotor *motor, DjiMotorType type, DjiMotorMode mode,
                  PidConfig *speed_pid_config, PidConfig *position_pid_config);
bool DjiMotorInitLadrc(DjiMotor *motor, DjiMotorType type, DjiMotorMode mode,
                       const DjiMotorLadrcConfig *config);
bool DjiMotorEnable(DjiMotor *motor);
void DjiMotorDisable(DjiMotor *motor);
void DjiMotorSetDirection(DjiMotor *motor, int8_t direction);
void DjiMotorSetFeedforward(DjiMotor *motor, float ff_omega, float ff_current);
void DjiMotorSetLadrcFeedforward(DjiMotor *motor, float ref_dot, float ref_ddot,
                                 float ff_dist_current);
bool DjiMotorGetSnapshot(const DjiMotor *motor, DjiMotorSnapshot *out);
bool DjiMotorSetLadrcBandwidth(DjiMotor *motor, float omega_0, float omega_c);
bool DjiMotorSetLadrcB0(DjiMotor *motor, float b0);
bool DjiMotorSetLadrcPeriodMs(DjiMotor *motor, uint32_t period_ms);
void DjiMotorLadrcPeriodCallback(void *context, uint32_t period_ms);
void DjiMotorTrackOutput(DjiMotor *motor, float executed_current_a);
void DjiMotorUpdate(DjiMotor *motor, uint8_t *rx_data);
void DjiMotorCurrentCalculate(DjiMotor *motor);
void DjiMotorCurrentCalculateWithFeedback(DjiMotor *motor,
                                          float position_feedback,
                                          float omega_feedback);
void DjiMotorPackCurrentGroup(DjiMotor *const motors[], uint8_t motor_count,
                               uint32_t tx_id, uint8_t tx_data[8]);

#endif // DEV_DJI_MOTOR_H
