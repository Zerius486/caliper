/**
 * @file bringup_motor_demo.c
 * @brief 标准单 DM 电机匀速闭环 / 纯力矩开环诊断 Bring-up Demo（基于 app_seria_link）
 * @note
 * - 上电默认安全失能（0xFD），支持速度闭环与纯力矩开环诊断模式切换。
 * - 默认必带 dm_err_code 遥测通道与 TRQ_SAT 饱和标志（直接读取 PidObject.is_saturated）。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_motion.h"
#include "alg_pid.h"
#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

#ifndef BRINGUP_CAN_HANDLE
#define BRINGUP_CAN_HANDLE hfdcan3
#endif
#ifndef BRINGUP_UART_HANDLE
#define BRINGUP_UART_HANDLE huart7
#endif
#ifndef BRINGUP_BOARD_CAN_INIT
#define BRINGUP_BOARD_CAN_INIT board_init_fdcan3
#endif
#ifndef BRINGUP_BOARD_UART_INIT
#define BRINGUP_BOARD_UART_INIT board_init_uart7
#endif
#ifndef BRINGUP_BAUDRATE
#define BRINGUP_BAUDRATE kSeriaDefaultBaudrate
#endif
#ifndef BRINGUP_MOTOR_TYPE
#define BRINGUP_MOTOR_TYPE kDmMotorTypeJ4310
#endif
#ifndef BRINGUP_MOTOR_TX_ID
#define BRINGUP_MOTOR_TX_ID 0x02U
#endif
#ifndef BRINGUP_MOTOR_RX_ID
#define BRINGUP_MOTOR_RX_ID 0x12U
#endif
#ifndef BRINGUP_MOTOR_DIR
#define BRINGUP_MOTOR_DIR 1
#endif

static const float kTargetVelMin = -12.0f;
static const float kTargetVelMax = 12.0f;
static const float kVelRampRateRadS2 = 4.0f;
static const float kMaxSafeOmega = 20.0f;
static const float kMaxSafeTempC = 75.0f;
static const float kTorqueMaxMin = 0.2f;
static const float kTorqueMaxMax = 5.0f;
static const float kAtVelToleranceRadS = 0.15f;

enum
{
  kControlPeriodMs = 1U,
  kTelemetryPeriodMs = 5U,
};

typedef enum
{
  kDiagModeVelocity = 0, // 速度闭环模式
  kDiagModeTorque = 1,   // 纯力矩开环诊断模式
} BringupMotorMode;

typedef enum
{
  kMotorStatusOnline = (1U << 0),
  kMotorStatusEnabled = (1U << 1),
  kMotorStatusEstop = (1U << 2),
  kMotorStatusTrip = (1U << 3),
  kMotorStatusDmFault = (1U << 4),
  kMotorStatusAtVel = (1U << 5),
  kMotorStatusTorqSat = (1U << 6),
  kMotorStatusTorqueMode = (1U << 7),
} BringupMotorStatusBit;

typedef enum
{
  kMotorParamTargetVel = 0x01U,
  kMotorParamVelKp = 0x02U,
  kMotorParamVelKi = 0x03U,
  kMotorParamTauFf = 0x04U,
  kMotorParamTorqueMax = 0x05U,
  kMotorParamOpenTorque = 0x06U,
} BringupMotorParamId;

typedef enum
{
  kMotorActionEstop = 0x01U,
  kMotorActionClearFault = 0x02U,
  kMotorActionEnablePos = 0x03U,
  kMotorActionEnableNeg = 0x04U,
  kMotorActionRampStop = 0x05U,
  kMotorActionDisable = 0x06U,
  kMotorActionEnableTorqueMode = 0x07U,
} BringupMotorActionId;

#pragma pack(push, 1)

// 54 B 上行帧：必带 dm_err_code 与 TRQ_SAT 状态位
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupMotorStatusBit
  float vel_ref;        // CH2: 目标角速度 (rad/s)
  float omega;          // CH3: 反馈角速度 (rad/s)
  float vel_err;        // CH4: 速度误差 (rad/s)
  float angle_rad;      // CH5: 连续反馈角度 (rad)
  float torque_cmd;     // CH6: 下发力矩指令 (Nm)
  float torque_fb;      // CH7: 电机反馈力矩 (Nm)
  float dm_err_code;    // CH8: DM 原始 error_code (0..15)
  float tau_ff;         // CH9: 前馈/开环诊断力矩 (Nm)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH11: 累计接收帧数
  uint32_t drop_count;  // CH12: UART 发送丢帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupMotorTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupMotorTelemetryFrame) == 54U,
               "BringupMotorTelemetryFrame must be 54 bytes");

static DmMotor s_motor;
static DmMotorServiceTracker s_tracker;
static DmMotorServiceConfig s_svc_cfg;
static SeriaLink s_link;
static volatile uint32_t s_rx_count = 0U;

static PidObject s_vel_pid;
static MotionRamp s_vel_ramp;

static BringupMotorMode s_mode = kDiagModeVelocity;
static bool s_enable_req = false;
static bool s_estop = false;
static bool s_safety_tripped = false;
static bool s_clear_err_req = false;
static bool s_was_closed_loop = false;
static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static float s_target_vel = 2.0f;
static float s_tau_ff = 0.0f;
static float s_open_torque = 0.0f;
static float s_torque_max = 2.0f;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupMotor",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

static float SanitizeFloat(float v)
{
  return isfinite(v) ? v : 0.0f;
}

static bool InRange(float v, float lo, float hi)
{
  return isfinite(v) && v >= lo && v <= hi;
}

static void MotorCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != BRINGUP_MOTOR_RX_ID || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_motor, rx_buffer);
  s_rx_count++;
}

static void MotorUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ApplyCommand(const SeriaRxCommand *cmd, bool online)
{
  if (cmd->cmd == (uint8_t)kSeriaCmdSetParam)
  {
    switch ((BringupMotorParamId)cmd->param_id)
    {
    case kMotorParamTargetVel:
      if (InRange(cmd->value, kTargetVelMin, kTargetVelMax))
      {
        s_target_vel = cmd->value;
      }
      break;
    case kMotorParamVelKp:
      if (InRange(cmd->value, 0.0f, 2.0f))
      {
        (void)PidSetGains(&s_vel_pid, cmd->value, s_vel_pid.ki, s_vel_pid.kd);
      }
      break;
    case kMotorParamVelKi:
      if (InRange(cmd->value, 0.0f, 15.0f))
      {
        (void)PidSetGains(&s_vel_pid, s_vel_pid.kp, cmd->value, s_vel_pid.kd);
      }
      break;
    case kMotorParamTauFf:
      if (InRange(cmd->value, -3.0f, 3.0f))
      {
        s_tau_ff = cmd->value;
      }
      break;
    case kMotorParamTorqueMax:
      if (InRange(cmd->value, kTorqueMaxMin, kTorqueMaxMax))
      {
        s_torque_max = cmd->value;
        s_vel_pid.output_max = cmd->value;
        s_vel_pid.integral_max = cmd->value;
      }
      break;
    case kMotorParamOpenTorque:
      if (InRange(cmd->value, -kTorqueMaxMax, kTorqueMaxMax))
      {
        s_open_torque = cmd->value;
      }
      break;
    default:
      break;
    }
    return;
  }

  if (cmd->cmd == (uint8_t)kSeriaCmdAction)
  {
    switch ((BringupMotorActionId)cmd->param_id)
    {
    case kMotorActionEstop:
      s_estop = true;
      s_enable_req = false;
      PidReset(&s_vel_pid);
      s_was_closed_loop = false;
      break;
    case kMotorActionClearFault:
      s_estop = false;
      s_safety_tripped = false;
      s_clear_err_req = true;
      break;
    case kMotorActionEnablePos:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_mode = kDiagModeVelocity;
        s_target_vel = 2.0f;
        s_enable_req = true;
      }
      break;
    case kMotorActionEnableNeg:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_mode = kDiagModeVelocity;
        s_target_vel = -2.0f;
        s_enable_req = true;
      }
      break;
    case kMotorActionRampStop:
      s_target_vel = 0.0f;
      s_open_torque = 0.0f;
      break;
    case kMotorActionDisable:
      s_enable_req = false;
      PidReset(&s_vel_pid);
      s_was_closed_loop = false;
      break;
    case kMotorActionEnableTorqueMode:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_mode = kDiagModeTorque;
        s_enable_req = true;
      }
      break;
    default:
      break;
    }
  }
}

static void BringupMotorTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;

  // output_max == s_torque_max 仍能通过 s_vel_pid.is_saturated 准确反映内部限幅饱和
  PidConfig vel_cfg = {
      .kp = 0.20f,
      .ki = 1.50f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = s_torque_max,
      .integral_max = s_torque_max,
  };
  PidInit(&s_vel_pid, &vel_cfg);
  s_vel_ramp.value = 0.0f;

  DmMotorServiceConfigInit(&s_svc_cfg);
  DmMotorServiceReset(&s_tracker);
  PeripheralManagerInit();
  DmMotorInit(&s_motor, BRINGUP_MOTOR_TYPE, kDmMotorModeMit,
              BRINGUP_MOTOR_TX_ID, BRINGUP_MOTOR_RX_ID);
  DmMotorSetDirection(&s_motor, BRINGUP_MOTOR_DIR);
  (void)PeripheralManagerRegister(&s_motor.guard, false);

  FdcanInit(&BRINGUP_CAN_HANDLE, MotorCanRxCallback);
  (void)SeriaLinkInit(&s_link, &BRINGUP_UART_HANDLE, BRINGUP_BAUDRATE,
                      MotorUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    uint32_t rx_now = s_rx_count;
    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_motor, &snap);
    bool online = PeripheralIsOnline(&s_motor.guard) &&
                  snap.angle_initialized && (rx_now > 0U);
    float temp_max =
        (rx_now > 0U) ? fmaxf(snap.temperature_mos, snap.temperature_rotor)
                      : 0.0f;
    bool dm_fault = (snap.guard_state == kPeripheralStateFault) ||
                    (rx_now > 0U && DmMotorErrorIsFault(snap.error_code));

    SeriaRxCommand cmd;
    while (SeriaLinkPollCommand(&s_link, &cmd))
    {
      ApplyCommand(&cmd, online);
    }

    if (s_enable_req)
    {
      if (!online || dm_fault || !isfinite(snap.omega) ||
          temp_max >= kMaxSafeTempC || fabsf(snap.omega) > kMaxSafeOmega)
      {
        s_safety_tripped = true;
        s_enable_req = false;
        PidReset(&s_vel_pid);
        s_was_closed_loop = false;
      }
    }

    bool active = s_enable_req && !s_estop && !s_safety_tripped && online &&
                  !dm_fault;
    float torque_cmd = 0.0f;
    bool torque_sat = false;

    if (active && snap.guard_state == kPeripheralStateEnabled)
    {
      if (!s_was_closed_loop)
      {
        s_vel_ramp.value = MathClamp(snap.omega, kTargetVelMin, kTargetVelMax);
        PidReset(&s_vel_pid);
        s_was_closed_loop = true;
      }

      if (s_mode == kDiagModeTorque)
      {
        float raw_tau = s_open_torque;
        torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
        torque_sat = (torque_cmd != raw_tau);
      }
      else
      {
        float clamped_target =
            MathClamp(s_target_vel, kTargetVelMin, kTargetVelMax);
        float vel_ref = MotionRampUpdate(&s_vel_ramp, clamped_target,
                                         kVelRampRateRadS2, kVelRampRateRadS2,
                                         kDt);
        float vel_out = PidCalculate(&s_vel_pid, vel_ref, snap.omega);
        float raw_tau = vel_out + s_tau_ff;
        torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
        torque_sat = s_vel_pid.is_saturated || (torque_cmd != raw_tau);
        if (torque_cmd != raw_tau && s_vel_pid.is_antiwindup_enabled &&
            s_vel_pid.inv_dt > 0.0f)
        {
          PidTrackOutput(&s_vel_pid, torque_cmd - raw_tau, s_vel_pid.inv_dt);
        }
      }
    }
    else
    {
      s_was_closed_loop = false;
      PidReset(&s_vel_pid);
    }

    uint32_t tx_id = 0U;
    uint8_t tx_data[8] = {0};
    bool should_tx = false;
    bool clear_req = s_clear_err_req;
    s_clear_err_req = false;
    (void)DmMotorServiceStep(&s_motor, &s_tracker, &s_svc_cfg, active,
                             clear_req, 0.0f, 0.0f, 0.0f, 0.0f, torque_cmd,
                             now_ms, &tx_id, tx_data, &should_tx);
    if (should_tx)
    {
      (void)FdcanTransmit(&BRINGUP_CAN_HANDLE, tx_data, 8U, tx_id);
    }

    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      float vel_ref_out =
          (s_mode == kDiagModeTorque)
              ? 0.0f
              : (s_was_closed_loop ? s_vel_ramp.value : s_target_vel);
      float omega_out = online ? snap.omega : 0.0f;

      uint16_t status = 0U;
      if (online)
      {
        status |= (uint16_t)kMotorStatusOnline;
      }
      if (s_was_closed_loop)
      {
        status |= (uint16_t)kMotorStatusEnabled;
      }
      if (s_estop)
      {
        status |= (uint16_t)kMotorStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kMotorStatusTrip;
      }
      if (dm_fault)
      {
        status |= (uint16_t)kMotorStatusDmFault;
      }
      if (s_was_closed_loop && s_mode == kDiagModeVelocity &&
          fabsf(vel_ref_out - omega_out) <= kAtVelToleranceRadS)
      {
        status |= (uint16_t)kMotorStatusAtVel;
      }
      if (torque_sat)
      {
        status |= (uint16_t)kMotorStatusTorqSat;
      }
      if (s_mode == kDiagModeTorque)
      {
        status |= (uint16_t)kMotorStatusTorqueMode;
      }

      SeriaLinkStats stats;
      SeriaLinkGetStats(&s_link, &stats);

      BringupMotorTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.vel_ref = SanitizeFloat(vel_ref_out);
      frame.omega = SanitizeFloat(omega_out);
      frame.vel_err = SanitizeFloat(online ? (vel_ref_out - omega_out) : 0.0f);
      frame.angle_rad = SanitizeFloat(online ? snap.angle : 0.0f);
      frame.torque_cmd = SanitizeFloat(torque_cmd);
      frame.torque_fb = SanitizeFloat(online ? snap.torque : 0.0f);
      frame.dm_err_code = (rx_now > 0U) ? (float)snap.error_code : 0.0f;
      frame.tau_ff = SanitizeFloat(
          (s_mode == kDiagModeTorque) ? s_open_torque : s_tau_ff);
      frame.temp_max = SanitizeFloat(temp_max);
      frame.rx_count = rx_now;
      frame.drop_count = stats.tx_drop_count;

      (void)SeriaLinkSendFrame(&s_link, (uint8_t *)&frame,
                               (uint16_t)sizeof(frame));
    }

    osDelay(kControlPeriodMs);
  }
}

void board_init(void)
{
  board_core_init();
  board_gpio_init();
  BRINGUP_BOARD_CAN_INIT();
  BRINGUP_BOARD_UART_INIT();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupMotorTask, NULL, &s_task_attr);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
