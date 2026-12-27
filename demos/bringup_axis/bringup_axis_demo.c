/**
 * @file bringup_axis_demo.c
 * @brief 标准单轴带安全护栏串级闭环 Bring-up Demo（复用 app_seria_link 与 alg_gravity_comp）
 * @note
 * - 上电默认安全失能（0xFD），内置软限位、超限/超速/过温/故障/断线自动退失能锁存。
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
#include "alg_gravity_comp.h"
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
#define BRINGUP_MOTOR_DIR -1
#endif
#ifndef BRINGUP_AXIS_ZERO_ANGLE
#define BRINGUP_AXIS_ZERO_ANGLE 0.0f
#endif
#ifndef BRINGUP_AXIS_MIN_RAD
#define BRINGUP_AXIS_MIN_RAD -0.50f
#endif
#ifndef BRINGUP_AXIS_MAX_RAD
#define BRINGUP_AXIS_MAX_RAD 0.50f
#endif

static const float kRadToDeg = 57.2957795130823208768f;
static const float kAxisTripMarginRad = 0.12f;
static const float kAxisRampRateRadS = 0.50f;
static const float kAxisMaxSafeOmega = 8.0f;
static const float kAxisMaxSafeTempC = 75.0f;

enum
{
  kControlPeriodMs = 1U,
  kTelemetryPeriodMs = 5U,
};

typedef enum
{
  kAxisStatusOnline = (1U << 0),
  kAxisStatusEnabled = (1U << 1),
  kAxisStatusEstop = (1U << 2),
  kAxisStatusTrip = (1U << 3),
  kAxisStatusDmFault = (1U << 4),
  kAxisStatusAtTarget = (1U << 5),
  kAxisStatusTorqSat = (1U << 6),
  kAxisStatusRamping = (1U << 7),
} BringupAxisStatusBit;

typedef enum
{
  kAxisParamTargetRad = 0x01U,
  kAxisParamPosKp = 0x02U,
  kAxisParamVelKp = 0x03U,
  kAxisParamVelKi = 0x04U,
  kAxisParamKgGravity = 0x05U,
  kAxisParamComPhaseRad = 0x06U,
  kAxisParamTorqueMax = 0x07U,
} BringupAxisParamId;

typedef enum
{
  kAxisActionEstop = 0x01U,
  kAxisActionClearFault = 0x02U,
  kAxisActionEnableZero = 0x03U,
  kAxisActionEnableHold = 0x04U,
  kAxisActionDisable = 0x05U,
} BringupAxisActionId;

#pragma pack(push, 1)

// 54 B 上行帧：必带 dm_err_code 与 TRQ_SAT 状态位
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupAxisStatusBit
  float target_rad;     // CH2: 当前斜坡参考角 (rad)
  float axis_rad;       // CH3: 当前相对零位角 (rad)
  float axis_deg;       // CH4: 当前相对零位角 (deg)
  float omega;          // CH5: 电机轴角速度 (rad/s)
  float torque_cmd;     // CH6: 下发力矩指令 (Nm)
  float torque_fb;      // CH7: 反馈力矩 (Nm)
  float pos_err_deg;    // CH8: 位置误差 (deg)
  float dm_err_code;    // CH9: DM 原始 error_code (0..15)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  float grav_ff;        // CH11: 重力+弹性前馈 (Nm)
  uint32_t rx_count;    // CH12: 累计接收帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupAxisTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupAxisTelemetryFrame) == 54U,
               "BringupAxisTelemetryFrame must be 54 bytes");

static DmMotor s_motor;
static DmMotorServiceTracker s_tracker;
static DmMotorServiceConfig s_svc_cfg;
static SeriaLink s_link;
static volatile uint32_t s_rx_count = 0U;

static PidObject s_pos_pid;
static PidObject s_vel_pid;
static MotionRamp s_ramp;
static GravityCompConfig s_grav_cfg;

static bool s_enable_req = false;
static bool s_estop = false;
static bool s_safety_tripped = false;
static bool s_clear_err_req = false;
static bool s_was_closed_loop = false;
static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static float s_target_rad = 0.0f;
static float s_torque_max = 3.0f;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupAxis",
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

static void AxisCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != BRINGUP_MOTOR_RX_ID || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_motor, rx_buffer);
  s_rx_count++;
}

static void AxisUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ApplyCommand(const SeriaRxCommand *cmd, bool online, float axis_rel)
{
  if (cmd->cmd == (uint8_t)kSeriaCmdSetParam)
  {
    switch ((BringupAxisParamId)cmd->param_id)
    {
    case kAxisParamTargetRad:
      if (InRange(cmd->value, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD))
      {
        s_target_rad = cmd->value;
      }
      break;
    case kAxisParamPosKp:
      if (InRange(cmd->value, 0.0f, 25.0f))
      {
        (void)PidSetGains(&s_pos_pid, cmd->value, s_pos_pid.ki, s_pos_pid.kd);
      }
      break;
    case kAxisParamVelKp:
      if (InRange(cmd->value, 0.0f, 3.0f))
      {
        (void)PidSetGains(&s_vel_pid, cmd->value, s_vel_pid.ki, s_vel_pid.kd);
      }
      break;
    case kAxisParamVelKi:
      if (InRange(cmd->value, 0.0f, 12.0f))
      {
        (void)PidSetGains(&s_vel_pid, s_vel_pid.kp, cmd->value, s_vel_pid.kd);
      }
      break;
    case kAxisParamKgGravity:
      if (InRange(cmd->value, 0.0f, 3.5f))
      {
        s_grav_cfg.kg_gravity = cmd->value;
      }
      break;
    case kAxisParamComPhaseRad:
      if (InRange(cmd->value, -3.1415926f, 3.1415926f))
      {
        s_grav_cfg.com_phase_rad = cmd->value;
      }
      break;
    case kAxisParamTorqueMax:
      if (InRange(cmd->value, 0.5f, 6.0f))
      {
        s_torque_max = cmd->value;
        s_vel_pid.output_max = cmd->value;
        s_vel_pid.integral_max = cmd->value;
      }
      break;
    default:
      break;
    }
    return;
  }

  if (cmd->cmd == (uint8_t)kSeriaCmdAction)
  {
    switch ((BringupAxisActionId)cmd->param_id)
    {
    case kAxisActionEstop:
      s_estop = true;
      s_enable_req = false;
      PidReset(&s_pos_pid);
      PidReset(&s_vel_pid);
      s_was_closed_loop = false;
      break;
    case kAxisActionClearFault:
      s_estop = false;
      s_safety_tripped = false;
      s_clear_err_req = true;
      break;
    case kAxisActionEnableZero:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_target_rad = 0.0f;
        s_enable_req = true;
      }
      break;
    case kAxisActionEnableHold:
      if (!s_estop && !s_safety_tripped && online && isfinite(axis_rel))
      {
        s_target_rad =
            MathClamp(axis_rel, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD);
        s_enable_req = true;
      }
      break;
    case kAxisActionDisable:
      s_enable_req = false;
      PidReset(&s_pos_pid);
      PidReset(&s_vel_pid);
      s_was_closed_loop = false;
      break;
    default:
      break;
    }
  }
}

static void BringupAxisTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;

  PidConfig pos_cfg = {
      .kp = 6.0f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 4.0f,
      .integral_max = 1.0f,
  };
  PidConfig vel_cfg = {
      .kp = 0.40f,
      .ki = 2.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = s_torque_max,
      .integral_max = s_torque_max,
  };
  PidInit(&s_pos_pid, &pos_cfg);
  PidInit(&s_vel_pid, &vel_cfg);
  s_ramp.value = 0.0f;

  GravityCompConfigInit(&s_grav_cfg);
  s_grav_cfg.output_limit = s_torque_max;

  DmMotorServiceConfigInit(&s_svc_cfg);
  DmMotorServiceReset(&s_tracker);
  PeripheralManagerInit();
  DmMotorInit(&s_motor, BRINGUP_MOTOR_TYPE, kDmMotorModeMit,
              BRINGUP_MOTOR_TX_ID, BRINGUP_MOTOR_RX_ID);
  DmMotorSetDirection(&s_motor, BRINGUP_MOTOR_DIR);
  (void)PeripheralManagerRegister(&s_motor.guard, false);

  FdcanInit(&BRINGUP_CAN_HANDLE, AxisCanRxCallback);
  (void)SeriaLinkInit(&s_link, &BRINGUP_UART_HANDLE, BRINGUP_BAUDRATE,
                      AxisUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    uint32_t rx_now = s_rx_count;
    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_motor, &snap);
    bool online = PeripheralIsOnline(&s_motor.guard) &&
                  snap.angle_initialized && (rx_now > 0U);
    float axis_rel = online ? (snap.angle - BRINGUP_AXIS_ZERO_ANGLE) : 0.0f;
    float temp_max =
        (rx_now > 0U) ? fmaxf(snap.temperature_mos, snap.temperature_rotor)
                      : 0.0f;
    bool dm_fault = (snap.guard_state == kPeripheralStateFault) ||
                    (rx_now > 0U && DmMotorErrorIsFault(snap.error_code));

    SeriaRxCommand cmd;
    while (SeriaLinkPollCommand(&s_link, &cmd))
    {
      ApplyCommand(&cmd, online, axis_rel);
    }

    if (s_enable_req)
    {
      if (!online || dm_fault || !isfinite(axis_rel) || !isfinite(snap.omega) ||
          temp_max >= kAxisMaxSafeTempC ||
          axis_rel < (BRINGUP_AXIS_MIN_RAD - kAxisTripMarginRad) ||
          axis_rel > (BRINGUP_AXIS_MAX_RAD + kAxisTripMarginRad) ||
          fabsf(snap.omega) > kAxisMaxSafeOmega)
      {
        s_safety_tripped = true;
        s_enable_req = false;
        PidReset(&s_pos_pid);
        PidReset(&s_vel_pid);
        s_was_closed_loop = false;
      }
    }

    bool active = s_enable_req && !s_estop && !s_safety_tripped && online &&
                  !dm_fault;
    float torque_cmd = 0.0f;
    float grav_ff = 0.0f;
    bool torque_sat = false;
    bool ramping = false;

    if (active && snap.guard_state == kPeripheralStateEnabled)
    {
      if (!s_was_closed_loop)
      {
        s_ramp.value =
            MathClamp(axis_rel, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD);
        PidReset(&s_pos_pid);
        PidReset(&s_vel_pid);
        s_was_closed_loop = true;
      }

      float clamped_target =
          MathClamp(s_target_rad, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD);
      float pos_ref = MotionRampUpdate(&s_ramp, clamped_target,
                                       kAxisRampRateRadS, kAxisRampRateRadS,
                                       kDt);
      ramping = (fabsf(pos_ref - clamped_target) > 5.0e-3f);

      float vel_target = PidCalculate(&s_pos_pid, pos_ref, axis_rel);
      float vel_out = PidCalculate(&s_vel_pid, vel_target, snap.omega);
      s_grav_cfg.output_limit = s_torque_max;
      GravityCompOutput comp = GravityCompCalculate(&s_grav_cfg, axis_rel);
      grav_ff = comp.total_torque;

      float raw_tau = vel_out + grav_ff;
      torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
      torque_sat = s_vel_pid.is_saturated || (torque_cmd != raw_tau);
      if (torque_cmd != raw_tau && s_vel_pid.is_antiwindup_enabled &&
          s_vel_pid.inv_dt > 0.0f)
      {
        PidTrackOutput(&s_vel_pid, torque_cmd - raw_tau, s_vel_pid.inv_dt);
      }
    }
    else
    {
      s_was_closed_loop = false;
      PidReset(&s_pos_pid);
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

      float pos_ref_out = s_was_closed_loop ? s_ramp.value : s_target_rad;
      float err_deg = online ? ((pos_ref_out - axis_rel) * kRadToDeg) : 0.0f;

      uint16_t status = 0U;
      if (online)
      {
        status |= (uint16_t)kAxisStatusOnline;
      }
      if (s_was_closed_loop)
      {
        status |= (uint16_t)kAxisStatusEnabled;
      }
      if (s_estop)
      {
        status |= (uint16_t)kAxisStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kAxisStatusTrip;
      }
      if (dm_fault)
      {
        status |= (uint16_t)kAxisStatusDmFault;
      }
      if (s_was_closed_loop && fabsf(pos_ref_out - axis_rel) <= 0.035f)
      {
        status |= (uint16_t)kAxisStatusAtTarget;
      }
      if (torque_sat)
      {
        status |= (uint16_t)kAxisStatusTorqSat;
      }
      if (ramping)
      {
        status |= (uint16_t)kAxisStatusRamping;
      }

      BringupAxisTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.target_rad = SanitizeFloat(pos_ref_out);
      frame.axis_rad = SanitizeFloat(axis_rel);
      frame.axis_deg = SanitizeFloat(axis_rel * kRadToDeg);
      frame.omega = SanitizeFloat(online ? snap.omega : 0.0f);
      frame.torque_cmd = SanitizeFloat(torque_cmd);
      frame.torque_fb = SanitizeFloat(online ? snap.torque : 0.0f);
      frame.pos_err_deg = SanitizeFloat(err_deg);
      frame.dm_err_code = (rx_now > 0U) ? (float)snap.error_code : 0.0f;
      frame.temp_max = SanitizeFloat(temp_max);
      frame.grav_ff = SanitizeFloat(grav_ff);
      frame.rx_count = rx_now;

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
  (void)osThreadNew(BringupAxisTask, NULL, &s_task_attr);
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
