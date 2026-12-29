/**
 * @file bringup_motor_demo.c
 * @brief 标准单 DM 电机匀速闭环 / 纯力矩开环诊断 Bring-up Demo（基于 bringup_common）
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_pid.h"
#include "alg_trajectory.h"
#include "bringup_common.h"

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
  kDiagModeVelocity = 0U,
  kDiagModeTorque = 1U,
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

typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupMotorStatusBit
  float vel_ref;        // CH2: 目标角速度 (rad/s)
  float omega;          // CH3: 反馈角速度 (rad/s)
  float vel_err;        // CH4: 速度误差 (rad/s)
  float angle_rad;      // CH5: 连续反馈角度 (rad)
  float torque_cmd;     // CH6: 下发力矩指令 (N·m)
  float torque_fb;      // CH7: 电机反馈力矩 (N·m)
  float dm_err_code;    // CH8: DM 原始 error_code (0..15)
  float tau_ff;         // CH9: 前馈/开环诊断力矩 (N·m)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH11: 累计接收帧数
  uint32_t drop_count;  // CH12: UART 发送丢帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupMotorTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupMotorTelemetryFrame) == 54U,
               "BringupMotorTelemetryFrame must be 54 bytes");

static const BringupAppSpec kMotorSpec = {
    .task_name = "BringupMotor",
    .period_ms = kControlPeriodMs,
    .motor_direction = BRINGUP_MOTOR_DIR,
};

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

const BringupAppSpec *BringupGetSpec(void)
{
  return &kMotorSpec;
}

void BringupOnInit(BringupContext *ctx)
{
  (void)ctx;
  const float dt = (float)kControlPeriodMs * 0.001f;
  PidConfig vel_cfg;
  PidConfigInit(&vel_cfg);
  vel_cfg.kp = 0.20f;
  vel_cfg.ki = 1.50f;
  vel_cfg.kd = 0.0f;
  vel_cfg.sampling_time = dt;
  vel_cfg.output_max = s_torque_max;
  vel_cfg.integral_max = s_torque_max;
  vel_cfg.derivative_on_feedback = true;
  (void)PidInit(&s_vel_pid, &vel_cfg);
  MotionRampReset(&s_vel_ramp, 0.0f);
}

static bool MotorPreEnableSafe(bool online, bool dm_fault, float temp_max, float omega)
{
  return !s_estop && !s_safety_tripped && online && !dm_fault && isfinite(omega) &&
         (temp_max < kMaxSafeTempC) && (fabsf(omega) <= kMaxSafeOmega);
}

static void ApplyCommand(const SeriaRxCommand *cmd, bool can_enable)
{
  if (cmd->cmd == (uint8_t)kSeriaCmdSetParam)
  {
    switch ((BringupMotorParamId)cmd->param_id)
    {
    case kMotorParamTargetVel:
      if (BringupInRange(cmd->value, kTargetVelMin, kTargetVelMax))
      {
        s_target_vel = cmd->value;
      }
      break;
    case kMotorParamVelKp:
      if (BringupInRange(cmd->value, 0.0f, 2.0f))
      {
        (void)PidSetGains(&s_vel_pid, cmd->value, s_vel_pid.ki, s_vel_pid.kd);
      }
      break;
    case kMotorParamVelKi:
      if (BringupInRange(cmd->value, 0.0f, 15.0f))
      {
        (void)PidSetGains(&s_vel_pid, s_vel_pid.kp, cmd->value, s_vel_pid.kd);
      }
      break;
    case kMotorParamTauFf:
      if (BringupInRange(cmd->value, -3.0f, 3.0f))
      {
        s_tau_ff = cmd->value;
      }
      break;
    case kMotorParamTorqueMax:
      if (BringupInRange(cmd->value, kTorqueMaxMin, kTorqueMaxMax))
      {
        s_torque_max = cmd->value;
        (void)PidSetLimits(&s_vel_pid, cmd->value, cmd->value);
      }
      break;
    case kMotorParamOpenTorque:
      if (BringupInRange(cmd->value, -kTorqueMaxMax, kTorqueMaxMax))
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
      if (can_enable)
      {
        s_mode = kDiagModeVelocity;
        s_target_vel = 2.0f;
        s_enable_req = true;
      }
      break;
    case kMotorActionEnableNeg:
      if (can_enable)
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
      if (can_enable)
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

void BringupOnStep(BringupContext *ctx, uint32_t now_ms)
{
  const float dt = (float)kControlPeriodMs * 0.001f;

  MotorFeedback fb = {0};
  (void)DmMotorGetFeedback(&ctx->motor, &fb);
  bool online = PeripheralIsOnline(&ctx->motor.guard) && fb.angle_initialized && (fb.rx_count > 0U);
  float temp_max = (fb.rx_count > 0U) ? fmaxf(fb.temperature_mos_c, fb.temperature_c) : 0.0f;
  bool dm_fault = (fb.guard_state == kPeripheralStateFault) ||
                  ((fb.rx_count > 0U) && DmMotorErrorIsFault((uint8_t)fb.error_code));

  bool can_enable = MotorPreEnableSafe(online, dm_fault, temp_max, fb.omega_rad_s);
  SeriaRxCommand cmd;
  while (SeriaLinkPollCommand(&ctx->link, &cmd))
  {
    ApplyCommand(&cmd, can_enable);
    can_enable = MotorPreEnableSafe(online, dm_fault, temp_max, fb.omega_rad_s);
  }

  if (s_enable_req && (!online || dm_fault || !isfinite(fb.omega_rad_s) ||
                       temp_max >= kMaxSafeTempC || fabsf(fb.omega_rad_s) > kMaxSafeOmega))
  {
    s_safety_tripped = true;
    s_enable_req = false;
    PidReset(&s_vel_pid);
    s_was_closed_loop = false;
  }

  bool active = s_enable_req && !s_estop && !s_safety_tripped && online && !dm_fault;
  bool clear_req = s_clear_err_req;
  s_clear_err_req = false;
  DmMotorService(&ctx->motor, active, clear_req, now_ms);

  float torque_cmd = 0.0f;
  bool torque_sat = false;
  if (active && PeripheralIsEnabled(&ctx->motor.guard))
  {
    if (!s_was_closed_loop)
    {
      MotionRampReset(&s_vel_ramp, MathClamp(fb.omega_rad_s, kTargetVelMin, kTargetVelMax));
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
      float clamped_target = MathClamp(s_target_vel, kTargetVelMin, kTargetVelMax);
      float vel_ref =
          MotionRampUpdate(&s_vel_ramp, clamped_target, kVelRampRateRadS2, kVelRampRateRadS2, dt);
      float vel_out = PidCalculate(&s_vel_pid, vel_ref, fb.omega_rad_s);
      float raw_tau = vel_out + s_tau_ff;
      torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
      torque_sat = s_vel_pid.is_saturated || (torque_cmd != raw_tau);
      if (torque_cmd != raw_tau)
      {
        PidTrackOutput(&s_vel_pid, torque_cmd - raw_tau);
      }
    }

    (void)DmMotorSendMit(&ctx->motor, 0.0f, 0.0f, 0.0f, 0.0f, torque_cmd);
  }
  else
  {
    s_was_closed_loop = false;
    PidReset(&s_vel_pid);
  }

  if (!s_has_telemetry_tx || (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
  {
    s_last_telemetry_ms = now_ms;
    s_has_telemetry_tx = true;

    float vel_ref_out =
        (s_mode == kDiagModeTorque) ? 0.0f : (s_was_closed_loop ? s_vel_ramp.value : s_target_vel);
    float omega_out = online ? fb.omega_rad_s : 0.0f;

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

    SeriaLinkStats stats = {0};
    SeriaLinkGetStats(&ctx->link, &stats);

    BringupMotorTelemetryFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.t_ms = now_ms;
    frame.status_bits = status;
    frame.vel_ref = BringupSanitizeFloat(vel_ref_out);
    frame.omega = BringupSanitizeFloat(omega_out);
    frame.vel_err = BringupSanitizeFloat(online ? (vel_ref_out - omega_out) : 0.0f);
    frame.angle_rad = BringupSanitizeFloat(online ? (float)fb.continuous_angle_rad : 0.0f);
    frame.torque_cmd = BringupSanitizeFloat(torque_cmd);
    frame.torque_fb = BringupSanitizeFloat(online ? fb.torque_nm : 0.0f);
    frame.dm_err_code = (fb.rx_count > 0U) ? (float)fb.error_code : 0.0f;
    frame.tau_ff = BringupSanitizeFloat((s_mode == kDiagModeTorque) ? s_open_torque : s_tau_ff);
    frame.temp_max = BringupSanitizeFloat(temp_max);
    frame.rx_count = fb.rx_count;
    frame.drop_count = stats.tx_drop_count;

    (void)SeriaLinkSendFrame(&ctx->link, (uint8_t *)&frame, (uint16_t)sizeof(frame));
  }
}
