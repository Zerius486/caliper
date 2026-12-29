/**
 * @file bringup_axis_demo.c
 * @brief 标准单轴带安全护栏串级闭环 Bring-up Demo（复用 bringup_common 与 alg_gravity_comp）
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_gravity_comp.h"
#include "alg_pid.h"
#include "alg_trajectory.h"
#include "bringup_common.h"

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

typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupAxisStatusBit
  float target_rad;     // CH2: 当前斜坡参考角 (rad)
  float axis_rad;       // CH3: 当前相对零位角 (rad)
  float axis_deg;       // CH4: 当前相对零位角 (deg)
  float omega;          // CH5: 电机轴角速度 (rad/s)
  float torque_cmd;     // CH6: 下发力矩指令 (N·m)
  float torque_fb;      // CH7: 反馈力矩 (N·m)
  float pos_err_deg;    // CH8: 位置误差 (deg)
  float dm_err_code;    // CH9: DM 原始 error_code (0..15)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  float grav_ff;        // CH11: 重力+弹性前馈 (N·m)
  uint32_t rx_count;    // CH12: 累计接收帧数
  uint32_t drop_count;  // CH13: UART 发送丢帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupAxisTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupAxisTelemetryFrame) == 58U,
               "BringupAxisTelemetryFrame must be 58 bytes");

static const BringupAppSpec kAxisSpec = {
    .task_name = "BringupAxis",
    .period_ms = kControlPeriodMs,
    .motor_direction = BRINGUP_MOTOR_DIR,
};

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

const BringupAppSpec *BringupGetSpec(void)
{
  return &kAxisSpec;
}

void BringupOnInit(BringupContext *ctx)
{
  (void)ctx;
  const float dt = (float)kControlPeriodMs * 0.001f;

  PidConfig pos_cfg;
  PidConfigInit(&pos_cfg);
  pos_cfg.kp = 6.0f;
  pos_cfg.ki = 0.0f;
  pos_cfg.kd = 0.0f;
  pos_cfg.sampling_time = dt;
  pos_cfg.output_max = 4.0f;
  pos_cfg.integral_max = 1.0f;
  pos_cfg.derivative_on_feedback = true;
  (void)PidInit(&s_pos_pid, &pos_cfg);

  PidConfig vel_cfg;
  PidConfigInit(&vel_cfg);
  vel_cfg.kp = 0.40f;
  vel_cfg.ki = 2.0f;
  vel_cfg.kd = 0.0f;
  vel_cfg.sampling_time = dt;
  vel_cfg.output_max = s_torque_max;
  vel_cfg.integral_max = s_torque_max;
  vel_cfg.derivative_on_feedback = true;
  (void)PidInit(&s_vel_pid, &vel_cfg);

  MotionRampReset(&s_ramp, 0.0f);
  GravityCompConfigInit(&s_grav_cfg);
  s_grav_cfg.output_limit = s_torque_max;
}

static bool AxisPreEnableSafe(bool online, bool dm_fault, float axis_rel, float omega,
                              float temp_max)
{
  return !s_estop && !s_safety_tripped && online && !dm_fault && isfinite(axis_rel) &&
         isfinite(omega) && (temp_max < kAxisMaxSafeTempC) &&
         (axis_rel >= (BRINGUP_AXIS_MIN_RAD - kAxisTripMarginRad)) &&
         (axis_rel <= (BRINGUP_AXIS_MAX_RAD + kAxisTripMarginRad)) &&
         (fabsf(omega) <= kAxisMaxSafeOmega);
}

static void ApplyCommand(const SeriaRxCommand *cmd, bool can_enable, float axis_rel)
{
  if (cmd->cmd == (uint8_t)kSeriaCmdSetParam)
  {
    switch ((BringupAxisParamId)cmd->param_id)
    {
    case kAxisParamTargetRad:
      if (BringupInRange(cmd->value, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD))
      {
        s_target_rad = cmd->value;
      }
      break;
    case kAxisParamPosKp:
      if (BringupInRange(cmd->value, 0.0f, 25.0f))
      {
        (void)PidSetGains(&s_pos_pid, cmd->value, s_pos_pid.ki, s_pos_pid.kd);
      }
      break;
    case kAxisParamVelKp:
      if (BringupInRange(cmd->value, 0.0f, 3.0f))
      {
        (void)PidSetGains(&s_vel_pid, cmd->value, s_vel_pid.ki, s_vel_pid.kd);
      }
      break;
    case kAxisParamVelKi:
      if (BringupInRange(cmd->value, 0.0f, 12.0f))
      {
        (void)PidSetGains(&s_vel_pid, s_vel_pid.kp, cmd->value, s_vel_pid.kd);
      }
      break;
    case kAxisParamKgGravity:
      if (BringupInRange(cmd->value, 0.0f, 3.5f))
      {
        s_grav_cfg.kg_gravity = cmd->value;
      }
      break;
    case kAxisParamComPhaseRad:
      if (BringupInRange(cmd->value, -ALG_PI_F, ALG_PI_F))
      {
        s_grav_cfg.com_phase_rad = cmd->value;
      }
      break;
    case kAxisParamTorqueMax:
      if (BringupInRange(cmd->value, 0.5f, 6.0f))
      {
        s_torque_max = cmd->value;
        (void)PidSetLimits(&s_vel_pid, cmd->value, cmd->value);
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
      if (can_enable)
      {
        s_target_rad = 0.0f;
        s_enable_req = true;
      }
      break;
    case kAxisActionEnableHold:
      if (can_enable)
      {
        s_target_rad = MathClamp(axis_rel, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD);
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

void BringupOnStep(BringupContext *ctx, uint32_t now_ms)
{
  const float dt = (float)kControlPeriodMs * 0.001f;

  MotorFeedback fb = {0};
  (void)DmMotorGetFeedback(&ctx->motor, &fb);
  bool online = PeripheralIsOnline(&ctx->motor.guard) && fb.angle_initialized && (fb.rx_count > 0U);
  float axis_rel = online ? ((float)fb.continuous_angle_rad - BRINGUP_AXIS_ZERO_ANGLE) : 0.0f;
  float temp_max = (fb.rx_count > 0U) ? fmaxf(fb.temperature_mos_c, fb.temperature_c) : 0.0f;
  bool dm_fault = (fb.guard_state == kPeripheralStateFault) ||
                  ((fb.rx_count > 0U) && DmMotorErrorIsFault((uint8_t)fb.error_code));

  bool can_enable = AxisPreEnableSafe(online, dm_fault, axis_rel, fb.omega_rad_s, temp_max);
  SeriaRxCommand cmd;
  while (SeriaLinkPollCommand(&ctx->link, &cmd))
  {
    ApplyCommand(&cmd, can_enable, axis_rel);
    can_enable = AxisPreEnableSafe(online, dm_fault, axis_rel, fb.omega_rad_s, temp_max);
  }

  if (s_enable_req &&
      (!online || dm_fault || !isfinite(axis_rel) || !isfinite(fb.omega_rad_s) ||
       temp_max >= kAxisMaxSafeTempC || axis_rel < (BRINGUP_AXIS_MIN_RAD - kAxisTripMarginRad) ||
       axis_rel > (BRINGUP_AXIS_MAX_RAD + kAxisTripMarginRad) ||
       fabsf(fb.omega_rad_s) > kAxisMaxSafeOmega))
  {
    s_safety_tripped = true;
    s_enable_req = false;
    PidReset(&s_pos_pid);
    PidReset(&s_vel_pid);
    s_was_closed_loop = false;
  }

  bool active = s_enable_req && !s_estop && !s_safety_tripped && online && !dm_fault;
  bool clear_req = s_clear_err_req;
  s_clear_err_req = false;
  DmMotorService(&ctx->motor, active, clear_req, now_ms);

  float torque_cmd = 0.0f;
  float grav_ff = 0.0f;
  bool torque_sat = false;
  bool ramping = false;

  if (active && PeripheralIsEnabled(&ctx->motor.guard))
  {
    if (!s_was_closed_loop)
    {
      MotionRampReset(&s_ramp, MathClamp(axis_rel, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD));
      PidReset(&s_pos_pid);
      PidReset(&s_vel_pid);
      s_was_closed_loop = true;
    }

    float clamped_target = MathClamp(s_target_rad, BRINGUP_AXIS_MIN_RAD, BRINGUP_AXIS_MAX_RAD);
    float pos_ref =
        MotionRampUpdate(&s_ramp, clamped_target, kAxisRampRateRadS, kAxisRampRateRadS, dt);
    ramping = (fabsf(pos_ref - clamped_target) > 5.0e-3f);

    float vel_target = PidCalculate(&s_pos_pid, pos_ref, axis_rel);
    float vel_out = PidCalculate(&s_vel_pid, vel_target, fb.omega_rad_s);
    s_grav_cfg.output_limit = s_torque_max;
    GravityCompOutput comp = GravityCompCalculate(&s_grav_cfg, axis_rel);
    grav_ff = comp.total_torque;

    float raw_tau = vel_out + grav_ff;
    torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
    torque_sat = s_vel_pid.is_saturated || (torque_cmd != raw_tau);
    if (torque_cmd != raw_tau)
    {
      PidTrackOutput(&s_vel_pid, torque_cmd - raw_tau);
    }

    (void)DmMotorSendMit(&ctx->motor, 0.0f, 0.0f, 0.0f, 0.0f, torque_cmd);
  }
  else
  {
    s_was_closed_loop = false;
    PidReset(&s_pos_pid);
    PidReset(&s_vel_pid);
  }

  if (!s_has_telemetry_tx || (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
  {
    s_last_telemetry_ms = now_ms;
    s_has_telemetry_tx = true;

    float pos_ref_out = s_was_closed_loop ? s_ramp.value : s_target_rad;
    float err_deg = online ? RadianToDegree(pos_ref_out - axis_rel) : 0.0f;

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

    SeriaLinkStats stats = {0};
    SeriaLinkGetStats(&ctx->link, &stats);

    BringupAxisTelemetryFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.t_ms = now_ms;
    frame.status_bits = status;
    frame.target_rad = BringupSanitizeFloat(pos_ref_out);
    frame.axis_rad = BringupSanitizeFloat(axis_rel);
    frame.axis_deg = BringupSanitizeFloat(RadianToDegree(axis_rel));
    frame.omega = BringupSanitizeFloat(online ? fb.omega_rad_s : 0.0f);
    frame.torque_cmd = BringupSanitizeFloat(torque_cmd);
    frame.torque_fb = BringupSanitizeFloat(online ? fb.torque_nm : 0.0f);
    frame.pos_err_deg = BringupSanitizeFloat(err_deg);
    frame.dm_err_code = (fb.rx_count > 0U) ? (float)fb.error_code : 0.0f;
    frame.temp_max = BringupSanitizeFloat(temp_max);
    frame.grav_ff = BringupSanitizeFloat(grav_ff);
    frame.rx_count = fb.rx_count;
    frame.drop_count = stats.tx_drop_count;

    (void)SeriaLinkSendFrame(&ctx->link, (uint8_t *)&frame, (uint16_t)sizeof(frame));
  }
}
