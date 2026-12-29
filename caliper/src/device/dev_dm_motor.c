#include "dev_dm_motor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bsp_time.h"

enum
{
  kDmCanMaxStdId = 0x7FFU,
  kDmServiceProbePeriodMs = 20U,
  kDmServiceDisablePeriodMs = 20U,
  kDmServiceEnableRetryMs = 50U,
  kDmServiceClearRetryMs = 100U,
};

static const float kDmKpMin = 0.0f;
static const float kDmKpMax = 500.0f;
static const float kDmKdMin = 0.0f;
static const float kDmKdMax = 5.0f;
static const float kDmCurrentUnitsMax = 10000.0f;

static const DmMotorLimits s_dm_default_limits[] = {
    [kDmMotorTypeNone] = {0.0f, 0.0f, 0.0f},      [kDmMotorTypeJ4310] = {12.5f, 30.0f, 10.0f},
    [kDmMotorTypeJ4340] = {12.5f, 8.0f, 28.0f},   [kDmMotorTypeJ6248P] = {12.5f, 20.0f, 120.0f},
    [kDmMotorTypeJ8009P] = {12.5f, 45.0f, 54.0f}, [kDmMotorTypeJ10010L] = {12.5f, 25.0f, 200.0f},
};

static bool DmLimitsValid(const DmMotorLimits *limits)
{
  return limits != NULL && isfinite(limits->position_max) && limits->position_max > 0.0f &&
         isfinite(limits->velocity_max) && limits->velocity_max > 0.0f &&
         isfinite(limits->torque_max) && limits->torque_max > 0.0f;
}

static bool DmModeValid(DmMotorMode mode)
{
  return mode == kDmMotorModeMit || mode == kDmMotorModePositionVelocity ||
         mode == kDmMotorModeVelocity || mode == kDmMotorModeForcePosition;
}

static float DmClampFloat(float value, float min_val, float max_val)
{
  if (!isfinite(value))
  {
    return 0.0f;
  }
  if (value < min_val)
  {
    return min_val;
  }
  if (value > max_val)
  {
    return max_val;
  }
  return value;
}

static uint16_t DmFloatToUint(float value, float x_min, float x_max, uint8_t bits)
{
  float clamped = DmClampFloat(value, x_min, x_max);
  float span = x_max - x_min;
  if (!(span > 0.0f))
  {
    return 0U;
  }
  uint32_t max_int = (1UL << bits) - 1UL;
  float scaled = ((clamped - x_min) * (float)max_int) / span;
  int32_t rounded = (int32_t)(scaled + 0.5f);
  if (rounded < 0)
  {
    rounded = 0;
  }
  if ((uint32_t)rounded > max_int)
  {
    rounded = (int32_t)max_int;
  }
  return (uint16_t)rounded;
}

static float DmUintToFloat(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
  uint32_t max_int = (1UL << bits) - 1UL;
  return ((float)x_int) * (x_max - x_min) / (float)max_int + x_min;
}

static void DmResetUnwrapLocked(DmMotor *motor)
{
  motor->angle_initialized = false;
  motor->wraps = 0;
  motor->prev_raw_angle_rad = 0.0f;
  motor->continuous_angle_rad = 0.0;
}

static void DmGuardDisableHook(void *device_ptr)
{
  DmMotor *motor = (DmMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  motor->driver_enabled = false;
  motor->has_cmd_tx = false;
}

static void DmGuardOfflineHook(void *device_ptr)
{
  DmMotor *motor = (DmMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  motor->driver_enabled = false;
  motor->has_cmd_tx = false;
  DmResetUnwrapLocked(motor);
}

static void DmGuardResyncHook(void *device_ptr)
{
  DmMotor *motor = (DmMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  DmResetUnwrapLocked(motor);
}

static const PeripheralOps s_dm_peripheral_ops = {
    .on_disable = DmGuardDisableHook,
    .on_offline = DmGuardOfflineHook,
    .on_resync = DmGuardResyncHook,
    .on_reconnect_probe = NULL,
};

static void DmBusRxTrampoline(uint32_t std_id, const uint8_t *data, uint8_t dlc, void *ctx)
{
  (void)std_id;
  DmMotor *motor = (DmMotor *)ctx;
  if (motor == NULL || data == NULL || dlc < 8U)
  {
    return;
  }
  // 达妙协议字节 0 低 4 位为电机 ID 低 4 位，支持多个电机共享同一 Master ID
  if ((data[0] & 0x0FU) != (uint8_t)(motor->tx_id & 0x0FU))
  {
    return;
  }
  DmMotorProcessFrame(motor, data, BspGetTickMs());
}

bool DmMotorErrorIsFault(uint8_t error_code)
{
  return error_code > (uint8_t)kDmMotorErrorEnabled;
}

bool DmMotorGetDefaultLimits(DmMotorType type, DmMotorLimits *out)
{
  if (out == NULL || type == kDmMotorTypeNone ||
      (size_t)type >= (sizeof(s_dm_default_limits) / sizeof(s_dm_default_limits[0])))
  {
    return false;
  }
  *out = s_dm_default_limits[type];
  return true;
}

bool DmMotorInit(DmMotor *motor, const DmMotorConfig *cfg)
{
  if (motor == NULL || cfg == NULL || !DmModeValid(cfg->mode))
  {
    return false;
  }

  DmMotorLimits limits = {0};
  if (cfg->limits != NULL)
  {
    if (!DmLimitsValid(cfg->limits))
    {
      return false;
    }
    limits = *cfg->limits;
  }
  else if (!DmMotorGetDefaultLimits(cfg->type, &limits))
  {
    return false;
  }

  uint32_t full_tx_id = cfg->tx_id + (uint32_t)cfg->mode;
  if (full_tx_id > (uint32_t)kDmCanMaxStdId || cfg->master_id > (uint32_t)kDmCanMaxStdId)
  {
    return false;
  }

  memset(motor, 0, sizeof(*motor));
  motor->bus = cfg->bus;
  motor->type = cfg->type;
  motor->mode = cfg->mode;
  motor->limits = limits;
  motor->tx_id = cfg->tx_id;
  motor->master_id = cfg->master_id;
  motor->direction = (cfg->direction < 0) ? -1 : 1;

  PeripheralGuardInit(&motor->guard, (cfg->name != NULL) ? cfg->name : "dm_motor",
                      kPeripheralTypeMotorDm, cfg->timeout_ms, motor, &s_dm_peripheral_ops);

  if (motor->bus != NULL)
  {
    if (!BspFdcanRegisterRx(motor->bus, motor->master_id, 0x7FFU, DmBusRxTrampoline, motor))
    {
      return false;
    }
  }
  return true;
}

void DmMotorDeinit(DmMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  if (motor->bus != NULL)
  {
    (void)BspFdcanUnregisterRx(motor->bus, DmBusRxTrampoline, motor);
  }
  (void)PeripheralGuardDisable(&motor->guard);
  (void)PeripheralManagerUnregister(&motor->guard);
}

bool DmMotorSetLimits(DmMotor *motor, const DmMotorLimits *limits)
{
  if (motor == NULL || !DmLimitsValid(limits))
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  bool pos_changed = (motor->limits.position_max != limits->position_max);
  motor->limits = *limits;
  if (pos_changed)
  {
    DmResetUnwrapLocked(motor);
  }
  BspExitCritical(saved);
  return true;
}

void DmMotorResetUnwrap(DmMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  DmResetUnwrapLocked(motor);
  BspExitCritical(saved);
}

uint32_t DmMotorTxId(const DmMotor *motor)
{
  if (motor == NULL)
  {
    return 0U;
  }
  return motor->tx_id + (uint32_t)motor->mode;
}

float DmMotorTorqueToCurrentUnits(const DmMotor *motor, float torque_nm)
{
  if (motor == NULL || !isfinite(torque_nm) || !(motor->limits.torque_max > 0.0f))
  {
    return 0.0f;
  }
  float clamped = DmClampFloat(torque_nm, -motor->limits.torque_max, motor->limits.torque_max);
  return (clamped / motor->limits.torque_max) * kDmCurrentUnitsMax;
}

float DmMotorCurrentUnitsToTorque(const DmMotor *motor, float current_units)
{
  if (motor == NULL || !isfinite(current_units) || !(motor->limits.torque_max > 0.0f))
  {
    return 0.0f;
  }
  float clamped = DmClampFloat(current_units, -kDmCurrentUnitsMax, kDmCurrentUnitsMax);
  return (clamped / kDmCurrentUnitsMax) * motor->limits.torque_max;
}

void DmMotorProcessFrame(DmMotor *motor, const uint8_t rx_data[8], uint32_t now_ms)
{
  if (motor == NULL || rx_data == NULL)
  {
    return;
  }

  uint8_t err = (uint8_t)((rx_data[0] >> 4U) & 0x0FU);
  uint16_t raw_pos = (uint16_t)(((uint16_t)rx_data[1] << 8U) | rx_data[2]);
  uint16_t raw_vel = (uint16_t)(((uint16_t)rx_data[3] << 4U) | (rx_data[4] >> 4U));
  uint16_t raw_trq = (uint16_t)((((uint16_t)rx_data[4] & 0x0FU) << 8U) | rx_data[5]);
  float t_mos = (float)rx_data[6];
  float t_rotor = (float)rx_data[7];

  DmMotorLimits lim = motor->limits;
  float dir = (float)motor->direction;
  float pos_rad = dir * DmUintToFloat(raw_pos, -lim.position_max, lim.position_max, 16U);
  float vel_rad_s = dir * DmUintToFloat(raw_vel, -lim.velocity_max, lim.velocity_max, 12U);
  float trq_nm = dir * DmUintToFloat(raw_trq, -lim.torque_max, lim.torque_max, 12U);

  // 先刷新守护（若刚从 Offline 恢复则先执行 on_resync 清多圈，再以当前帧初始化基准）
  PeripheralGuardFeed(&motor->guard, now_ms);

  BspSeqlockWriteBegin(&motor->seq);
  if (!motor->angle_initialized)
  {
    motor->prev_raw_angle_rad = pos_rad;
    motor->wraps = 0;
    motor->continuous_angle_rad = (double)pos_rad;
    motor->angle_initialized = true;
  }
  else
  {
    float delta = pos_rad - motor->prev_raw_angle_rad;
    if (delta > lim.position_max)
    {
      motor->wraps--;
    }
    else if (delta < -lim.position_max)
    {
      motor->wraps++;
    }
    motor->prev_raw_angle_rad = pos_rad;
    motor->continuous_angle_rad =
        (double)motor->wraps * (2.0 * (double)lim.position_max) + (double)pos_rad;
  }
  motor->raw_angle_rad = pos_rad;
  motor->omega_rad_s = vel_rad_s;
  motor->torque_nm = trq_nm;
  motor->temperature_mos_c = t_mos;
  motor->temperature_rotor_c = t_rotor;
  motor->error_code = err;
  motor->driver_enabled = (err == (uint8_t)kDmMotorErrorEnabled);
  motor->rx_count++;
  BspSeqlockWriteEnd(&motor->seq);

  // 以驱动器真实反馈 ERR 驱动生命周期状态机，杜绝乐观使能与在途旧帧竞态
  if (DmMotorErrorIsFault(err))
  {
    PeripheralGuardTriggerFault(&motor->guard, err);
  }
  else
  {
    if (PeripheralIsFault(&motor->guard))
    {
      (void)PeripheralGuardClearFault(&motor->guard, now_ms);
    }
    if (err == (uint8_t)kDmMotorErrorEnabled)
    {
      if (motor->enable_requested && !PeripheralManagerIsEmergencyStopped())
      {
        (void)PeripheralGuardConfirmEnabled(&motor->guard);
      }
      else if (PeripheralIsEnabled(&motor->guard))
      {
        (void)PeripheralGuardDisable(&motor->guard);
      }
    }
    else if (PeripheralIsEnabled(&motor->guard))
    {
      (void)PeripheralGuardDisable(&motor->guard);
    }
  }
}

bool DmMotorGetFeedback(const DmMotor *motor, MotorFeedback *out)
{
  if (motor == NULL || out == NULL)
  {
    return false;
  }

  uint32_t seq;
  do
  {
    seq = BspSeqlockReadBegin(&motor->seq);
    out->continuous_angle_rad = motor->continuous_angle_rad;
    out->single_turn_angle_rad = motor->raw_angle_rad;
    out->omega_rad_s = motor->omega_rad_s;
    out->torque_nm = motor->torque_nm;
    out->current_a = 0.0f;
    out->temperature_c = motor->temperature_rotor_c;
    out->temperature_mos_c = motor->temperature_mos_c;
    out->error_code = motor->error_code;
    out->rx_count = motor->rx_count;
    out->angle_initialized = motor->angle_initialized;
    out->is_enabled = motor->driver_enabled && PeripheralIsEnabled(&motor->guard);
    out->guard_state = PeripheralGetState(&motor->guard);
  } while (BspSeqlockReadRetry(&motor->seq, seq));

  return true;
}

void DmMotorPackCommand(DmMotorCommand command, uint8_t tx_data[8])
{
  if (tx_data == NULL)
  {
    return;
  }
  memset(tx_data, 0xFF, 7U);
  tx_data[7] = (uint8_t)command;
}

bool DmMotorRequestEnable(DmMotor *motor)
{
  if (motor == NULL || motor->bus == NULL || PeripheralManagerIsEmergencyStopped())
  {
    return false;
  }
  PeripheralState st = PeripheralGetState(&motor->guard);
  if (st != kPeripheralStateDisabled && st != kPeripheralStateEnabled)
  {
    return false;
  }
  motor->enable_requested = true;
  uint8_t tx[8];
  DmMotorPackCommand(kDmMotorCommandEnable, tx);
  return BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
}

bool DmMotorRequestDisable(DmMotor *motor)
{
  if (motor == NULL)
  {
    return false;
  }
  motor->enable_requested = false;
  (void)PeripheralGuardDisable(&motor->guard);
  if (motor->bus == NULL)
  {
    return true;
  }
  uint8_t tx[8];
  DmMotorPackCommand(kDmMotorCommandDisable, tx);
  return BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
}

bool DmMotorRequestClearFault(DmMotor *motor, uint32_t now_ms)
{
  if (motor == NULL || motor->bus == NULL)
  {
    return false;
  }
  uint8_t tx[8];
  DmMotorPackCommand(kDmMotorCommandClearError, tx);
  bool sent = BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
  if (sent)
  {
    (void)PeripheralGuardClearFault(&motor->guard, now_ms);
  }
  return sent;
}

bool DmMotorRequestZeroOffset(DmMotor *motor)
{
  if (motor == NULL || motor->bus == NULL || !PeripheralIsOnline(&motor->guard))
  {
    return false;
  }
  uint8_t tx[8];
  DmMotorPackCommand(kDmMotorCommandZeroOffset, tx);
  bool sent = BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
  if (sent)
  {
    DmMotorResetUnwrap(motor);
  }
  return sent;
}

bool DmMotorSendMit(DmMotor *motor, float pos_rad, float vel_rad_s, float kp, float kd,
                    float torque_nm)
{
  if (motor == NULL || motor->bus == NULL || motor->mode != kDmMotorModeMit)
  {
    return false;
  }

  bool active = PeripheralIsEnabled(&motor->guard) && !PeripheralManagerIsEmergencyStopped() &&
                isfinite(pos_rad) && isfinite(vel_rad_s) && isfinite(kp) && isfinite(kd) &&
                isfinite(torque_nm);

  DmMotorLimits lim = motor->limits;
  float dir = (float)motor->direction;

  float p_cmd = 0.0f;
  float v_cmd = 0.0f;
  float kp_cmd = 0.0f;
  float kd_cmd = 0.0f;
  float t_cmd = 0.0f;

  if (active)
  {
    // 将多圈连续目标角折叠至当前圈对称区间，避免跨 ±PMAX 边界时直接锁死在边界
    double p_rel = (double)pos_rad - (double)motor->wraps * (2.0 * (double)lim.position_max);
    p_cmd = dir * DmClampFloat((float)p_rel, -lim.position_max, lim.position_max);
    v_cmd = dir * DmClampFloat(vel_rad_s, -lim.velocity_max, lim.velocity_max);
    kp_cmd = DmClampFloat(kp, kDmKpMin, kDmKpMax);
    kd_cmd = DmClampFloat(kd, kDmKdMin, kDmKdMax);
    t_cmd = dir * DmClampFloat(torque_nm, -lim.torque_max, lim.torque_max);
  }

  uint16_t p_u = DmFloatToUint(p_cmd, -lim.position_max, lim.position_max, 16U);
  uint16_t v_u = DmFloatToUint(v_cmd, -lim.velocity_max, lim.velocity_max, 12U);
  uint16_t kp_u = DmFloatToUint(kp_cmd, kDmKpMin, kDmKpMax, 12U);
  uint16_t kd_u = DmFloatToUint(kd_cmd, kDmKdMin, kDmKdMax, 12U);
  uint16_t t_u = DmFloatToUint(t_cmd, -lim.torque_max, lim.torque_max, 12U);

  uint8_t tx[8];
  tx[0] = (uint8_t)(p_u >> 8U);
  tx[1] = (uint8_t)(p_u & 0xFFU);
  tx[2] = (uint8_t)(v_u >> 4U);
  tx[3] = (uint8_t)(((v_u & 0x0FU) << 4U) | ((kp_u >> 8U) & 0x0FU));
  tx[4] = (uint8_t)(kp_u & 0xFFU);
  tx[5] = (uint8_t)(kd_u >> 4U);
  tx[6] = (uint8_t)(((kd_u & 0x0FU) << 4U) | ((t_u >> 8U) & 0x0FU));
  tx[7] = (uint8_t)(t_u & 0xFFU);

  return BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
}

bool DmMotorSendPosVel(DmMotor *motor, float pos_rad, float vel_limit_rad_s)
{
  if (motor == NULL || motor->bus == NULL || motor->mode != kDmMotorModePositionVelocity)
  {
    return false;
  }

  bool active = PeripheralIsEnabled(&motor->guard) && !PeripheralManagerIsEmergencyStopped() &&
                isfinite(pos_rad) && isfinite(vel_limit_rad_s);
  float p_cmd = active ? ((float)motor->direction * pos_rad) : 0.0f;
  float v_cmd = active ? fabsf(vel_limit_rad_s) : 0.0f;

  uint8_t tx[8];
  memcpy(&tx[0], &p_cmd, sizeof(float));
  memcpy(&tx[4], &v_cmd, sizeof(float));
  return BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
}

bool DmMotorSendVel(DmMotor *motor, float vel_rad_s)
{
  if (motor == NULL || motor->bus == NULL || motor->mode != kDmMotorModeVelocity)
  {
    return false;
  }

  bool active = PeripheralIsEnabled(&motor->guard) && !PeripheralManagerIsEmergencyStopped() &&
                isfinite(vel_rad_s);
  float v_cmd = active ? ((float)motor->direction * vel_rad_s) : 0.0f;

  uint8_t tx[4];
  memcpy(&tx[0], &v_cmd, sizeof(float));
  return BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 4U);
}

bool DmMotorSendForcePos(DmMotor *motor, float pos_rad, float vel_limit_rad_s,
                         float torque_limit_nm)
{
  if (motor == NULL || motor->bus == NULL || motor->mode != kDmMotorModeForcePosition)
  {
    return false;
  }

  bool active = PeripheralIsEnabled(&motor->guard) && !PeripheralManagerIsEmergencyStopped() &&
                isfinite(pos_rad) && isfinite(vel_limit_rad_s) && isfinite(torque_limit_nm);
  float p_cmd = active ? ((float)motor->direction * pos_rad) : 0.0f;
  float v_scaled = active ? (fabsf(vel_limit_rad_s) * 100.0f) : 0.0f;
  uint16_t v_u = (uint16_t)DmClampFloat(v_scaled + 0.5f, 0.0f, 10000.0f);
  float i_units = active ? fabsf(DmMotorTorqueToCurrentUnits(motor, torque_limit_nm)) : 0.0f;
  uint16_t i_u = (uint16_t)DmClampFloat(i_units + 0.5f, 0.0f, kDmCurrentUnitsMax);

  uint8_t tx[8];
  memcpy(&tx[0], &p_cmd, sizeof(float));
  tx[4] = (uint8_t)(v_u & 0xFFU);
  tx[5] = (uint8_t)(v_u >> 8U);
  tx[6] = (uint8_t)(i_u & 0xFFU);
  tx[7] = (uint8_t)(i_u >> 8U);
  return BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U);
}

void DmMotorService(DmMotor *motor, bool want_enable, bool want_clear_fault, uint32_t now_ms)
{
  if (motor == NULL || motor->bus == NULL)
  {
    return;
  }

  bool estop = PeripheralManagerIsEmergencyStopped();
  bool allow_enable = want_enable && !estop;
  motor->enable_requested = allow_enable;

  PeripheralState st = PeripheralGetState(&motor->guard);
  uint32_t elapsed = now_ms - motor->last_cmd_ms;

  if (st == kPeripheralStateProbing || st == kPeripheralStateOffline)
  {
    if (!motor->has_cmd_tx || elapsed >= (uint32_t)kDmServiceProbePeriodMs)
    {
      uint8_t tx[8];
      DmMotorPackCommand(kDmMotorCommandDisable, tx);
      if (BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U))
      {
        motor->last_cmd_ms = now_ms;
        motor->has_cmd_tx = true;
      }
    }
    return;
  }

  if (st == kPeripheralStateFault)
  {
    if (want_clear_fault && (!motor->has_cmd_tx || elapsed >= (uint32_t)kDmServiceClearRetryMs))
    {
      uint8_t tx[8];
      DmMotorPackCommand(kDmMotorCommandClearError, tx);
      if (BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U))
      {
        motor->last_cmd_ms = now_ms;
        motor->has_cmd_tx = true;
      }
    }
    return;
  }

  if (st == kPeripheralStateDisabled)
  {
    if (allow_enable)
    {
      if (!motor->has_cmd_tx || elapsed >= (uint32_t)kDmServiceEnableRetryMs)
      {
        if (DmMotorRequestEnable(motor))
        {
          motor->last_cmd_ms = now_ms;
          motor->has_cmd_tx = true;
        }
      }
    }
    else if (!motor->has_cmd_tx || elapsed >= (uint32_t)kDmServiceDisablePeriodMs)
    {
      uint8_t tx[8];
      DmMotorPackCommand(kDmMotorCommandDisable, tx);
      if (BspFdcanTransmit(motor->bus, DmMotorTxId(motor), tx, 8U))
      {
        motor->last_cmd_ms = now_ms;
        motor->has_cmd_tx = true;
      }
    }
    return;
  }

  if (st == kPeripheralStateEnabled && !allow_enable)
  {
    (void)DmMotorRequestDisable(motor);
    motor->last_cmd_ms = now_ms;
    motor->has_cmd_tx = true;
  }
}
