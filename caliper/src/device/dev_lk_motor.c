#include "dev_lk_motor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"
#include "bsp_time.h"

static const float kLkDefaultTorqueConstant = 0.003645f;

static bool LkIsTelemetryCmd(uint8_t cmd)
{
  return (cmd == 0x9CU) || (cmd >= 0xA1U && cmd <= 0xA8U);
}

static void LkGuardDisableHook(void *device_ptr)
{
  LkMotor *motor = (LkMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  motor->is_enabled = false;
  motor->target_current_units = 0;
}

static void LkGuardResyncHook(void *device_ptr)
{
  LkMotor *motor = (LkMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  motor->angle_initialized = false;
  motor->total_rounds = 0;
  motor->prev_encoder = 0U;
  motor->continuous_angle_rad = 0.0;
}

static const PeripheralOps s_lk_peripheral_ops = {
    .on_disable = LkGuardDisableHook,
    .on_offline = LkGuardDisableHook,
    .on_resync = LkGuardResyncHook,
    .on_reconnect_probe = NULL,
};

static void LkBusRxTrampoline(uint32_t std_id, const uint8_t *data, uint8_t dlc, void *ctx)
{
  (void)std_id;
  LkMotor *motor = (LkMotor *)ctx;
  if (motor == NULL || data == NULL || dlc < 8U)
  {
    return;
  }
  LkMotorProcessFrame(motor, data, BspGetTickMs());
}

bool LkMotorInit(LkMotor *motor, const LkMotorConfig *cfg)
{
  if (motor == NULL || cfg == NULL || cfg->motor_id < 1U || cfg->motor_id > 32U)
  {
    return false;
  }

  uint8_t bits =
      (cfg->encoder_bits == 0U) ? (uint8_t)kLkMotorDefaultEncoderBits : cfg->encoder_bits;
  if (bits < 12U || bits > 18U)
  {
    return false;
  }

  int16_t cur_limit = (cfg->current_limit_units > 0) ? cfg->current_limit_units
                                                     : (int16_t)kLkMotorDefaultCurrentLimitUnits;
  float kt = (isfinite(cfg->torque_constant_nm_per_unit) && cfg->torque_constant_nm_per_unit > 0.0f)
                 ? cfg->torque_constant_nm_per_unit
                 : kLkDefaultTorqueConstant;

  memset(motor, 0, sizeof(*motor));
  motor->bus = cfg->bus;
  motor->motor_id = cfg->motor_id;
  motor->std_id = (uint32_t)kLkMotorSingleBaseId + (uint32_t)cfg->motor_id;
  motor->direction = (cfg->direction < 0) ? -1 : 1;
  motor->current_limit_units = cur_limit;
  motor->torque_constant_nm_per_unit = kt;
  motor->encoder_counts = (1UL << bits);

  PeripheralGuardInit(&motor->guard, (cfg->name != NULL) ? cfg->name : "lk_motor",
                      kPeripheralTypeMotorLk, cfg->timeout_ms, motor, &s_lk_peripheral_ops);

  if (motor->bus != NULL)
  {
    if (!BspFdcanRegisterRx(motor->bus, motor->std_id, 0x7FFU, LkBusRxTrampoline, motor))
    {
      return false;
    }
  }
  return true;
}

void LkMotorDeinit(LkMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  if (motor->bus != NULL)
  {
    (void)BspFdcanUnregisterRx(motor->bus, LkBusRxTrampoline, motor);
  }
  (void)PeripheralGuardDisable(&motor->guard);
  (void)PeripheralManagerUnregister(&motor->guard);
}

bool LkMotorEnable(LkMotor *motor)
{
  if (motor == NULL)
  {
    return false;
  }
  if (!PeripheralGuardEnable(&motor->guard))
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  motor->is_enabled = PeripheralIsEnabled(&motor->guard);
  BspExitCritical(saved);
  return motor->is_enabled;
}

void LkMotorDisable(LkMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  (void)PeripheralGuardDisable(&motor->guard);
}

bool LkMotorSetCurrentUnits(LkMotor *motor, int16_t current_units)
{
  if (motor == NULL)
  {
    return false;
  }

  int16_t clamped = current_units;
  if (clamped > motor->current_limit_units)
  {
    clamped = motor->current_limit_units;
  }
  else if (clamped < -motor->current_limit_units)
  {
    clamped = (int16_t)(-motor->current_limit_units);
  }

  uint32_t saved = BspEnterCritical();
  bool active = motor->is_enabled && PeripheralIsEnabled(&motor->guard) &&
                !PeripheralManagerIsEmergencyStopped();
  motor->target_current_units = active ? clamped : 0;
  BspExitCritical(saved);
  return active;
}

bool LkMotorSetTorqueNm(LkMotor *motor, float torque_nm)
{
  if (motor == NULL || !isfinite(torque_nm) || !(motor->torque_constant_nm_per_unit > 0.0f))
  {
    (void)LkMotorSetCurrentUnits(motor, 0);
    return false;
  }
  float units_f = torque_nm / motor->torque_constant_nm_per_unit;
  float lim = (float)motor->current_limit_units;
  units_f = MathClamp(units_f, -lim, lim);
  int16_t units = (int16_t)(units_f >= 0.0f ? (units_f + 0.5f) : (units_f - 0.5f));
  return LkMotorSetCurrentUnits(motor, units);
}

void LkMotorProcessFrame(LkMotor *motor, const uint8_t rx_data[8], uint32_t now_ms)
{
  if (motor == NULL || rx_data == NULL)
  {
    return;
  }

  uint8_t cmd = rx_data[0];

  // 状态 1 错误状态帧（0x9A）：字节 7 非零表示硬件故障
  if (cmd == 0x9AU)
  {
    uint8_t err = rx_data[7];
    PeripheralGuardFeed(&motor->guard, now_ms);
    BspSeqlockWriteBegin(&motor->seq);
    motor->temperature_c = (float)(int8_t)rx_data[1];
    motor->error_code = err;
    motor->rx_count++;
    BspSeqlockWriteEnd(&motor->seq);

    if (err != 0U)
    {
      PeripheralGuardTriggerFault(&motor->guard, err);
    }
    else if (PeripheralIsFault(&motor->guard))
    {
      (void)PeripheralGuardClearFault(&motor->guard, now_ms);
    }
    return;
  }

  // 先校验命令字，再喂狗，避免非法/未知帧误触发重同步或续命看门狗
  if (!LkIsTelemetryCmd(cmd))
  {
    return;
  }

  float temp_c = (float)(int8_t)rx_data[1];
  int16_t raw_iq = (int16_t)((uint16_t)rx_data[2] | ((uint16_t)rx_data[3] << 8U));
  int16_t raw_speed_dps = (int16_t)((uint16_t)rx_data[4] | ((uint16_t)rx_data[5] << 8U));
  uint32_t raw_ecd = (uint32_t)((uint16_t)rx_data[6] | ((uint16_t)rx_data[7] << 8U));
  if (raw_ecd >= motor->encoder_counts)
  {
    raw_ecd %= motor->encoder_counts;
  }

  uint32_t ecd =
      (motor->direction < 0 && raw_ecd > 0U) ? (motor->encoder_counts - raw_ecd) : raw_ecd;
  float dir = (float)motor->direction;
  double two_pi = 2.0 * 3.14159265358979323846;
  float single_rad = (float)(((double)ecd / (double)motor->encoder_counts) * two_pi);
  float omega_rad_s = dir * DegreeToRadian((float)raw_speed_dps);
  float torque_nm = dir * ((float)raw_iq * motor->torque_constant_nm_per_unit);

  PeripheralGuardFeed(&motor->guard, now_ms);

  BspSeqlockWriteBegin(&motor->seq);
  if (!motor->angle_initialized)
  {
    motor->prev_encoder = ecd;
    motor->total_rounds = 0;
    motor->continuous_angle_rad = (double)single_rad;
    motor->angle_initialized = true;
  }
  else
  {
    int32_t half = (int32_t)(motor->encoder_counts / 2U);
    int32_t diff = (int32_t)ecd - (int32_t)motor->prev_encoder;
    if (diff > half)
    {
      motor->total_rounds--;
    }
    else if (diff < -half)
    {
      motor->total_rounds++;
    }
    motor->prev_encoder = ecd;
    motor->continuous_angle_rad = (double)motor->total_rounds * two_pi +
                                  ((double)ecd / (double)motor->encoder_counts) * two_pi;
  }
  motor->single_turn_angle_rad = single_rad;
  motor->omega_rad_s = omega_rad_s;
  motor->torque_nm = torque_nm;
  motor->temperature_c = temp_c;
  motor->rx_count++;
  BspSeqlockWriteEnd(&motor->seq);
}

bool LkMotorGetFeedback(const LkMotor *motor, MotorFeedback *out)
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
    out->single_turn_angle_rad = motor->single_turn_angle_rad;
    out->omega_rad_s = motor->omega_rad_s;
    out->torque_nm = motor->torque_nm;
    out->current_a = 0.0f;
    out->temperature_c = motor->temperature_c;
    out->temperature_mos_c = 0.0f;
    out->error_code = motor->error_code;
    out->rx_count = motor->rx_count;
    out->angle_initialized = motor->angle_initialized;
    out->is_enabled = motor->is_enabled && PeripheralIsEnabled(&motor->guard);
    out->guard_state = PeripheralGetState(&motor->guard);
  } while (BspSeqlockReadRetry(&motor->seq, seq));

  return true;
}

bool LkMotorRequestClearFault(LkMotor *motor, uint32_t now_ms)
{
  if (motor == NULL || motor->bus == NULL)
  {
    return false;
  }
  uint8_t tx[8] = {0x9BU, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
  bool sent = BspFdcanTransmit(motor->bus, motor->std_id, tx, 8U);
  if (sent)
  {
    (void)PeripheralGuardClearFault(&motor->guard, now_ms);
  }
  return sent;
}

bool LkMotorPackGroup(LkMotor *const *motors, size_t count, uint8_t tx_data[8])
{
  if (motors == NULL || tx_data == NULL || count == 0U)
  {
    return false;
  }

  memset(tx_data, 0, 8U);
  bool any_matched = false;
  bool estop = PeripheralManagerIsEmergencyStopped();

  for (size_t i = 0U; i < count; ++i)
  {
    LkMotor *m = motors[i];
    if (m == NULL || m->motor_id < 1U || m->motor_id > 4U)
    {
      continue;
    }
    any_matched = true;

    uint32_t saved = BspEnterCritical();
    bool active = !estop && m->is_enabled && PeripheralIsEnabled(&m->guard);
    int16_t cmd = active ? (int16_t)(m->direction * m->target_current_units) : 0;
    BspExitCritical(saved);

    size_t offset = (size_t)(m->motor_id - 1U) * 2U;
    tx_data[offset] = (uint8_t)((uint16_t)cmd & 0xFFU);
    tx_data[offset + 1U] = (uint8_t)((uint16_t)cmd >> 8U);
  }

  return any_matched;
}

bool LkMotorGroupTransmit(BspFdcanBus *bus, LkMotor *const *motors, size_t count)
{
  if (bus == NULL)
  {
    return false;
  }
  uint8_t tx_data[8];
  if (!LkMotorPackGroup(motors, count, tx_data))
  {
    return false;
  }
  return BspFdcanTransmit(bus, kLkMotorGroupTxId, tx_data, 8U);
}
