#include "dev_dji_motor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"
#include "bsp_time.h"

typedef struct
{
  float max_current_a;
  int16_t max_current_units;
  uint32_t rx_base_id;
  uint32_t group_low_id;
  uint32_t group_high_id;
  uint8_t max_motor_id;
} DjiMotorSpec;

static const DjiMotorSpec s_dji_specs[] = {
    [kDjiMotorTypeNone] = {0.0f, 0, 0U, 0U, 0U, 0U},
    [kDjiMotorTypeM2006] = {10.0f, 10000, 0x200U, 0x200U, 0x1FFU, 8U},
    [kDjiMotorTypeM3508] = {20.0f, 16384, 0x200U, 0x200U, 0x1FFU, 8U},
    [kDjiMotorTypeGm6020] = {3.0f, 16384, 0x204U, 0x1FEU, 0x2FEU, 7U},
};

static const DjiMotorSpec *DjiGetSpec(DjiMotorType type)
{
  if (type == kDjiMotorTypeNone || (size_t)type >= (sizeof(s_dji_specs) / sizeof(s_dji_specs[0])))
  {
    return NULL;
  }
  return &s_dji_specs[type];
}

static void DjiGuardDisableHook(void *device_ptr)
{
  DjiMotor *motor = (DjiMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  motor->is_enabled = false;
  motor->target_current_a = 0.0f;
}

static void DjiGuardResyncHook(void *device_ptr)
{
  DjiMotor *motor = (DjiMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  motor->angle_initialized = false;
  motor->total_rounds = 0;
  motor->prev_single_turn_rad = 0.0f;
  motor->continuous_angle_rad = 0.0;
}

static const PeripheralOps s_dji_peripheral_ops = {
    .on_disable = DjiGuardDisableHook,
    .on_offline = DjiGuardDisableHook,
    .on_resync = DjiGuardResyncHook,
    .on_reconnect_probe = NULL,
};

static void DjiBusRxTrampoline(uint32_t std_id, const uint8_t *data, uint8_t dlc, void *ctx)
{
  (void)std_id;
  DjiMotor *motor = (DjiMotor *)ctx;
  if (motor == NULL || data == NULL || dlc < 8U)
  {
    return;
  }
  DjiMotorProcessFrame(motor, data, BspGetTickMs());
}

float DjiMotorCurrentLimitA(DjiMotorType type)
{
  const DjiMotorSpec *spec = DjiGetSpec(type);
  return (spec != NULL) ? spec->max_current_a : 0.0f;
}

bool DjiMotorInit(DjiMotor *motor, const DjiMotorConfig *cfg)
{
  if (motor == NULL || cfg == NULL)
  {
    return false;
  }
  const DjiMotorSpec *spec = DjiGetSpec(cfg->type);
  if (spec == NULL || cfg->motor_id < 1U || cfg->motor_id > spec->max_motor_id)
  {
    return false;
  }

  memset(motor, 0, sizeof(*motor));
  motor->bus = cfg->bus;
  motor->type = cfg->type;
  motor->motor_id = cfg->motor_id;
  motor->rx_std_id = spec->rx_base_id + (uint32_t)cfg->motor_id;
  motor->tx_group_id = (cfg->motor_id <= 4U) ? spec->group_low_id : spec->group_high_id;
  motor->tx_slot = (uint8_t)((cfg->motor_id - 1U) % 4U);
  motor->direction = (cfg->direction < 0) ? -1 : 1;

  PeripheralGuardInit(&motor->guard, (cfg->name != NULL) ? cfg->name : "dji_motor",
                      kPeripheralTypeMotorDji, cfg->timeout_ms, motor, &s_dji_peripheral_ops);

  if (motor->bus != NULL)
  {
    if (!BspFdcanRegisterRx(motor->bus, motor->rx_std_id, 0x7FFU, DjiBusRxTrampoline, motor))
    {
      return false;
    }
  }
  return true;
}

void DjiMotorDeinit(DjiMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  if (motor->bus != NULL)
  {
    (void)BspFdcanUnregisterRx(motor->bus, DjiBusRxTrampoline, motor);
  }
  (void)PeripheralGuardDisable(&motor->guard);
  (void)PeripheralManagerUnregister(&motor->guard);
}

bool DjiMotorEnable(DjiMotor *motor)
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

void DjiMotorDisable(DjiMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  (void)PeripheralGuardDisable(&motor->guard);
}

bool DjiMotorSetCurrent(DjiMotor *motor, float current_a)
{
  if (motor == NULL)
  {
    return false;
  }
  const DjiMotorSpec *spec = DjiGetSpec(motor->type);
  if (spec == NULL)
  {
    return false;
  }

  float cmd = 0.0f;
  bool ok = isfinite(current_a);
  if (ok)
  {
    cmd = MathClamp(current_a, -spec->max_current_a, spec->max_current_a);
  }

  uint32_t saved = BspEnterCritical();
  if (motor->is_enabled && PeripheralIsEnabled(&motor->guard) &&
      !PeripheralManagerIsEmergencyStopped() && ok)
  {
    motor->target_current_a = cmd;
  }
  else
  {
    motor->target_current_a = 0.0f;
    ok = false;
  }
  BspExitCritical(saved);
  return ok;
}

void DjiMotorProcessFrame(DjiMotor *motor, const uint8_t rx_data[8], uint32_t now_ms)
{
  if (motor == NULL || rx_data == NULL)
  {
    return;
  }
  const DjiMotorSpec *spec = DjiGetSpec(motor->type);
  if (spec == NULL)
  {
    return;
  }

  uint16_t raw_ecd = (uint16_t)(((uint16_t)rx_data[0] << 8U) | rx_data[1]);
  int16_t raw_rpm = (int16_t)(((uint16_t)rx_data[2] << 8U) | rx_data[3]);
  int16_t raw_cur = (int16_t)(((uint16_t)rx_data[4] << 8U) | rx_data[5]);
  float temp_c = (float)rx_data[6];

  float raw_angle = EncoderToRadian(raw_ecd);
  float dir = (float)motor->direction;
  float angle_rad = (dir < 0.0f && raw_angle > 0.0f) ? (2.0f * (float)M_PI - raw_angle) : raw_angle;
  float omega_rad_s = dir * RpmToRadS((float)raw_rpm);
  float current_a = dir * ((float)raw_cur * spec->max_current_a / (float)spec->max_current_units);

  PeripheralGuardFeed(&motor->guard, now_ms);

  BspSeqlockWriteBegin(&motor->seq);
  if (!motor->angle_initialized)
  {
    motor->prev_single_turn_rad = angle_rad;
    motor->total_rounds = 0;
    motor->continuous_angle_rad = (double)angle_rad;
    motor->angle_initialized = true;
  }
  else
  {
    float delta = angle_rad - motor->prev_single_turn_rad;
    if (delta > (float)M_PI)
    {
      motor->total_rounds--;
    }
    else if (delta < -(float)M_PI)
    {
      motor->total_rounds++;
    }
    motor->prev_single_turn_rad = angle_rad;
    motor->continuous_angle_rad =
        (double)motor->total_rounds * (2.0 * 3.14159265358979323846) + (double)angle_rad;
  }
  motor->single_turn_angle_rad = angle_rad;
  motor->omega_rad_s = omega_rad_s;
  motor->current_a = current_a;
  motor->temperature_c = temp_c;
  motor->rx_count++;
  BspSeqlockWriteEnd(&motor->seq);
}

bool DjiMotorGetFeedback(const DjiMotor *motor, MotorFeedback *out)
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
    out->torque_nm = 0.0f;
    out->current_a = motor->current_a;
    out->temperature_c = motor->temperature_c;
    out->temperature_mos_c = 0.0f;
    out->error_code = motor->guard.error_code;
    out->rx_count = motor->rx_count;
    out->angle_initialized = motor->angle_initialized;
    out->is_enabled = motor->is_enabled && PeripheralIsEnabled(&motor->guard);
    out->guard_state = PeripheralGetState(&motor->guard);
  } while (BspSeqlockReadRetry(&motor->seq, seq));

  return true;
}

bool DjiMotorPackGroup(uint32_t group_std_id, DjiMotor *const *motors, size_t count,
                       uint8_t tx_data[8])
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
    DjiMotor *m = motors[i];
    if (m == NULL || m->tx_group_id != group_std_id || m->tx_slot >= 4U)
    {
      continue;
    }
    const DjiMotorSpec *spec = DjiGetSpec(m->type);
    if (spec == NULL)
    {
      continue;
    }
    any_matched = true;

    uint32_t saved = BspEnterCritical();
    bool active = !estop && m->is_enabled && PeripheralIsEnabled(&m->guard);
    float target_a = active ? m->target_current_a : 0.0f;
    int8_t dir = m->direction;
    BspExitCritical(saved);

    float units_f =
        ((float)dir * target_a) * ((float)spec->max_current_units / spec->max_current_a);
    float limit_f = (float)spec->max_current_units;
    units_f = MathClamp(units_f, -limit_f, limit_f);
    int16_t raw = (int16_t)(units_f >= 0.0f ? (units_f + 0.5f) : (units_f - 0.5f));

    size_t offset = (size_t)m->tx_slot * 2U;
    tx_data[offset] = (uint8_t)((uint16_t)raw >> 8U);
    tx_data[offset + 1U] = (uint8_t)((uint16_t)raw & 0xFFU);
  }

  return any_matched;
}

bool DjiMotorGroupTransmit(BspFdcanBus *bus, uint32_t group_std_id, DjiMotor *const *motors,
                           size_t count)
{
  if (bus == NULL)
  {
    return false;
  }
  uint8_t tx_data[8];
  if (!DjiMotorPackGroup(group_std_id, motors, count, tx_data))
  {
    return false;
  }
  return BspFdcanTransmit(bus, group_std_id, tx_data, 8U);
}
