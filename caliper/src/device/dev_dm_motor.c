#include "dev_dm_motor.h"

#include <math.h>
#include <string.h>

#include "alg_conversion.h"
#include "bsp_critical.h"
#include "stm32h7xx_hal.h"

static bool DmMotorGuardEnableHook(void *device_ptr)
{
  DmMotor *motor = (DmMotor *)device_ptr;
  if (motor == NULL)
  {
    return false;
  }
  uint32_t primask = BspEnterCritical();
  motor->state.is_enabled = true;
  BspExitCritical(primask);
  return true;
}

static void DmMotorGuardDisableHook(void *device_ptr)
{
  DmMotor *motor = (DmMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  motor->state.is_enabled = false;
  motor->state.given_omega = 0.0f;
  motor->state.given_torque = 0.0f;
  motor->state.kp = 0.0f;
  motor->state.kd = 0.0f;
  BspExitCritical(primask);
}

static void DmMotorGuardResyncHook(void *device_ptr)
{
  DmMotor *motor = (DmMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  motor->state.is_enabled = false;
  motor->state.given_omega = 0.0f;
  motor->state.given_torque = 0.0f;
  motor->state.kp = 0.0f;
  motor->state.kd = 0.0f;
  motor->state.wraps = 0;
  motor->state.raw_angle = 0.0f;
  motor->state.previous_raw_angle = 0.0f;
  motor->state.continuous_angle = 0.0;
  motor->state.angle = 0.0f;
  motor->state.angle_initialized = false;
  BspExitCritical(primask);
}

static void DmMotorGuardOfflineHook(void *device_ptr)
{
  DmMotorGuardResyncHook(device_ptr);
}

/**
 * @brief 将浮点物理量映射为指定bit宽度的无符号整数
 * @param value 输入物理量
 * @param min 物理量下限
 * @param max 物理量上限
 * @param bits 目标整数位宽
 * @return 映射后的整数值
 */
static uint16_t DmMotorFloatToUint(float value, float min, float max,
                                   uint8_t bits)
{
  float span = max - min;
  if (!isfinite(span) || span <= 0.0f)
  {
    return 0U;
  }
  if (!isfinite(value))
  {
    value = (min <= 0.0f && max >= 0.0f) ? 0.0f : min;
  }
  value = MathClamp(value, min, max);
  uint32_t max_int = (1UL << bits) - 1UL;
  float scaled = (value - min) * (float)max_int / span + 0.5f;
  uint32_t quantized = (scaled > 0.0f) ? (uint32_t)scaled : 0UL;
  if (quantized > max_int)
  {
    quantized = max_int;
  }
  return (uint16_t)quantized;
}

/**
 * @brief 将无符号整数反映射为浮点物理量
 * @param value 输入整数值
 * @param min 物理量下限
 * @param max 物理量上限
 * @param bits 输入整数位宽
 * @return 反映射后的物理量
 */
static float DmMotorUintToFloat(uint16_t value, float min, float max,
                                uint8_t bits)
{
  float span = max - min;
  uint32_t max_int = (1UL << bits) - 1UL;
  return (float)value * span / (float)max_int + min;
}

/**
 * @brief 按达妙普通模式协议打包float
 * @param value 输入浮点数
 * @param tx_data 输出数据缓冲区，长度至少4字节
 */
static void DmMotorPackFloat(float value, uint8_t tx_data[4])
{
  union
  {
    float value;
    uint8_t bytes[4];
  } converter = {.value = value};

  tx_data[0] = converter.bytes[0];
  tx_data[1] = converter.bytes[1];
  tx_data[2] = converter.bytes[2];
  tx_data[3] = converter.bytes[3];
}

static float DmMotorReadTorqueMax(const DmMotor *motor)
{
  if (motor == NULL)
  {
    return 0.0f;
  }
  uint32_t primask = BspEnterCritical();
  float torque_max = motor->limits.torque_max;
  BspExitCritical(primask);
  return (isfinite(torque_max) && torque_max > 0.0f) ? torque_max : 0.0f;
}

/**
 * @brief 将J4310目标力矩转换为电流单位值（保留兼容）
 * @param torque_nm 目标力矩（Nm）
 * @return 电流单位值
 */
float DmMotorTorqueToCurrentUnits(float torque_nm)
{
  if (!isfinite(torque_nm))
  {
    return 0.0f;
  }
  float torque = MathClamp(torque_nm, kDmMotorTorqueMin, kDmMotorTorqueMax);
  return torque * kDmMotorCurrentUnitsMax / kDmMotorTorqueMax;
}

/**
 * @brief 将J4310电流单位值转换为估计力矩（保留兼容）
 * @param current_units 电流单位值
 * @return 估计力矩（Nm）
 */
float DmMotorCurrentUnitsToTorque(float current_units)
{
  if (!isfinite(current_units))
  {
    return 0.0f;
  }
  float current = MathClamp(current_units, -kDmMotorCurrentUnitsMax,
                            kDmMotorCurrentUnitsMax);
  return current * kDmMotorTorqueMax / kDmMotorCurrentUnitsMax;
}

/**
 * @brief 按电机实例 torque_max 将目标力矩换算为电流单位值（[-10000, 10000]）
 * @param motor 达妙电机对象指针
 * @param torque_nm 目标力矩（Nm）
 * @return 电流单位值，参数或量程无效时返回 0.0f
 */
float DmMotorTorqueToCurrentUnitsFor(const DmMotor *motor, float torque_nm)
{
  float torque_max = DmMotorReadTorqueMax(motor);
  if (torque_max <= 0.0f || !isfinite(torque_nm))
  {
    return 0.0f;
  }
  float torque = MathClamp(torque_nm, -torque_max, torque_max);
  return torque * kDmMotorCurrentUnitsMax / torque_max;
}

/**
 * @brief 按电机实例 torque_max 将电流单位值换算为力矩（Nm）
 * @param motor 达妙电机对象指针
 * @param current_units 电流单位值
 * @return 估计力矩（Nm），参数或量程无效时返回 0.0f
 */
float DmMotorCurrentUnitsToTorqueFor(const DmMotor *motor, float current_units)
{
  float torque_max = DmMotorReadTorqueMax(motor);
  if (torque_max <= 0.0f || !isfinite(current_units))
  {
    return 0.0f;
  }
  float current = MathClamp(current_units, -kDmMotorCurrentUnitsMax,
                            kDmMotorCurrentUnitsMax);
  return current * torque_max / kDmMotorCurrentUnitsMax;
}

/**
 * @brief 判断达妙电机反馈错误码是否属于故障态（仅 0x00=失能、0x01=使能 为正常态）
 * @param error_code 反馈帧高 4 位 ERR
 * @return true 属于故障态（覆盖 0x02~0x07 编码器/识别错误及 >=0x08 硬件故障）
 */
bool DmMotorErrorIsFault(uint8_t error_code)
{
  return error_code > (uint8_t)kDmMotorErrorEnabled;
}

/**
 * @brief 获取当前控制模式对应的发送CAN ID
 * @param motor 达妙电机对象指针
 * @return 发送CAN ID，参数无效时返回0
 */
uint32_t DmMotorTxId(const DmMotor *motor)
{
  if (motor == NULL)
  {
    return 0U;
  }
  return motor->state.id + (uint32_t)motor->mode;
}

/**
 * @brief 查询达妙电机型号对应的默认协议量程（PMAX/VMAX/TMAX）
 * @param type 达妙电机型号
 * @param out 输出量程指针
 * @return true 型号受支持且已写入 out; false out 为空或型号未知/未指定
 */
bool DmMotorGetDefaultLimits(DmMotorType type, DmMotorLimits *out)
{
  if (out == NULL)
  {
    return false;
  }

  switch (type)
  {
  case kDmMotorTypeJ4310:
    out->position_max = kDmMotorPositionMax;
    out->velocity_max = kDmMotorVelocityMax;
    out->torque_max = kDmMotorTorqueMax;
    return true;
  case kDmMotorTypeJ4340:
    out->position_max = kDmMotorJ4340PositionMax;
    out->velocity_max = kDmMotorJ4340VelocityMax;
    out->torque_max = kDmMotorJ4340TorqueMax;
    return true;
  case kDmMotorTypeJ6248P:
    out->position_max = kDmMotorJ6248PPositionMax;
    out->velocity_max = kDmMotorJ6248PVelocityMax;
    out->torque_max = kDmMotorJ6248PTorqueMax;
    return true;
  case kDmMotorTypeJ8009P:
    out->position_max = kDmMotorJ8009PPositionMax;
    out->velocity_max = kDmMotorJ8009PVelocityMax;
    out->torque_max = kDmMotorJ8009PTorqueMax;
    return true;
  case kDmMotorTypeJ10010L:
    out->position_max = kDmMotorJ10010LPositionMax;
    out->velocity_max = kDmMotorJ10010LVelocityMax;
    out->torque_max = kDmMotorJ10010LTorqueMax;
    return true;
  case kDmMotorTypeNone:
  default:
    return false;
  }
}

/**
 * @brief 原子更新达妙电机协议量程（PMAX/VMAX/TMAX）
 * @note 若 position_max 发生变化，自动重置多圈展开状态以防跨圈周期错乱。
 * @param motor 达妙电机对象指针
 * @param limits 新量程指针（三项均须有限且 > 0）
 * @return true 更新成功; false 参数无效
 */
bool DmMotorSetLimits(DmMotor *motor, const DmMotorLimits *limits)
{
  if (motor == NULL || limits == NULL ||
      !isfinite(limits->position_max) || limits->position_max <= 0.0f ||
      !isfinite(limits->velocity_max) || limits->velocity_max <= 0.0f ||
      !isfinite(limits->torque_max) || limits->torque_max <= 0.0f)
  {
    return false;
  }

  uint32_t primask = BspEnterCritical();
  bool pos_changed = (motor->limits.position_max != limits->position_max);
  motor->limits = *limits;
  if (pos_changed)
  {
    motor->state.wraps = 0;
    motor->state.raw_angle = 0.0f;
    motor->state.previous_raw_angle = 0.0f;
    motor->state.continuous_angle = 0.0;
    motor->state.angle = 0.0f;
    motor->state.angle_initialized = false;
  }
  BspExitCritical(primask);
  return true;
}

/**
 * @brief 初始化达妙电机对象
 * @param motor 达妙电机对象指针
 * @param type 电机类型
 * @param mode 控制模式
 * @param id 电机发送ID
 * @param master_id 电机反馈ID
 */
void DmMotorInit(DmMotor *motor, DmMotorType type, DmMotorMode mode,
                 uint32_t id, uint32_t master_id)
{
  if (motor == NULL)
  {
    return;
  }

  memset(motor, 0, sizeof(*motor));
  motor->type = type;
  motor->mode = mode;
  motor->direction = 1;
  motor->state.id = id;
  motor->state.master_id = master_id;
  motor->state.velocity_limit = kDmForcePositionDefaultVelocityLimit;
  motor->state.current_limit = (uint16_t)kDmMotorCurrentUnitsMax;

  if (!DmMotorGetDefaultLimits(type, &motor->limits))
  {
    motor->limits.position_max = kDmMotorPositionMax;
    motor->limits.velocity_max = kDmMotorVelocityMax;
    motor->limits.torque_max = kDmMotorTorqueMax;
  }

  PeripheralOps ops = {
      .on_enable = DmMotorGuardEnableHook,
      .on_disable = DmMotorGuardDisableHook,
      .on_offline = DmMotorGuardOfflineHook,
      .on_resync = DmMotorGuardResyncHook,
      .on_clear_fault = NULL,
      .on_reconnect_probe = NULL,
  };
  PeripheralGuardInit(&motor->guard, "dm_motor", kPeripheralTypeMotorDm,
                      kPeripheralDefaultTimeoutMotorMs, motor, &ops);
}

/**
 * @brief 设置达妙电机方向标志（+1 正向，-1 反向）
 * @param motor 达妙电机对象指针
 * @param direction 方向标志（>=0 视为 +1，<0 视为 -1）
 */
void DmMotorSetDirection(DmMotor *motor, int8_t direction)
{
  if (motor == NULL)
  {
    return;
  }
  int8_t normalized = (direction < 0) ? -1 : 1;
  uint32_t primask = BspEnterCritical();
  if (motor->direction != normalized)
  {
    motor->direction = normalized;
    motor->state.wraps = 0;
    motor->state.raw_angle = 0.0f;
    motor->state.previous_raw_angle = 0.0f;
    motor->state.continuous_angle = 0.0;
    motor->state.angle = 0.0f;
    motor->state.angle_initialized = false;
  }
  BspExitCritical(primask);
}

/**
 * @brief 获取达妙电机反馈状态的原子快照（线程/ISR安全）
 * @param motor 达妙电机对象指针
 * @param out 输出快照指针
 * @return true 读取成功; false 参数为空
 */
bool DmMotorGetSnapshot(const DmMotor *motor, DmMotorSnapshot *out)
{
  if (motor == NULL || out == NULL)
  {
    return false;
  }
  uint32_t primask = BspEnterCritical();
  out->raw_angle = motor->state.raw_angle;
  out->continuous_angle = motor->state.continuous_angle;
  out->angle = motor->state.angle;
  out->omega = motor->state.omega;
  out->torque = motor->state.torque;
  out->temperature_mos = motor->state.temperature_mos;
  out->temperature_rotor = motor->state.temperature_rotor;
  out->wraps = motor->state.wraps;
  out->error_code = motor->state.error_code;
  out->angle_initialized = motor->state.angle_initialized;
  out->is_enabled = motor->state.is_enabled;
  out->guard_state = motor->guard.state;
  BspExitCritical(primask);
  return true;
}

/**
 * @brief 重置达妙电机多圈展开状态（离线重连或重设零点后调用）
 * @param motor 达妙电机对象指针
 */
void DmMotorResetUnwrap(DmMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  motor->state.wraps = 0;
  motor->state.raw_angle = 0.0f;
  motor->state.previous_raw_angle = 0.0f;
  motor->state.continuous_angle = 0.0;
  motor->state.angle = 0.0f;
  motor->state.angle_initialized = false;
  BspExitCritical(primask);
}

/**
 * @brief 更新达妙电机反馈数据并按协议跨度 (2 * position_max) 做多圈展开
 * @param motor 达妙电机对象指针
 * @param rx_data CAN反馈数据，长度8字节
 */
void DmMotorUpdate(DmMotor *motor, const uint8_t rx_data[8])
{
  if (motor == NULL || rx_data == NULL)
  {
    return;
  }

  uint16_t position =
      (uint16_t)(((uint16_t)rx_data[1] << 8) | (uint16_t)rx_data[2]);
  uint16_t velocity =
      (uint16_t)(((uint16_t)rx_data[3] << 4) | ((uint16_t)rx_data[4] >> 4));
  uint16_t torque =
      (uint16_t)((((uint16_t)rx_data[4] & 0x0FU) << 8) | (uint16_t)rx_data[5]);

  uint8_t error_code = (uint8_t)(rx_data[0] >> 4);
  float temp_mos = (float)rx_data[6];
  float temp_rotor = (float)rx_data[7];

  uint32_t primask = BspEnterCritical();
  int8_t direction = motor->direction;
  float half_span = motor->limits.position_max;
  float vel_max = motor->limits.velocity_max;
  float torque_max = motor->limits.torque_max;
  BspExitCritical(primask);

  float dir = (direction < 0) ? -1.0f : 1.0f;
  float raw_angle =
      dir * DmMotorUintToFloat(position, -half_span, half_span, 16);
  float omega = dir * DmMotorUintToFloat(velocity, -vel_max, vel_max, 12);
  float torque_f =
      dir * DmMotorUintToFloat(torque, -torque_max, torque_max, 12);

  // 刷新通信心跳
  PeripheralGuardFeed(&motor->guard, HAL_GetTick());

  // 故障码联动状态机（达妙协议：仅 0x00=失能、0x01=使能 正常；0x02~0x07 识别/编码器错误及 >=0x08 硬件故障均为故障）
  if (DmMotorErrorIsFault(error_code))
  {
    primask = BspEnterCritical();
    motor->state.error_code = error_code;
    motor->state.temperature_mos = temp_mos;
    motor->state.temperature_rotor = temp_rotor;
    BspExitCritical(primask);
    PeripheralGuardTriggerFault(&motor->guard, error_code);
    // 故障帧不更新有效速度/力矩与多圈展开计数，避免坏帧污染状态
    return;
  }
  else if (PeripheralIsFault(&motor->guard))
  {
    PeripheralGuardClearFault(&motor->guard);
  }
  if (error_code == 0x00U && PeripheralIsEnabled(&motor->guard))
  {
    (void)PeripheralGuardDisable(&motor->guard);
  }

  bool angle_valid = isfinite(half_span) && half_span > 0.0f &&
                     isfinite(raw_angle) && raw_angle >= -half_span &&
                     raw_angle <= half_span;

  primask = BspEnterCritical();
  motor->state.error_code = error_code;
  motor->state.omega = omega;
  motor->state.torque = torque_f;
  motor->state.temperature_mos = temp_mos;
  motor->state.temperature_rotor = temp_rotor;
  if (angle_valid)
  {
    motor->state.raw_angle = raw_angle;
    if (!motor->state.angle_initialized)
    {
      motor->state.wraps = 0;
      motor->state.previous_raw_angle = raw_angle;
      motor->state.continuous_angle = (double)raw_angle;
      motor->state.angle_initialized = true;
    }
    else
    {
      double span = 2.0 * (double)half_span;
      double delta =
          (double)raw_angle - (double)motor->state.previous_raw_angle;
      if (delta < -(double)half_span)
      {
        motor->state.wraps += 1;
      }
      else if (delta > (double)half_span)
      {
        motor->state.wraps -= 1;
      }
      motor->state.continuous_angle =
          (double)raw_angle + (double)motor->state.wraps * span;
      motor->state.previous_raw_angle = raw_angle;
    }
    motor->state.angle = (float)motor->state.continuous_angle;
  }
  BspExitCritical(primask);
}

/**
 * @brief 打包达妙特殊控制命令
 * @param motor 达妙电机对象指针
 * @param command 控制命令
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackCommand(DmMotor *motor, DmMotorCommand command,
                        uint8_t tx_data[8])
{
  if (motor == NULL || tx_data == NULL)
  {
    return;
  }

  memset(tx_data, 0xFF, 7);
  tx_data[7] = (uint8_t)command;

  if (command == kDmMotorCommandEnable)
  {
    if (PeripheralIsFault(&motor->guard) ||
        !PeripheralGuardEnable(&motor->guard))
    {
      tx_data[7] = (uint8_t)kDmMotorCommandDisable;
      return;
    }
  }
  else if (command == kDmMotorCommandDisable)
  {
    (void)PeripheralGuardDisable(&motor->guard);
  }
}

/**
 * @brief 打包进入电机模式命令
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackEnable(DmMotor *motor, uint8_t tx_data[8])
{
  DmMotorPackCommand(motor, kDmMotorCommandEnable, tx_data);
}

/**
 * @brief 打包退出电机模式命令
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackDisable(DmMotor *motor, uint8_t tx_data[8])
{
  DmMotorPackCommand(motor, kDmMotorCommandDisable, tx_data);
}

/**
 * @brief 打包保存当前位置为零点命令
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackZeroOffset(DmMotor *motor, uint8_t tx_data[8])
{
  DmMotorPackCommand(motor, kDmMotorCommandZeroOffset, tx_data);
  DmMotorResetUnwrap(motor);
}

/**
 * @brief 打包清除错误命令
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackClearError(DmMotor *motor, uint8_t tx_data[8])
{
  DmMotorPackCommand(motor, kDmMotorCommandClearError, tx_data);
}

/**
 * @brief 设置达妙MIT模式目标角度与可选双级前馈（速度前馈 + 力矩/加速度前馈）
 * @param motor 达妙电机对象指针
 * @param angle 目标角度（rad）
 * @param omega_ff 速度前馈（rad/s），不启用传 0.0f
 * @param torque_ff 力矩前馈（Nm），不启用传 0.0f
 */
void DmMotorSetMitTarget(DmMotor *motor, float angle, float omega_ff,
                         float torque_ff)
{
  if (motor == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  if (!motor->state.is_enabled || !PeripheralIsEnabled(&motor->guard))
  {
    motor->state.given_omega = 0.0f;
    motor->state.given_torque = 0.0f;
    BspExitCritical(primask);
    return;
  }
  if (isfinite(angle))
  {
    motor->state.given_angle = angle;
  }
  motor->state.given_omega = isfinite(omega_ff) ? omega_ff : 0.0f;
  motor->state.given_torque = isfinite(torque_ff) ? torque_ff : 0.0f;
  BspExitCritical(primask);
}

/**
 * @brief 打包MIT模式控制帧
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackMit(const DmMotor *motor, uint8_t tx_data[8])
{
  if (motor == NULL || tx_data == NULL)
  {
    return;
  }

  uint32_t primask = BspEnterCritical();
  bool is_enabled =
      motor->state.is_enabled && PeripheralIsEnabled(&motor->guard);
  float given_angle = motor->state.given_angle;
  float given_omega = motor->state.given_omega;
  float given_torque = motor->state.given_torque;
  float kp = motor->state.kp;
  float kd = motor->state.kd;
  float raw_angle = motor->state.raw_angle;
  int32_t wraps = motor->state.wraps;
  bool angle_initialized = motor->state.angle_initialized;
  float position_max = motor->limits.position_max;
  float velocity_max = motor->limits.velocity_max;
  float torque_max = motor->limits.torque_max;
  int8_t direction = motor->direction;
  BspExitCritical(primask);

  if (!is_enabled)
  {
    given_omega = 0.0f;
    given_torque = 0.0f;
    kp = 0.0f;
    kd = 0.0f;
  }

  // 将多圈连续给定角度按当前 wraps 折算回电机单窗协议区间 [-position_max, +position_max]
  float target_angle = given_angle;
  if (!isfinite(target_angle))
  {
    target_angle = isfinite(raw_angle) ? raw_angle : 0.0f;
  }
  else if (angle_initialized && position_max > 0.0f)
  {
    double span = 2.0 * (double)position_max;
    target_angle = (float)((double)target_angle - (double)wraps * span);
  }

  float dir = (direction < 0) ? -1.0f : 1.0f;
  uint16_t position =
      DmMotorFloatToUint(dir * target_angle, -position_max, position_max, 16);
  uint16_t velocity =
      DmMotorFloatToUint(dir * given_omega, -velocity_max, velocity_max, 12);
  uint16_t kp_uint =
      DmMotorFloatToUint(kp, kDmMotorKpMin, kDmMotorKpMax, 12);
  uint16_t kd_uint =
      DmMotorFloatToUint(kd, kDmMotorKdMin, kDmMotorKdMax, 12);
  uint16_t torque =
      DmMotorFloatToUint(dir * given_torque, -torque_max, torque_max, 12);

  tx_data[0] = (uint8_t)(position >> 8);
  tx_data[1] = (uint8_t)(position & 0xFFU);
  tx_data[2] = (uint8_t)(velocity >> 4);
  tx_data[3] = (uint8_t)(((velocity & 0x0FU) << 4) | (kp_uint >> 8));
  tx_data[4] = (uint8_t)(kp_uint & 0xFFU);
  tx_data[5] = (uint8_t)(kd_uint >> 4);
  tx_data[6] = (uint8_t)(((kd_uint & 0x0FU) << 4) | (torque >> 8));
  tx_data[7] = (uint8_t)(torque & 0xFFU);
}

/**
 * @brief 打包位置速度模式控制帧
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackPositionVelocity(const DmMotor *motor, uint8_t tx_data[8])
{
  if (motor == NULL || tx_data == NULL)
  {
    return;
  }

  uint32_t primask = BspEnterCritical();
  bool is_enabled =
      motor->state.is_enabled && PeripheralIsEnabled(&motor->guard);
  float state_angle = motor->state.angle;
  float given_angle = motor->state.given_angle;
  float given_omega = motor->state.given_omega;
  int8_t direction = motor->direction;
  BspExitCritical(primask);

  float safe_angle = isfinite(state_angle) ? state_angle : 0.0f;
  float angle = isfinite(given_angle) ? given_angle : safe_angle;
  float omega = isfinite(given_omega) ? given_omega : 0.0f;
  if (!is_enabled)
  {
    angle = safe_angle;
    omega = 0.0f;
  }

  float dir = (direction < 0) ? -1.0f : 1.0f;
  DmMotorPackFloat(dir * angle, &tx_data[0]);
  DmMotorPackFloat(omega, &tx_data[4]);
}

/**
 * @brief 打包速度模式控制帧
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackVelocity(const DmMotor *motor, uint8_t tx_data[8])
{
  if (motor == NULL || tx_data == NULL)
  {
    return;
  }

  uint32_t primask = BspEnterCritical();
  bool is_enabled =
      motor->state.is_enabled && PeripheralIsEnabled(&motor->guard);
  float given_omega = motor->state.given_omega;
  int8_t direction = motor->direction;
  BspExitCritical(primask);

  float dir = (direction < 0) ? -1.0f : 1.0f;
  float omega = (!is_enabled || !isfinite(given_omega)) ? 0.0f : given_omega;
  DmMotorPackFloat(dir * omega, &tx_data[0]);
  memset(&tx_data[4], 0, 4);
}

/**
 * @brief 打包力位混控模式控制帧
 * @param motor 达妙电机对象指针
 * @param tx_data 输出数据缓冲区，长度8字节
 */
void DmMotorPackForcePosition(const DmMotor *motor, uint8_t tx_data[8])
{
  if (motor == NULL || tx_data == NULL)
  {
    return;
  }

  uint32_t primask = BspEnterCritical();
  bool is_enabled =
      motor->state.is_enabled && PeripheralIsEnabled(&motor->guard);
  float state_angle = motor->state.angle;
  float given_angle = motor->state.given_angle;
  uint16_t velocity_limit = motor->state.velocity_limit;
  uint16_t current_limit = motor->state.current_limit;
  int8_t direction = motor->direction;
  BspExitCritical(primask);

  float safe_angle = isfinite(state_angle) ? state_angle : 0.0f;
  float angle = isfinite(given_angle) ? given_angle : safe_angle;
  if (!is_enabled)
  {
    angle = safe_angle;
    velocity_limit = 0U;
    current_limit = 0U;
  }

  float dir = (direction < 0) ? -1.0f : 1.0f;
  DmMotorPackFloat(dir * angle, &tx_data[0]);
  tx_data[4] = (uint8_t)(velocity_limit & 0xFFU);
  tx_data[5] = (uint8_t)(velocity_limit >> 8);
  tx_data[6] = (uint8_t)(current_limit & 0xFFU);
  tx_data[7] = (uint8_t)(current_limit >> 8);
}

/**
 * @brief 使用默认重试周期初始化 DM 电机通用服务配置
 * @param config 配置结构体指针
 */
void DmMotorServiceConfigInit(DmMotorServiceConfig *config)
{
  if (config == NULL)
  {
    return;
  }
  config->probe_period_ms = 20U;
  config->safe_disable_period_ms = 20U;
  config->enable_retry_ms = 50U;
  config->clear_err_retry_ms = 100U;
}

/**
 * @brief 清空 DM 电机通用服务节流状态
 * @param tracker 状态结构体指针
 */
void DmMotorServiceReset(DmMotorServiceTracker *tracker)
{
  if (tracker == NULL)
  {
    return;
  }
  memset(tracker, 0, sizeof(*tracker));
}

/**
 * @brief 总线无关的 DM 电机单拍服务状态机（探测/清错/失能/使能/MIT 打包）
 * @note 在 Fault / Uninit / Probing / Offline / 非使能分支中均会清零 has_enable_tx，
 *       确保清错或重连恢复至 Disabled 后首拍立即发送 0xFC 使能帧。
 * @return true 表示当前处于闭环使能态且已生成有效 MIT 控制帧
 */
bool DmMotorServiceStep(DmMotor *motor, DmMotorServiceTracker *tracker,
                        const DmMotorServiceConfig *config, bool active,
                        bool clear_fault_req, float kp, float kd, float angle,
                        float omega_ff, float torque_ff, uint32_t now_ms,
                        uint32_t *tx_id_out, uint8_t tx_data_out[8],
                        bool *should_tx_out)
{
  if (should_tx_out != NULL)
  {
    *should_tx_out = false;
  }
  if (tx_id_out != NULL)
  {
    *tx_id_out = 0U;
  }
  if (motor == NULL || tracker == NULL || tx_data_out == NULL)
  {
    return false;
  }

  DmMotorServiceConfig default_cfg;
  const DmMotorServiceConfig *cfg = config;
  if (cfg == NULL)
  {
    DmMotorServiceConfigInit(&default_cfg);
    cfg = &default_cfg;
  }

  uint32_t tx_id = DmMotorTxId(motor);
  if (tx_id_out != NULL)
  {
    *tx_id_out = tx_id;
  }

  uint32_t primask = BspEnterCritical();
  PeripheralState state = motor->guard.state;
  BspExitCritical(primask);

  // 1. 故障态：按请求或重试周期发 0xFB 清错，禁止使能与力矩输出
  if (state == kPeripheralStateFault)
  {
    tracker->was_enabled = false;
    tracker->has_enable_tx = false;
    if (clear_fault_req || !tracker->has_clear_tx ||
        (uint32_t)(now_ms - tracker->last_clear_err_ms) >=
            cfg->clear_err_retry_ms)
    {
      tracker->last_clear_err_ms = now_ms;
      tracker->has_clear_tx = true;
      DmMotorPackClearError(motor, tx_data_out);
      if (should_tx_out != NULL)
      {
        *should_tx_out = true;
      }
    }
    return false;
  }

  // 2. 未初始化、握手自检或离线态：周期发 0xFD 唤醒反馈
  if (state == kPeripheralStateUninit || state == kPeripheralStateProbing ||
      state == kPeripheralStateOffline)
  {
    tracker->was_enabled = false;
    tracker->has_enable_tx = false;
    if (!tracker->has_probe_tx ||
        (uint32_t)(now_ms - tracker->last_probe_ms) >= cfg->probe_period_ms)
    {
      tracker->last_probe_ms = now_ms;
      tracker->has_probe_tx = true;
      DmMotorPackDisable(motor, tx_data_out);
      if (should_tx_out != NULL)
      {
        *should_tx_out = true;
      }
    }
    return false;
  }

  // 3. 安全失能或全局急停态：发 0xFD 退出电机模式并清零使能重试节流标记
  if (!active || PeripheralManagerIsEmergencyStopped())
  {
    if (tracker->was_enabled || PeripheralIsEnabled(&motor->guard) ||
        !tracker->has_disable_tx ||
        (uint32_t)(now_ms - tracker->last_disable_ms) >=
            cfg->safe_disable_period_ms)
    {
      tracker->last_disable_ms = now_ms;
      tracker->has_disable_tx = true;
      DmMotorPackDisable(motor, tx_data_out);
      if (should_tx_out != NULL)
      {
        *should_tx_out = true;
      }
    }
    tracker->was_enabled = false;
    tracker->has_enable_tx = false;
    return false;
  }

  // 4. 就绪待命态：首拍或超重试周期立即发 0xFC 使能
  if (state == kPeripheralStateDisabled)
  {
    tracker->was_enabled = false;
    if (!tracker->has_enable_tx ||
        (uint32_t)(now_ms - tracker->last_enable_ms) >= cfg->enable_retry_ms)
    {
      tracker->last_enable_ms = now_ms;
      tracker->has_enable_tx = true;
      DmMotorPackEnable(motor, tx_data_out);
      if (should_tx_out != NULL)
      {
        *should_tx_out = true;
      }
    }
    return false;
  }

  // 5. 闭环使能态：生成 MIT 控制帧
  if (state == kPeripheralStateEnabled)
  {
    float safe_kp = isfinite(kp) ? kp : 0.0f;
    float safe_kd = isfinite(kd) ? kd : 0.0f;
    float safe_angle = isfinite(angle) ? angle : 0.0f;
    float safe_omega = isfinite(omega_ff) ? omega_ff : 0.0f;
    float safe_torque = isfinite(torque_ff) ? torque_ff : 0.0f;

    primask = BspEnterCritical();
    motor->state.kp = safe_kp;
    motor->state.kd = safe_kd;
    BspExitCritical(primask);

    DmMotorSetMitTarget(motor, safe_angle, safe_omega, safe_torque);
    DmMotorPackMit(motor, tx_data_out);
    if (should_tx_out != NULL)
    {
      *should_tx_out = true;
    }
    tracker->was_enabled = true;
    return true;
  }

  return false;
}
