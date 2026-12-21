#include "dev_dji_motor.h"

#include <math.h>
#include <string.h>

#include "alg_conversion.h"
#include "bsp_critical.h"
#include "stm32h7xx_hal.h"

static bool DjiMotorGuardEnableHook(void *device_ptr)
{
  DjiMotor *motor = (DjiMotor *)device_ptr;
  if (motor == NULL)
  {
    return false;
  }
  uint32_t primask = BspEnterCritical();
  motor->state.is_enabled = true;
  BspExitCritical(primask);
  return true;
}

static void DjiMotorGuardDisableHook(void *device_ptr)
{
  DjiMotor *motor = (DjiMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  motor->state.is_enabled = false;
  motor->state.given_current = 0.0f;
  motor->state.ff_omega = 0.0f;
  motor->state.ff_accel = 0.0f;
  motor->state.ff_current = 0.0f;
  if (motor->ctrl_type == kDjiMotorCtrlLadrc)
  {
    LadrcReset(&motor->state.ladrc_loop);
  }
  else
  {
    PidReset(&motor->state.speed_loop);
    if (motor->type == kDjiMotorGm6020)
    {
      PidReset(&motor->state.position_loop);
    }
  }
  BspExitCritical(primask);
}

static void DjiMotorGuardResyncHook(void *device_ptr)
{
  DjiMotor *motor = (DjiMotor *)device_ptr;
  if (motor == NULL)
  {
    return;
  }
  // 离线恢复后防暴冲重同步：复位控制状态并保持失能待命，重置连续角度基准
  uint32_t primask = BspEnterCritical();
  motor->state.is_enabled = false;
  motor->state.given_current = 0.0f;
  motor->state.ff_omega = 0.0f;
  motor->state.ff_accel = 0.0f;
  motor->state.ff_current = 0.0f;
  motor->state.is_angle_initialized = false;
  motor->state.total_round = 0;
  if (motor->ctrl_type == kDjiMotorCtrlLadrc)
  {
    LadrcReset(&motor->state.ladrc_loop);
  }
  else
  {
    PidReset(&motor->state.speed_loop);
    if (motor->type == kDjiMotorGm6020)
    {
      PidReset(&motor->state.position_loop);
    }
  }
  BspExitCritical(primask);
}

static float DjiMotorCurrentLimitA(DjiMotorType type)
{
  switch (type)
  {
  case kDjiMotorM2006:
    return kDjiM2006MotorCurrentLimitA;
  case kDjiMotorM3508:
    return kDjiM3508MotorCurrentLimitA;
  case kDjiMotorGm6020:
    return kDjiGm6020MotorCurrentLimitA;
  default:
    return 0.0f;
  }
}

/**
 * @brief 计算GM6020位置环目标角度分支
 * @param motor DJI电机对象指针
 * @param position_feedback 连续位置反馈（rad）
 * @param omega_feedback 角速度反馈（rad/s）
 * @return 位置目标角度（rad）
 */
static float DjiMotorPositionReference(const DjiMotor *motor,
                                       float position_feedback,
                                       float omega_feedback)
{
  float dt = (motor->ctrl_type == kDjiMotorCtrlLadrc)
                 ? motor->state.ladrc_loop.sampling_time
                 : motor->state.position_loop.sampling_time;
  float candidate_angle = position_feedback + omega_feedback * dt;
  float turn_count = roundf((candidate_angle - motor->state.given_angle) /
                            (2.0f * (float)M_PI));
  return motor->state.given_angle + turn_count * 2.0f * (float)M_PI;
}

/**
 * @brief 获取指定DJI电机型号的默认 LADRC 控制增益估计 b0
 */
float DjiMotorDefaultB0(DjiMotorType type)
{
  switch (type)
  {
  case kDjiMotorM2006:
    return kDjiM2006DefaultB0;
  case kDjiMotorM3508:
    return kDjiM3508DefaultB0;
  case kDjiMotorGm6020:
    return kDjiGm6020DefaultB0;
  default:
    return 0.0f;
  }
}

/**
 * @brief 将DJI电机电流值从单位值转换为安培
 * @param type DJI电机类型
 * @param current_units 电流值（单位值）
 * @return 电流值（安培）
 */
float DjiMotorCurrentUnitsToAmperes(DjiMotorType type, int16_t current_units)
{
  switch (type)
  {
  case kDjiMotorM2006:
    return (float)current_units * kDjiM2006MotorCurrentLimitA /
           kDjiM2006MotorCurrentLimitU;
  case kDjiMotorM3508:
    return (float)current_units * kDjiM3508MotorCurrentLimitA /
           kDjiM3508MotorCurrentLimitU;
  case kDjiMotorGm6020:
    return (float)current_units * kDjiGm6020MotorCurrentLimitA /
           kDjiGm6020MotorCurrentLimitU;
  default:
    return 0.0f;
  }
}

/**
 * @brief 将DJI电机电流值从安培转换为单位值
 * @param type DJI电机类型
 * @param current_a 电流值（安培）
 * @return 电流值（单位值）
 */
int16_t DjiMotorCurrentAmperesToUnits(DjiMotorType type, float current_a)
{
  if (!isfinite(current_a))
  {
    return 0;
  }
  switch (type)
  {
  case kDjiMotorM2006:
    current_a = MathClamp(current_a, -kDjiM2006MotorCurrentLimitA,
                          kDjiM2006MotorCurrentLimitA);
    return (int16_t)(current_a * kDjiM2006MotorCurrentLimitU /
                     kDjiM2006MotorCurrentLimitA);
  case kDjiMotorM3508:
    current_a = MathClamp(current_a, -kDjiM3508MotorCurrentLimitA,
                          kDjiM3508MotorCurrentLimitA);
    return (int16_t)(current_a * kDjiM3508MotorCurrentLimitU /
                     kDjiM3508MotorCurrentLimitA);
  case kDjiMotorGm6020:
    current_a = MathClamp(current_a, -kDjiGm6020MotorCurrentLimitA,
                          kDjiGm6020MotorCurrentLimitA);
    return (int16_t)(current_a * kDjiGm6020MotorCurrentLimitU /
                     kDjiGm6020MotorCurrentLimitA);
  default:
    return 0;
  }
}

/**
 * @brief 初始化DJI电机对象，配置PID控制器和初始状态
 * @param motor DJI电机结构体指针
 * @param type DJI电机类型
 * @param mode DJI电机控制模式
 * @param speed_pid_config 速度环PID配置结构体指针
 * @param position_pid_config 位置环PID配置结构体指针
 */
void DjiMotorInit(DjiMotor *motor, DjiMotorType type, DjiMotorMode mode,
                  PidConfig *speed_pid_config, PidConfig *position_pid_config)
{
  if (motor == NULL || speed_pid_config == NULL)
  {
    return;
  }

  memset(motor, 0, sizeof(*motor));
  PidInit(&motor->state.speed_loop, speed_pid_config);

  motor->state.is_enabled = false;
  motor->type = type;
  motor->ctrl_type = kDjiMotorCtrlPid;
  motor->direction = 1;
  if (type == kDjiMotorGm6020 && mode == kDjiMotorModePosition &&
      position_pid_config != NULL)
  {
    PidInit(&motor->state.position_loop, position_pid_config);
    motor->mode = kDjiMotorModePosition;
  }
  else
  {
    motor->mode = kDjiMotorModeSpeed;
  }

  PeripheralOps ops = {
      .on_enable = DjiMotorGuardEnableHook,
      .on_disable = DjiMotorGuardDisableHook,
      .on_offline = DjiMotorGuardDisableHook,
      .on_resync = DjiMotorGuardResyncHook,
      .on_clear_fault = NULL,
      .on_reconnect_probe = NULL,
  };
  PeripheralGuardInit(&motor->guard, "dji_motor", kPeripheralTypeMotorDji,
                      kPeripheralDefaultTimeoutMotorMs, motor, &ops);
}

/**
 * @brief 使用 ZOH 离散 LADRC 初始化 DJI 电机（GM6020/M2006/M3508）
 * @note 速度模式自动采用 1 阶 LADRC，位置模式自动采用 2 阶 LADRC
 */
bool DjiMotorInitLadrc(DjiMotor *motor, DjiMotorType type, DjiMotorMode mode,
                       const DjiMotorLadrcConfig *config)
{
  if (motor == NULL || config == NULL || config->period_ms == 0U ||
      (type != kDjiMotorM2006 && type != kDjiMotorM3508 &&
       type != kDjiMotorGm6020) ||
      (mode != kDjiMotorModeSpeed && mode != kDjiMotorModePosition))
  {
    return false;
  }

  float output_max = DjiMotorCurrentLimitA(type);
  float b0 = (isfinite(config->b0) && config->b0 > 0.0f)
                 ? config->b0
                 : DjiMotorDefaultB0(type);
  float dt = (float)config->period_ms * 0.001f;
  LadrcOrder order =
      (mode == kDjiMotorModePosition) ? kLadrcOrder2nd : kLadrcOrder1st;

  LadrcConfig ladrc_cfg;
  LadrcConfigInit(&ladrc_cfg, order, config->omega_0, config->omega_c, b0, dt,
                  output_max);

  memset(motor, 0, sizeof(*motor));
  if (!LadrcInit(&motor->state.ladrc_loop, &ladrc_cfg))
  {
    return false;
  }

  motor->state.is_enabled = false;
  motor->type = type;
  motor->mode = mode;
  motor->ctrl_type = kDjiMotorCtrlLadrc;
  motor->direction = 1;

  PeripheralOps ops = {
      .on_enable = DjiMotorGuardEnableHook,
      .on_disable = DjiMotorGuardDisableHook,
      .on_offline = DjiMotorGuardDisableHook,
      .on_resync = DjiMotorGuardResyncHook,
      .on_clear_fault = NULL,
      .on_reconnect_probe = NULL,
  };
  PeripheralGuardInit(&motor->guard, "dji_motor", kPeripheralTypeMotorDji,
                      kPeripheralDefaultTimeoutMotorMs, motor, &ops);
  return true;
}

/**
 * @brief 请求使能DJI电机闭环控制输出
 * @param motor DJI电机结构体指针
 * @return true 使能成功; false 处于离线或未就绪态，拒绝使能
 */
bool DjiMotorEnable(DjiMotor *motor)
{
  if (motor == NULL)
  {
    return false;
  }
  return PeripheralGuardEnable(&motor->guard);
}

/**
 * @brief 失能DJI电机并清零输出与积分
 * @param motor DJI电机结构体指针
 */
void DjiMotorDisable(DjiMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  (void)PeripheralGuardDisable(&motor->guard);
}

/**
 * @brief 设置DJI电机方向标志（+1 正向，-1 反向）
 * @param motor DJI电机结构体指针
 * @param direction 方向标志（>=0 视为 +1，<0 视为 -1）
 */
void DjiMotorSetDirection(DjiMotor *motor, int8_t direction)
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
    motor->state.is_angle_initialized = false;
    motor->state.total_round = 0;
  }
  BspExitCritical(primask);
}

/**
 * @brief 获取DJI电机反馈状态的原子快照（线程/ISR安全）
 * @param motor DJI电机对象指针
 * @param out 输出快照指针
 * @return true 读取成功; false 参数为空
 */
bool DjiMotorGetSnapshot(const DjiMotor *motor, DjiMotorSnapshot *out)
{
  if (motor == NULL || out == NULL)
  {
    return false;
  }
  uint32_t primask = BspEnterCritical();
  out->angle = motor->state.angle;
  out->continuous_angle = motor->state.continuous_angle;
  out->total_round = motor->state.total_round;
  out->omega = motor->state.omega;
  out->current = motor->state.current;
  out->temperature = motor->state.temperature;
  out->is_angle_initialized = motor->state.is_angle_initialized;
  out->is_enabled = motor->state.is_enabled;
  out->guard_state = motor->guard.state;
  BspExitCritical(primask);
  return true;
}

/**
 * @brief 设置GM6020可选双级前馈（速度前馈 + 电流/加速度前馈）
 * @param motor DJI电机结构体指针
 * @param ff_omega 速度前馈（rad/s），不启用传 0.0f
 * @param ff_current 电流前馈（A），不启用传 0.0f
 */
void DjiMotorSetFeedforward(DjiMotor *motor, float ff_omega, float ff_current)
{
  if (motor == NULL)
  {
    return;
  }
  if (motor->ctrl_type != kDjiMotorCtrlLadrc && motor->type != kDjiMotorGm6020)
  {
    motor->state.ff_omega = 0.0f;
    motor->state.ff_accel = 0.0f;
    motor->state.ff_current = 0.0f;
    return;
  }
  motor->state.ff_omega = isfinite(ff_omega) ? ff_omega : 0.0f;
  motor->state.ff_accel = 0.0f;
  motor->state.ff_current = isfinite(ff_current) ? ff_current : 0.0f;
}

/**
 * @brief 设置 DJI 电机 LADRC 双语义前馈（区分参考加速度前馈与扰动抵消前馈）
 * @param motor DJI电机结构体指针
 * @param ref_dot 2阶位置环参考速度前馈（rad/s，1阶速度模式传 0.0f）
 * @param ref_ddot 参考加速度前馈（rad/s²，进入 u0 且保留在 LESO u_prev 中）
 * @param ff_dist_current 扰动抵消前馈电流（重力/摩擦等，A，从 LESO u_prev 剔除）
 */
void DjiMotorSetLadrcFeedforward(DjiMotor *motor, float ref_dot, float ref_ddot,
                                 float ff_dist_current)
{
  if (motor == NULL)
  {
    return;
  }
  if (motor->ctrl_type != kDjiMotorCtrlLadrc)
  {
    motor->state.ff_omega = 0.0f;
    motor->state.ff_accel = 0.0f;
    motor->state.ff_current = 0.0f;
    return;
  }
  motor->state.ff_omega = isfinite(ref_dot) ? ref_dot : 0.0f;
  motor->state.ff_accel = isfinite(ref_ddot) ? ref_ddot : 0.0f;
  motor->state.ff_current = isfinite(ff_dist_current) ? ff_dist_current : 0.0f;
}

/**
 * @brief 运行期更新 DJI 电机 LADRC 带宽参数 (omega_0, omega_c)
 */
bool DjiMotorSetLadrcBandwidth(DjiMotor *motor, float omega_0, float omega_c)
{
  if (motor == NULL || motor->ctrl_type != kDjiMotorCtrlLadrc)
  {
    return false;
  }
  return LadrcSetBandwidth(&motor->state.ladrc_loop, omega_0, omega_c);
}

/**
 * @brief 运行期更新 DJI 电机 LADRC 控制增益估计 b0
 */
bool DjiMotorSetLadrcB0(DjiMotor *motor, float b0)
{
  if (motor == NULL || motor->ctrl_type != kDjiMotorCtrlLadrc)
  {
    return false;
  }
  return LadrcSetB0(&motor->state.ladrc_loop, b0);
}

/**
 * @brief 按任务周期（ms）更新 DJI 电机 LADRC 步长 h 并重算 ZOH 增益
 */
bool DjiMotorSetLadrcPeriodMs(DjiMotor *motor, uint32_t period_ms)
{
  if (motor == NULL || motor->ctrl_type != kDjiMotorCtrlLadrc)
  {
    return false;
  }
  return LadrcSetPeriodMs(&motor->state.ladrc_loop, period_ms);
}

/**
 * @brief 通用任务周期回调适配器（供 AppTaskBindPeriod 绑定）
 */
void DjiMotorLadrcPeriodCallback(void *context, uint32_t period_ms)
{
  (void)DjiMotorSetLadrcPeriodMs((DjiMotor *)context, period_ms);
}

/**
 * @brief 外部限幅/功率分配后回灌实际执行电流，防止积分或 LESO 饱和
 */
void DjiMotorTrackOutput(DjiMotor *motor, float executed_current_a)
{
  if (motor == NULL || !isfinite(executed_current_a))
  {
    return;
  }
  if (motor->ctrl_type == kDjiMotorCtrlLadrc)
  {
    LadrcTrackTotalOutput(&motor->state.ladrc_loop, executed_current_a);
  }
  else if (motor->state.speed_loop.is_antiwindup_enabled)
  {
    PidTrackOutput(&motor->state.speed_loop,
                   executed_current_a - motor->state.given_current,
                   motor->state.speed_loop.inv_dt);
  }
}

/**
 * @brief 更新DJI电机状态，从CAN接收数据解析角度、角速度、电流和温度
 * @param motor DJI电机结构体指针
 * @param rx_data 接收数据缓冲区指针
 */
void DjiMotorUpdate(DjiMotor *motor, uint8_t *rx_data)
{
  if (rx_data == NULL || motor == NULL)
  {
    return;
  }

  uint16_t encoder = (uint16_t)(((uint16_t)rx_data[0] << 8) | rx_data[1]);
  int16_t rpm = (int16_t)(((uint16_t)rx_data[2] << 8) | rx_data[3]);
  int16_t current_units = (int16_t)(((uint16_t)rx_data[4] << 8) | rx_data[5]);
  uint8_t temp_raw = rx_data[6];

  uint32_t primask = BspEnterCritical();
  int8_t direction = motor->direction;
  DjiMotorType type = motor->type;
  BspExitCritical(primask);

  float dir = (direction < 0) ? -1.0f : 1.0f;
  float raw_angle = EncoderToRadian(encoder);
  float angle =
      (dir < 0.0f && raw_angle > 0.0f) ? (2.0f * (float)M_PI - raw_angle) : raw_angle;
  float omega = dir * RpmToRadS((float)rpm);
  float current = dir * DjiMotorCurrentUnitsToAmperes(type, current_units);
  bool has_temp = (type == kDjiMotorM3508 || type == kDjiMotorGm6020);
  bool do_unwrap = (type == kDjiMotorM2006 || type == kDjiMotorM3508 ||
                    type == kDjiMotorGm6020);

  // 先刷新外设心跳喂狗，若刚从离线态恢复则先触发 on_resync 重置连续角展开基准
  PeripheralGuardFeed(&motor->guard, HAL_GetTick());

  primask = BspEnterCritical();
  motor->state.angle = angle;
  motor->state.omega = omega;
  if (do_unwrap)
  {
    if (!motor->state.is_angle_initialized)
    {
      motor->state.total_round = 0;
      motor->state.last_angle = angle;
      motor->state.continuous_angle = angle;
      motor->state.is_angle_initialized = true;
    }
    else
    {
      float delta = angle - motor->state.last_angle;
      if (delta > (float)M_PI)
      {
        motor->state.total_round--;
      }
      else if (delta < -(float)M_PI)
      {
        motor->state.total_round++;
      }
      motor->state.last_angle = angle;
      motor->state.continuous_angle =
          (float)((double)motor->state.total_round * (2.0 * (double)M_PI) +
                  (double)angle);
    }
  }
  motor->state.current = current;
  if (has_temp)
  {
    motor->state.temperature = (float)temp_raw;
  }
  BspExitCritical(primask);
}

/**
 * @brief 根据控制模式计算DJI电机目标电流（级联PID控制）
 * @param motor DJI电机结构体指针
 */
void DjiMotorCurrentCalculate(DjiMotor *motor)
{
  if (motor == NULL)
  {
    return;
  }
  DjiMotorSnapshot snap;
  if (!DjiMotorGetSnapshot(motor, &snap))
  {
    return;
  }
  DjiMotorCurrentCalculateWithFeedback(motor, snap.continuous_angle, snap.omega);
}

/**
 * @brief 根据指定反馈计算目标电流，供反馈滤波链调用
 * @param motor DJI电机结构体指针
 * @param position_feedback 位置反馈，GM6020使用连续角度（rad）
 * @param omega_feedback 角速度反馈（rad/s）
 */
void DjiMotorCurrentCalculateWithFeedback(DjiMotor *motor,
                                          float position_feedback,
                                          float omega_feedback)
{
  if (motor == NULL)
  {
    return;
  }
  if (!motor->state.is_enabled || !PeripheralIsEnabled(&motor->guard))
  {
    motor->state.given_current = 0.0f;
    return;
  }

  float ff_omega =
      isfinite(motor->state.ff_omega) ? motor->state.ff_omega : 0.0f;
  float ff_accel =
      isfinite(motor->state.ff_accel) ? motor->state.ff_accel : 0.0f;
  float ff_current =
      isfinite(motor->state.ff_current) ? motor->state.ff_current : 0.0f;

  if (motor->ctrl_type == kDjiMotorCtrlLadrc)
  {
    if (motor->mode == kDjiMotorModeSpeed)
    {
      motor->state.given_current =
          LadrcCalculateFull(&motor->state.ladrc_loop, motor->state.given_omega,
                             ff_accel, 0.0f, ff_current, omega_feedback);
    }
    else if (motor->mode == kDjiMotorModePosition)
    {
      float position_reference =
          (motor->type == kDjiMotorGm6020)
              ? DjiMotorPositionReference(motor, position_feedback,
                                          omega_feedback)
              : motor->state.given_angle;
      motor->state.given_current =
          LadrcCalculateFull(&motor->state.ladrc_loop, position_reference,
                             ff_omega, ff_accel, ff_current, position_feedback);
    }
    else
    {
      motor->state.given_current = 0.0f;
    }

    float current_limit = DjiMotorCurrentLimitA(motor->type);
    if (current_limit > 0.0f)
    {
      float unclamped = motor->state.given_current;
      motor->state.given_current = MathClamp(motor->state.given_current,
                                             -current_limit, current_limit);
      if (motor->state.given_current != unclamped)
      {
        LadrcTrackTotalOutput(&motor->state.ladrc_loop,
                              motor->state.given_current);
      }
    }
    return;
  }

  switch (motor->mode)
  {
  case kDjiMotorModeSpeed:
  {
    motor->state.given_current = PidCalculate(
        &motor->state.speed_loop, motor->state.given_omega, omega_feedback);
    break;
  }
  case kDjiMotorModePosition:
  {
    if (motor->type != kDjiMotorGm6020)
    {
      motor->state.given_current = 0.0f;
      break;
    }
    float position_reference = DjiMotorPositionReference(
        motor, position_feedback, omega_feedback);

    motor->state.given_omega =
        PidCalculate(&motor->state.position_loop, position_reference,
                     position_feedback) +
        ff_omega;
    float raw_current =
        PidCalculate(&motor->state.speed_loop, motor->state.given_omega,
                     omega_feedback) +
        ff_current;
    motor->state.given_current = raw_current;
    break;
  }
  default:
  {
    motor->state.given_current = 0.0f;
    break;
  }
  }

  float current_limit = DjiMotorCurrentLimitA(motor->type);
  if (current_limit > 0.0f)
  {
    float unclamped = motor->state.given_current;
    motor->state.given_current = MathClamp(motor->state.given_current,
                                           -current_limit, current_limit);
    if (motor->state.speed_loop.is_antiwindup_enabled &&
        motor->state.given_current != unclamped)
    {
      PidTrackOutput(&motor->state.speed_loop,
                     motor->state.given_current - unclamped,
                     motor->state.speed_loop.inv_dt);
    }
  }
}

/**
 * @brief 按DJI指令组ID封装四路电流，未分配或未使能的通道为零
 * @param motors 电机对象指针数组
 * @param motor_count 电机数量，最多四个
 * @param tx_id 指令组CAN ID，GM6020使用0x1FE/0x2FE
 * @param tx_data 八字节发送缓冲区
 */
void DjiMotorPackCurrentGroup(DjiMotor *const motors[], uint8_t motor_count,
                               uint32_t tx_id, uint8_t tx_data[8])
{
  if (tx_data == NULL)
  {
    return;
  }
  memset(tx_data, 0, 8U);
  if (motors == NULL)
  {
    return;
  }
  for (uint8_t i = 0; i < motor_count && i < 4U; i++)
  {
    DjiMotor *motor = motors[i];
    if (motor == NULL || !motor->state.is_enabled ||
        !PeripheralIsEnabled(&motor->guard))
    {
      continue;
    }
    uint32_t first_id;
    uint32_t last_id;
    if (motor->type == kDjiMotorGm6020 &&
        (tx_id == 0x1FEU || tx_id == 0x2FEU))
    {
      first_id = tx_id == 0x1FEU ? 0x205U : 0x209U;
      last_id = tx_id == 0x1FEU ? 0x208U : 0x20BU;
    }
    else if ((motor->type == kDjiMotorM2006 ||
              motor->type == kDjiMotorM3508) &&
             (tx_id == 0x200U || tx_id == 0x1FFU))
    {
      first_id = tx_id == 0x200U ? 0x201U : 0x205U;
      last_id = first_id + 3U;
    }
    else
    {
      continue;
    }
    if (motor->state.id < first_id || motor->state.id > last_id)
    {
      continue;
    }
    uint32_t slot = motor->state.id - first_id;
    float dir = (motor->direction < 0) ? -1.0f : 1.0f;
    uint16_t current = (uint16_t)DjiMotorCurrentAmperesToUnits(
        motor->type, dir * motor->state.given_current);
    tx_data[2U * slot] = (uint8_t)(current >> 8);
    tx_data[2U * slot + 1U] = (uint8_t)current;
  }
}
