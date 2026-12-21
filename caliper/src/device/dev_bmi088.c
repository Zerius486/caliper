#include "dev_bmi088.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "cmsis_os2.h"

static void Bmi088DelayMs(uint32_t ms)
{
  if (ms == 0U)
  {
    return;
  }
  if (osKernelGetState() == osKernelRunning)
  {
    (void)osDelay(ms);
  }
  else
  {
    HAL_Delay(ms);
  }
}

enum
{
  kBmi088SpiReadMask = 0x80U,
  kBmi088SpiDummyData = 0x55U,
  kBmi088SpiTimeoutMs = 2U,
  kBmi088LongDelayMs = 80U,
  kBmi088ComWaitMs = 1U,
  kBmi088AccelConfigCount = 6U,
  kBmi088GyroConfigCount = 6U,
};

enum
{
  kBmi088AccelChipIdReg = 0x00U,
  kBmi088AccelChipIdValue = 0x1EU,
  kBmi088AccelXoutLReg = 0x12U,
  kBmi088TempMReg = 0x22U,
  kBmi088AccelConfigReg = 0x40U,
  kBmi088AccelRangeReg = 0x41U,
  kBmi088Int1IoCtrlReg = 0x53U,
  kBmi088IntMapDataReg = 0x58U,
  kBmi088AccelPowerConfigReg = 0x7CU,
  kBmi088AccelPowerCtrlReg = 0x7DU,
  kBmi088AccelSoftResetReg = 0x7EU,
};

enum
{
  kBmi088GyroChipIdReg = 0x00U,
  kBmi088GyroChipIdValue = 0x0FU,
  kBmi088GyroXoutLReg = 0x02U,
  kBmi088GyroRangeReg = 0x0FU,
  kBmi088GyroBandwidthReg = 0x10U,
  kBmi088GyroPowerModeReg = 0x11U,
  kBmi088GyroSoftResetReg = 0x14U,
  kBmi088GyroCtrlReg = 0x15U,
  kBmi088GyroIntIoConfigReg = 0x16U,
  kBmi088GyroIntIoMapReg = 0x18U,
};

enum
{
  kBmi088AccelPowerOn = 0x04U,
  kBmi088AccelPowerActive = 0x00U,
  kBmi088AccelConfigNormal1600Hz = 0x8CU,
  kBmi088AccelRange6gConfig = 0x01U,
  kBmi088AccelInt1DrdyLowPushPull = 0x08U,
  kBmi088AccelMapDrdyToInt1 = 0x04U,
  kBmi088AccelSoftReset = 0xB6U,
  kBmi088GyroRange2000DpsConfig = 0x00U,
  kBmi088GyroBandwidth2000Hz230Hz = 0x81U,
  kBmi088GyroNormalMode = 0x00U,
  kBmi088GyroDataReadyOn = 0x80U,
  kBmi088GyroInt3LowPushPull = 0x00U,
  kBmi088GyroMapDrdyToInt3 = 0x01U,
  kBmi088GyroSoftReset = 0xB6U,
};

static const float kBmi088TempFactor = 0.125f;
static const float kBmi088TempOffset = 23.0f;
static const float kBmi088AccelSensitivity6g = 0.00179443359375f;
static const float kBmi088GyroSensitivity2000Dps = 0.0010652644360316953f;
static const float kBmi088DefaultGravity = 9.81f;
static const float kBmi088DefaultMotionAccelLpf = 0.0085f;
static const float kBmi088DefaultGNormMotionThreshold = 0.5f;
static const float kBmi088DefaultGyroMotionThreshold = 0.15f;
static const uint16_t kBmi088DefaultTempReadDivider = 50U;
static const float kBmi088DefaultHeaterWarmupTolC = 1.5f;
static const uint32_t kBmi088DefaultZuptWindowMs = 300U;
static const float kBmi088DefaultZuptGyroThreshold = 0.03f;
static const float kBmi088DefaultZuptAccelThreshold = 0.25f;
static const float kBmi088DefaultZuptR = 1.0e-4f;

typedef struct
{
  uint8_t reg;        // 寄存器地址
  uint8_t value;      // 目标配置值
  Bmi088Status error; // 配置失败时返回的错误码
} Bmi088RegisterConfig;

// 放置于 0 等待周期的 DTCMRAM，加速 1 kHz IMU 与 EKF 矩阵运算
#if defined(__arm__) || defined(__thumb__)
Bmi088Object g_bmi088 __attribute__((section(".dtcmram"))) = {0};
#else
Bmi088Object g_bmi088 = {0};
#endif

static const Bmi088RegisterConfig kBmi088AccelConfig[kBmi088AccelConfigCount] =
    {
        {kBmi088AccelPowerCtrlReg, kBmi088AccelPowerOn,
         kBmi088AccelPowerControlError},
        {kBmi088AccelPowerConfigReg, kBmi088AccelPowerActive,
         kBmi088AccelPowerConfigError},
        {kBmi088AccelConfigReg, kBmi088AccelConfigNormal1600Hz,
         kBmi088AccelConfigError},
        {kBmi088AccelRangeReg, kBmi088AccelRange6gConfig,
         kBmi088AccelRangeError},
        {kBmi088Int1IoCtrlReg, kBmi088AccelInt1DrdyLowPushPull,
         kBmi088AccelIntConfigError},
        {kBmi088IntMapDataReg, kBmi088AccelMapDrdyToInt1,
         kBmi088AccelIntMapError},
};

static const Bmi088RegisterConfig kBmi088GyroConfig[kBmi088GyroConfigCount] = {
    {kBmi088GyroRangeReg, kBmi088GyroRange2000DpsConfig, kBmi088GyroRangeError},
    {kBmi088GyroBandwidthReg, kBmi088GyroBandwidth2000Hz230Hz,
     kBmi088GyroBandwidthError},
    {kBmi088GyroPowerModeReg, kBmi088GyroNormalMode, kBmi088GyroPowerModeError},
    {kBmi088GyroCtrlReg, kBmi088GyroDataReadyOn, kBmi088GyroDataReadyError},
    {kBmi088GyroIntIoConfigReg, kBmi088GyroInt3LowPushPull,
     kBmi088GyroIntConfigError},
    {kBmi088GyroIntIoMapReg, kBmi088GyroMapDrdyToInt3, kBmi088GyroIntMapError},
};

/**
 * @brief 初始化BMI088 IMU默认配置
 * @param config IMU配置结构体指针
 * @param dt EKF采样周期（s）
 */
void Bmi088ImuConfigInit(Bmi088ImuConfig *config, float dt)
{
  if (config == NULL)
  {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->dt = dt;
  config->gravity = kBmi088DefaultGravity;
  config->calibration_sample_delay_ms = 1U;
  config->is_init_euler_from_accel_enabled = true;
  config->init_euler_sample_count = 100U;
  config->init_euler_sample_delay_ms = 1U;
  config->motion_accel_lpf = kBmi088DefaultMotionAccelLpf;
  config->lever_arm_diff_lpf = 0.02f;
  config->g_norm_motion_threshold = kBmi088DefaultGNormMotionThreshold;
  config->gyro_motion_threshold = kBmi088DefaultGyroMotionThreshold;
  config->temp_read_divider = kBmi088DefaultTempReadDivider;
  config->heater_warmup_timeout_ms = 0U;
  config->heater_warmup_tolerance_c = kBmi088DefaultHeaterWarmupTolC;
  config->is_zupt_enabled = true;
  config->zupt_window_ms = kBmi088DefaultZuptWindowMs;
  config->zupt_gyro_threshold = kBmi088DefaultZuptGyroThreshold;
  config->zupt_accel_threshold = kBmi088DefaultZuptAccelThreshold;
  config->zupt_r = kBmi088DefaultZuptR;
}

static void Bmi088GuardDisableHook(void *device_ptr)
{
  Bmi088Object *bmi088 = (Bmi088Object *)device_ptr;
  if (bmi088 != NULL)
  {
    Bmi088HeaterDisable(bmi088);
  }
}

static void Bmi088SetCs(const Bmi088Object *bmi088, bool is_accel,
                        GPIO_PinState state)
{
  GPIO_TypeDef *port = is_accel ? bmi088->cs_pins.accel_cs_port
                                : bmi088->cs_pins.gyro_cs_port;
  uint16_t pin =
      is_accel ? bmi088->cs_pins.accel_cs_pin : bmi088->cs_pins.gyro_cs_pin;
  HAL_GPIO_WritePin(port, pin, state);
}

static bool Bmi088WriteReg(const Bmi088Object *bmi088, bool is_accel,
                           uint8_t reg, uint8_t data)
{
  uint8_t tx_data[2] = {reg, data};
  uint8_t rx_data[2] = {0};
  Bmi088SetCs(bmi088, is_accel, GPIO_PIN_RESET);
  bool ok = SpiTransmitReceiveBlocking(bmi088->hspi, tx_data, rx_data,
                                       sizeof(tx_data),
                                       kBmi088SpiTimeoutMs) == HAL_OK;
  Bmi088SetCs(bmi088, is_accel, GPIO_PIN_SET);
  return ok;
}

static bool Bmi088ReadRegs(const Bmi088Object *bmi088, bool is_accel,
                           uint8_t reg, uint8_t *data, uint8_t length)
{
  uint8_t header_len = is_accel ? 2U : 1U;
  if (data == NULL || length == 0U ||
      (uint16_t)header_len + (uint16_t)length > 16U)
  {
    return false;
  }

  uint8_t tx_data[16];
  uint8_t rx_data[16] = {0};
  uint16_t total_len = (uint16_t)header_len + (uint16_t)length;
  tx_data[0] = (uint8_t)(reg | kBmi088SpiReadMask);
  memset(&tx_data[1], kBmi088SpiDummyData, (size_t)(total_len - 1U));

  Bmi088SetCs(bmi088, is_accel, GPIO_PIN_RESET);
  bool ok = SpiTransmitReceiveBlocking(bmi088->hspi, tx_data, rx_data,
                                       total_len, kBmi088SpiTimeoutMs) == HAL_OK;
  Bmi088SetCs(bmi088, is_accel, GPIO_PIN_SET);
  if (!ok)
  {
    return false;
  }
  memcpy(data, &rx_data[header_len], length);
  return true;
}

static uint8_t Bmi088ReadReg(const Bmi088Object *bmi088, bool is_accel,
                             uint8_t reg)
{
  uint8_t value = 0U;
  return Bmi088ReadRegs(bmi088, is_accel, reg, &value, 1U) ? value : 0U;
}

static Bmi088Status Bmi088InitSensor(const Bmi088Object *bmi088, bool is_accel,
                                     uint8_t chip_id_reg, uint8_t chip_id_val,
                                     uint8_t reset_reg, uint8_t reset_val,
                                     const Bmi088RegisterConfig *configs,
                                     uint8_t config_count)
{
  (void)Bmi088ReadReg(bmi088, is_accel, chip_id_reg);
  Bmi088DelayMs(kBmi088ComWaitMs);
  (void)Bmi088ReadReg(bmi088, is_accel, chip_id_reg);
  Bmi088DelayMs(kBmi088ComWaitMs);

  (void)Bmi088WriteReg(bmi088, is_accel, reset_reg, reset_val);
  Bmi088DelayMs(kBmi088LongDelayMs);

  (void)Bmi088ReadReg(bmi088, is_accel, chip_id_reg);
  Bmi088DelayMs(kBmi088ComWaitMs);
  uint8_t chip_id = Bmi088ReadReg(bmi088, is_accel, chip_id_reg);
  Bmi088DelayMs(kBmi088ComWaitMs);
  if (chip_id != chip_id_val)
  {
    return kBmi088NoSensor;
  }

  for (uint8_t i = 0; i < config_count; i++)
  {
    (void)Bmi088WriteReg(bmi088, is_accel, configs[i].reg, configs[i].value);
    Bmi088DelayMs(kBmi088ComWaitMs);
    if (Bmi088ReadReg(bmi088, is_accel, configs[i].reg) != configs[i].value)
    {
      return configs[i].error;
    }
  }

  return kBmi088NoError;
}

/**
 * @brief 将低字节和高字节合成为int16_t
 * @param low 低字节
 * @param high 高字节
 * @return 合成后的有符号整数
 */
static int16_t Bmi088BytesToInt16(uint8_t low, uint8_t high)
{
  return (int16_t)((uint16_t)low | ((uint16_t)high << 8));
}

/**
 * @brief 计算三维向量模长
 * @param vector 三维向量
 * @return 向量模长
 */
static float Bmi088VectorNorm3(const float vector[3])
{
  return sqrtf(vector[0] * vector[0] + vector[1] * vector[1] +
               vector[2] * vector[2]);
}

static void Bmi088Mat3MulVec(const float m[9], const float in[3], float out[3])
{
  float temp[3];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    temp[r] =
        m[r * 3U + 0U] * in[0] + m[r * 3U + 1U] * in[1] + m[r * 3U + 2U] * in[2];
  }
  memcpy(out, temp, sizeof(temp));
}

static void Bmi088Mat3TransMulVec(const float m[9], const float in[3],
                                   float out[3])
{
  float temp[3];
  for (uint8_t c = 0U; c < 3U; ++c)
  {
    temp[c] = m[0U * 3U + c] * in[0] + m[1U * 3U + c] * in[1] +
              m[2U * 3U + c] * in[2];
  }
  memcpy(out, temp, sizeof(temp));
}

static void Bmi088BuildRotationMatrixFromQuat(Quaternion q, float r[9])
{
  float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  if (n2 < 1.0e-12f)
  {
    q = (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  }
  else
  {
    q = QuaternionNormalize(q);
  }
  const float w = q.w, x = q.x, y = q.y, z = q.z;
  r[0] = 1.0f - 2.0f * (y * y + z * z);
  r[1] = 2.0f * (x * y - w * z);
  r[2] = 2.0f * (x * z + w * y);
  r[3] = 2.0f * (x * y + w * z);
  r[4] = 1.0f - 2.0f * (x * x + z * z);
  r[5] = 2.0f * (y * z - w * x);
  r[6] = 2.0f * (x * z - w * y);
  r[7] = 2.0f * (y * z + w * x);
  r[8] = 1.0f - 2.0f * (x * x + y * y);
}

/**
 * @brief 读取加速度计原始数据
 * @param bmi088 BMI088对象指针
 */
static bool Bmi088ReadRawAccel(Bmi088Object *bmi088)
{
  uint8_t data[6] = {0};
  if (!Bmi088ReadRegs(bmi088, true, kBmi088AccelXoutLReg, data, sizeof(data)))
  {
    return false;
  }
  bmi088->raw.accel[0] = Bmi088BytesToInt16(data[0], data[1]);
  bmi088->raw.accel[1] = Bmi088BytesToInt16(data[2], data[3]);
  bmi088->raw.accel[2] = Bmi088BytesToInt16(data[4], data[5]);
  return true;
}

/**
 * @brief 读取陀螺仪原始数据
 * @param bmi088 BMI088对象指针
 */
static bool Bmi088ReadRawGyro(Bmi088Object *bmi088)
{
  uint8_t data[8] = {0};
  if (!Bmi088ReadRegs(bmi088, false, kBmi088GyroChipIdReg, data, sizeof(data)) ||
      data[0] != kBmi088GyroChipIdValue)
  {
    return false;
  }

  bmi088->raw.gyro[0] = Bmi088BytesToInt16(data[2], data[3]);
  bmi088->raw.gyro[1] = Bmi088BytesToInt16(data[4], data[5]);
  bmi088->raw.gyro[2] = Bmi088BytesToInt16(data[6], data[7]);
  return true;
}

/**
 * @brief 读取温度原始数据
 * @param bmi088 BMI088对象指针
 */
static bool Bmi088ReadRawTemperature(Bmi088Object *bmi088)
{
  uint8_t data[2] = {0};
  int16_t temperature = 0;

  if (!Bmi088ReadRegs(bmi088, true, kBmi088TempMReg, data, sizeof(data)))
  {
    return false;
  }
  temperature = (int16_t)(((uint16_t)data[0] << 3) | ((uint16_t)data[1] >> 5));
  if (temperature > 1023)
  {
    temperature -= 2048;
  }
  bmi088->raw.temperature = temperature;
  return true;
}

/**
 * @brief 将BMI088原始数据转换为物理量
 * @param bmi088 BMI088对象指针
 */
static void Bmi088UpdateScaledData(Bmi088Object *bmi088)
{
  for (uint8_t i = 0; i < 3U; i++)
  {
    bmi088->accel[i] =
        bmi088->accel_sensitivity * bmi088->accel_scale * bmi088->raw.accel[i];
    bmi088->gyro[i] =
        bmi088->gyro_sensitivity * bmi088->raw.gyro[i] - bmi088->gyro_offset[i];
  }
  bmi088->temperature =
      bmi088->raw.temperature * kBmi088TempFactor + kBmi088TempOffset;
}

/**
 * @brief 更新安装误差修正后的IMU数据
 * @param bmi088 BMI088对象指针
 */
static void Bmi088UpdateCorrectedData(Bmi088Object *bmi088)
{
  Bmi088Mat3MulVec(bmi088->install_matrix, bmi088->accel,
                   bmi088->corrected_accel);
  Bmi088Mat3MulVec(bmi088->install_matrix, bmi088->gyro,
                   bmi088->corrected_gyro);
}

/**
 * @brief 根据当前姿态扣除重力并更新运动加速度
 * @param bmi088 BMI088对象指针
 */
static void Bmi088UpdateMotionAccel(Bmi088Object *bmi088)
{
  float r[9];
  float gravity_earth[3] = {0.0f, 0.0f, bmi088->imu_eskf.gravity};
  float gravity_body[3] = {0.0f, 0.0f, 0.0f};
  float alpha = 1.0f;

  Bmi088BuildRotationMatrixFromQuat(bmi088->quaternion, r);
  Bmi088Mat3TransMulVec(r, gravity_earth, gravity_body);
  if (bmi088->motion_accel_lpf > 0.0f && bmi088->imu_eskf.dt > 0.0f)
  {
    alpha = bmi088->imu_eskf.dt /
            (bmi088->motion_accel_lpf + bmi088->imu_eskf.dt);
  }

  for (uint8_t i = 0; i < 3U; i++)
  {
    float motion_body_raw = bmi088->com_accel[i] - gravity_body[i];
    bmi088->motion_accel_body[i] =
        alpha * motion_body_raw + (1.0f - alpha) * bmi088->motion_accel_body[i];
  }
  Bmi088Mat3MulVec(r, bmi088->motion_accel_body, bmi088->motion_accel_earth);
}

/**
 * @brief 从多次加速度均值估计初始roll/pitch
 * @param bmi088 BMI088对象指针
 * @param sample_count 采样次数
 * @param sample_delay_ms 采样间隔（ms）
 */
static void Bmi088InitEulerFromAccel(Bmi088Object *bmi088,
                                     uint16_t sample_count,
                                     uint32_t sample_delay_ms)
{
  float accel_sum[3] = {0.0f, 0.0f, 0.0f};

  if (sample_count == 0U)
  {
    return;
  }

  for (uint16_t sample = 0; sample < sample_count; sample++)
  {
    (void)Bmi088Update(bmi088);
    if (bmi088->is_heater_enabled && bmi088->temp_updated_this_step)
    {
      (void)Bmi088HeaterControl(bmi088);
    }
    for (uint8_t i = 0; i < 3U; i++)
    {
      accel_sum[i] += bmi088->corrected_accel[i];
    }
    if (sample_delay_ms > 0U)
    {
      Bmi088DelayMs(sample_delay_ms);
    }
  }
  for (uint8_t i = 0; i < 3U; i++)
  {
    accel_sum[i] /= (float)sample_count;
  }

  float roll = atan2f(accel_sum[1], accel_sum[2]);
  float pitch = atan2f(-accel_sum[0], sqrtf(accel_sum[1] * accel_sum[1] +
                                            accel_sum[2] * accel_sum[2]));
  ImuEskfSetEuler(&bmi088->imu_eskf, roll, pitch, 0.0f);
  bmi088->quaternion = ImuEskfGetQuaternion(&bmi088->imu_eskf);
  ImuEskfGetState(&bmi088->imu_eskf, &bmi088->euler, &bmi088->euler_rate);
}

static void Bmi088WaitHeaterWarmup(Bmi088Object *bmi088, uint32_t timeout_ms,
                                   float tolerance_c)
{
  if (!bmi088->is_heater_enabled || timeout_ms == 0U)
  {
    return;
  }
  float tol = (isfinite(tolerance_c) && tolerance_c > 0.0f)
                  ? tolerance_c
                  : kBmi088DefaultHeaterWarmupTolC;
  uint32_t start_tick = HAL_GetTick();
  uint32_t stable_count = 0U;
  while ((uint32_t)(HAL_GetTick() - start_tick) < timeout_ms)
  {
    if (!Bmi088ReadRawTemperature(bmi088))
    {
      break;
    }
    bmi088->temperature =
        bmi088->raw.temperature * kBmi088TempFactor + kBmi088TempOffset;
    (void)Bmi088HeaterControl(bmi088);
    if (fabsf(bmi088->temperature - bmi088->heater_target_temperature) <= tol)
    {
      stable_count++;
      if (stable_count >= 10U)
      {
        break;
      }
    }
    else
    {
      stable_count = 0U;
    }
    Bmi088DelayMs(10U);
  }
}

/**
 * @brief 初始化BMI088对象并配置加速度计、陀螺仪
 * @param bmi088 BMI088对象指针
 * @param hspi SPI句柄
 * @return 初始化状态
 */
Bmi088Status Bmi088Init(Bmi088Object *bmi088, SPI_HandleTypeDef *hspi,
                        const Bmi088SpiPins *cs_pins)
{
  if (bmi088 == NULL || hspi == NULL || cs_pins == NULL ||
      cs_pins->accel_cs_port == NULL || cs_pins->gyro_cs_port == NULL)
  {
    return kBmi088NoSensor;
  }

  Bmi088SpiPins pins_copy = *cs_pins;
  memset(bmi088, 0, sizeof(*bmi088));
  bmi088->hspi = hspi;
  bmi088->cs_pins = pins_copy;
  bmi088->accel_range = kBmi088AccelRange6g;
  bmi088->gyro_range = kBmi088GyroRange2000Dps;
  bmi088->accel_sensitivity = kBmi088AccelSensitivity6g;
  bmi088->gyro_sensitivity = kBmi088GyroSensitivity2000Dps;
  bmi088->accel_scale = 1.0f;
  bmi088->g_norm = kBmi088DefaultGravity;
  bmi088->motion_accel_lpf = kBmi088DefaultMotionAccelLpf;
  bmi088->temp_read_divider = kBmi088DefaultTempReadDivider;
  bmi088->temp_read_counter = 0U;
  bmi088->quaternion = (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  Bmi088ImuSetInstallMatrix(bmi088, NULL);

  PeripheralOps ops = {
      .on_enable = NULL,
      .on_disable = Bmi088GuardDisableHook,
      .on_offline = Bmi088GuardDisableHook,
      .on_resync = NULL,
      .on_clear_fault = NULL,
      .on_reconnect_probe = NULL,
  };
  PeripheralGuardInit(&bmi088->guard, "bmi088", kPeripheralTypeImu,
                      kPeripheralDefaultTimeoutImuMs, bmi088, &ops);

  Bmi088SetCs(bmi088, true, GPIO_PIN_SET);
  Bmi088SetCs(bmi088, false, GPIO_PIN_SET);

  bmi088->status = Bmi088InitSensor(
      bmi088, true, kBmi088AccelChipIdReg, kBmi088AccelChipIdValue,
      kBmi088AccelSoftResetReg, kBmi088AccelSoftReset, kBmi088AccelConfig,
      kBmi088AccelConfigCount);
  if (bmi088->status != kBmi088NoError)
  {
    PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)bmi088->status);
    return bmi088->status;
  }

  bmi088->status = Bmi088InitSensor(
      bmi088, false, kBmi088GyroChipIdReg, kBmi088GyroChipIdValue,
      kBmi088GyroSoftResetReg, kBmi088GyroSoftReset, kBmi088GyroConfig,
      kBmi088GyroConfigCount);
  if (bmi088->status != kBmi088NoError)
  {
    PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)bmi088->status);
    return bmi088->status;
  }

  bmi088->is_inited = true;
  return kBmi088NoError;
}

/**
 * @brief 设置温度寄存器读取降频系数（BMI088 硬件温度刷新率仅 0.78 Hz）
 * @param bmi088 BMI088对象指针
 * @param divider 降频系数（0 或 1 表示每拍都读；默认 50，即 1 kHz 下 20 Hz）
 */
void Bmi088SetTempReadDivider(Bmi088Object *bmi088, uint16_t divider)
{
  if (bmi088 == NULL)
  {
    return;
  }
  bmi088->temp_read_divider = (divider == 0U) ? 1U : divider;
  bmi088->temp_read_counter = 0U;
}

/**
 * @brief 更新BMI088加速度、角速度和降频温度数据
 * @param bmi088 BMI088对象指针
 * @return 更新状态
 */
Bmi088Status Bmi088Update(Bmi088Object *bmi088)
{
  if (bmi088 == NULL || !bmi088->is_inited)
  {
    return kBmi088NoSensor;
  }

  uint16_t divider =
      (bmi088->temp_read_divider == 0U) ? 1U : bmi088->temp_read_divider;
  bool read_temp = (bmi088->temp_read_counter == 0U);
  bmi088->temp_read_counter =
      (uint16_t)((bmi088->temp_read_counter + 1U) % divider);
  bmi088->temp_updated_this_step = false;

  if (!Bmi088ReadRawAccel(bmi088) ||
      (read_temp && !Bmi088ReadRawTemperature(bmi088)) ||
      !Bmi088ReadRawGyro(bmi088))
  {
    bmi088->status = kBmi088NoSensor;
    PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)bmi088->status);
    return bmi088->status;
  }
  bmi088->temp_updated_this_step = read_temp;
  Bmi088UpdateScaledData(bmi088);
  Bmi088UpdateCorrectedData(bmi088);

  PeripheralGuardFeed(&bmi088->guard, HAL_GetTick());
  return kBmi088NoError;
}

/**
 * @brief 初始化BMI088 IMU封装（先启加热并可选预热，再执行标定与初始姿态估计）
 */
Bmi088Status Bmi088ImuInit(Bmi088Object *bmi088, SPI_HandleTypeDef *hspi,
                           const Bmi088ImuConfig *config)
{
  if (bmi088 == NULL || hspi == NULL || config == NULL)
  {
    return kBmi088NoSensor;
  }

  Bmi088Status status = Bmi088Init(bmi088, hspi, &config->cs_pins);
  if (status != kBmi088NoError)
  {
    return status;
  }

  if (ImuEskfInit(&bmi088->imu_eskf, config->dt, config->gravity) != 0)
  {
    bmi088->status = kBmi088ImuEskfInitError;
    PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)bmi088->status);
    return bmi088->status;
  }
  ImuEskfSetQr(&bmi088->imu_eskf, config->q_diag, config->r_diag);
  bmi088->quaternion = ImuEskfGetQuaternion(&bmi088->imu_eskf);
  Bmi088ImuSetInstallMatrix(bmi088, config->install_matrix);
  Bmi088SetTempReadDivider(bmi088, config->temp_read_divider > 0U
                                       ? config->temp_read_divider
                                       : kBmi088DefaultTempReadDivider);
  bmi088->is_imu_enabled = true;
  bmi088->imu_eskf_status = kAlgMatrixOk;
  bmi088->motion_accel_lpf = (config->motion_accel_lpf > 0.0f)
                                 ? config->motion_accel_lpf
                                 : kBmi088DefaultMotionAccelLpf;
  LeverArmCompensatorInit(&bmi088->lever_arm, config->lever_arm,
                          config->lever_arm_diff_lpf);

  bmi088->is_zupt_enabled = config->is_zupt_enabled;
  bmi088->zupt_window_ms = (config->zupt_window_ms > 0U)
                               ? config->zupt_window_ms
                               : kBmi088DefaultZuptWindowMs;
  bmi088->zupt_gyro_threshold =
      (isfinite(config->zupt_gyro_threshold) &&
       config->zupt_gyro_threshold > 0.0f)
          ? config->zupt_gyro_threshold
          : kBmi088DefaultZuptGyroThreshold;
  bmi088->zupt_accel_threshold =
      (isfinite(config->zupt_accel_threshold) &&
       config->zupt_accel_threshold > 0.0f)
          ? config->zupt_accel_threshold
          : kBmi088DefaultZuptAccelThreshold;
  bmi088->zupt_r = (isfinite(config->zupt_r) && config->zupt_r > 0.0f)
                       ? config->zupt_r
                       : kBmi088DefaultZuptR;
  bmi088->zupt_stationary_ms = 0.0f;
  bmi088->zupt_has_prev_gyro = false;
  bmi088->zupt_active = false;

  // 先启动恒温加热（可选阻塞预热至目标温度附近），再执行在线标定避免冷态零偏漂移
  if (config->is_heater_enabled)
  {
    if (config->heater_htim == NULL || config->heater_pid_config == NULL)
    {
      bmi088->status = kBmi088HeaterConfigError;
      PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)bmi088->status);
      return bmi088->status;
    }
    Bmi088HeaterInit(bmi088, config->heater_htim, config->heater_channel,
                     config->heater_pid_config,
                     config->heater_target_temperature);
    if (config->heater_warmup_timeout_ms > 0U)
    {
      Bmi088WaitHeaterWarmup(bmi088, config->heater_warmup_timeout_ms,
                             config->heater_warmup_tolerance_c);
    }
  }

  if (config->is_auto_calibrate_enabled)
  {
    PeripheralGuardNotifyProbingPassed(&bmi088->guard);
    uint16_t sample_count = (config->calibration_sample_count > 0U)
                                ? config->calibration_sample_count
                                : 600U;
    float g_threshold = (config->g_norm_motion_threshold > 0.0f)
                            ? config->g_norm_motion_threshold
                            : kBmi088DefaultGNormMotionThreshold;
    float gyro_threshold = (config->gyro_motion_threshold > 0.0f)
                               ? config->gyro_motion_threshold
                               : kBmi088DefaultGyroMotionThreshold;
    status = Bmi088ImuCalibrate(bmi088, sample_count,
                                config->calibration_sample_delay_ms,
                                g_threshold, gyro_threshold);
    if (status != kBmi088NoError)
    {
      bmi088->status = status;
      PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)status);
      return status;
    }
    PeripheralGuardNotifyCalibrated(&bmi088->guard);
  }
  else
  {
    PeripheralGuardNotifyCalibrated(&bmi088->guard);
  }

  if (config->is_init_euler_from_accel_enabled)
  {
    uint16_t sample_count = (config->init_euler_sample_count > 0U)
                                ? config->init_euler_sample_count
                                : 100U;
    Bmi088InitEulerFromAccel(bmi088, sample_count,
                             config->init_euler_sample_delay_ms);
  }

  bmi088->status = kBmi088NoError;
  PeripheralGuardEnable(&bmi088->guard);
  return bmi088->status;
}

/**
 * @brief 更新BMI088 IMU封装（降频控温、杆臂补偿、ESKF更新与保守ZUPT零偏修正）
 */
Bmi088Status Bmi088ImuUpdate(Bmi088Object *bmi088)
{
  if (bmi088 == NULL || !bmi088->is_inited || !bmi088->is_imu_enabled)
  {
    return kBmi088NoSensor;
  }

  Bmi088Status status = Bmi088Update(bmi088);
  if (status != kBmi088NoError)
  {
    bmi088->status = status;
    return status;
  }

  // 仅在温度寄存器实际刷新拍执行恒温 PID，匹配低频热力学时间常数
  if (bmi088->is_heater_enabled && bmi088->temp_updated_this_step)
  {
    bmi088->heater_duty_ratio = Bmi088HeaterControl(bmi088);
  }

  float est_bias[3] = {0.0f, 0.0f, 0.0f};
  ImuEskfGetGyroBias(&bmi088->imu_eskf, est_bias);
  float lever_gyro[3] = {
      bmi088->corrected_gyro[0] - est_bias[0],
      bmi088->corrected_gyro[1] - est_bias[1],
      bmi088->corrected_gyro[2] - est_bias[2],
  };
  LeverArmCompensatorUpdate(&bmi088->lever_arm, bmi088->corrected_accel,
                            lever_gyro, bmi088->imu_eskf.dt, bmi088->com_accel);

  bmi088->imu_eskf_status =
      ImuEskfStep(&bmi088->imu_eskf, bmi088->corrected_gyro, bmi088->com_accel);
  if (bmi088->imu_eskf_status != kAlgMatrixOk)
  {
    bmi088->status = kBmi088ImuEskfUpdateError;
    PeripheralGuardTriggerFault(&bmi088->guard, (uint32_t)bmi088->status);
    return bmi088->status;
  }

  // 保守静止零速修正（ZUPT）：连续静止超窗后才修正零偏，防止慢速转动误锁
  bmi088->zupt_active = false;
  if (bmi088->is_zupt_enabled)
  {
    float body_gyro[3] = {0.0f, 0.0f, 0.0f};
    ImuEskfGetBodyGyro(&bmi088->imu_eskf, body_gyro);
    float gyro_norm = Bmi088VectorNorm3(body_gyro);
    float accel_norm = Bmi088VectorNorm3(bmi088->corrected_accel);
    float accel_err = fabsf(accel_norm - bmi088->imu_eskf.gravity);
    float gyro_delta = 0.0f;
    if (bmi088->zupt_has_prev_gyro)
    {
      float dg[3] = {
          bmi088->corrected_gyro[0] - bmi088->zupt_prev_gyro[0],
          bmi088->corrected_gyro[1] - bmi088->zupt_prev_gyro[1],
          bmi088->corrected_gyro[2] - bmi088->zupt_prev_gyro[2],
      };
      gyro_delta = Bmi088VectorNorm3(dg);
    }
    memcpy(bmi088->zupt_prev_gyro, bmi088->corrected_gyro,
           sizeof(bmi088->zupt_prev_gyro));
    bmi088->zupt_has_prev_gyro = true;

    bool still = (gyro_norm < bmi088->zupt_gyro_threshold) &&
                 (accel_err < bmi088->zupt_accel_threshold) &&
                 (gyro_delta < bmi088->zupt_gyro_threshold);
    if (still)
    {
      bmi088->zupt_stationary_ms += bmi088->imu_eskf.dt * 1000.0f;
      if (bmi088->zupt_stationary_ms >= (float)bmi088->zupt_window_ms)
      {
        (void)ImuEskfUpdateZupt(&bmi088->imu_eskf, bmi088->corrected_gyro,
                                bmi088->zupt_r);
        bmi088->zupt_active = true;
      }
    }
    else
    {
      bmi088->zupt_stationary_ms = 0.0f;
    }
  }
  else
  {
    bmi088->zupt_stationary_ms = 0.0f;
  }

  bmi088->quaternion = ImuEskfGetQuaternion(&bmi088->imu_eskf);
  ImuEskfGetState(&bmi088->imu_eskf, &bmi088->euler, &bmi088->euler_rate);
  ImuEskfGetGyroBias(&bmi088->imu_eskf, bmi088->gyro_bias);
  Bmi088UpdateMotionAccel(bmi088);
  bmi088->update_count++;
  bmi088->is_data_ready = true;
  bmi088->status = kBmi088NoError;
  return bmi088->status;
}

/**
 * @brief 重置BMI088内部IMU ESKF状态
 * @param bmi088 BMI088对象指针
 */
void Bmi088ImuReset(Bmi088Object *bmi088)
{
  if (bmi088 == NULL || !bmi088->is_imu_enabled)
  {
    return;
  }

  ImuEskfReset(&bmi088->imu_eskf);
  bmi088->quaternion = ImuEskfGetQuaternion(&bmi088->imu_eskf);
  memset(&bmi088->euler, 0, sizeof(bmi088->euler));
  memset(&bmi088->euler_rate, 0, sizeof(bmi088->euler_rate));
  memset(bmi088->gyro_bias, 0, sizeof(bmi088->gyro_bias));
  memset(bmi088->com_accel, 0, sizeof(bmi088->com_accel));
  memset(bmi088->motion_accel_body, 0, sizeof(bmi088->motion_accel_body));
  memset(bmi088->motion_accel_earth, 0, sizeof(bmi088->motion_accel_earth));
  LeverArmCompensatorReset(&bmi088->lever_arm);
  bmi088->zupt_stationary_ms = 0.0f;
  bmi088->zupt_has_prev_gyro = false;
  bmi088->zupt_active = false;
  bmi088->update_count = 0U;
  bmi088->is_data_ready = false;
  bmi088->imu_eskf_status = kAlgMatrixOk;
}

/**
 * @brief 设置BMI088内部IMU ESKF的Q/R对角线
 */
void Bmi088ImuSetEskfQr(Bmi088Object *bmi088,
                        const float q_diag[kEskfImuStateSize],
                        const float r_diag[kEskfImuMeasSize])
{
  if (bmi088 == NULL || !bmi088->is_imu_enabled)
  {
    return;
  }

  ImuEskfSetQr(&bmi088->imu_eskf, q_diag, r_diag);
}

/**
 * @brief 获取 BMI088 当前无奇点姿态四元数
 */
Quaternion Bmi088ImuGetQuaternion(const Bmi088Object *bmi088)
{
  if (bmi088 == NULL || !bmi088->is_imu_enabled)
  {
    return (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  }
  return bmi088->quaternion;
}

/**
 * @brief 运行期开关 BMI088 保守静止 ZUPT 修正
 */
void Bmi088ImuSetZuptEnabled(Bmi088Object *bmi088, bool enabled)
{
  if (bmi088 == NULL)
  {
    return;
  }
  bmi088->is_zupt_enabled = enabled;
  if (!enabled)
  {
    bmi088->zupt_stationary_ms = 0.0f;
    bmi088->zupt_active = false;
  }
}

/**
 * @brief 设置传感器到机体系安装修正矩阵
 * @param bmi088 BMI088对象指针
 * @param install_matrix 3x3安装矩阵，传NULL则恢复单位阵
 */
void Bmi088ImuSetInstallMatrix(Bmi088Object *bmi088,
                               const float install_matrix[9])
{
  if (bmi088 == NULL)
  {
    return;
  }

  memset(bmi088->install_matrix, 0, sizeof(bmi088->install_matrix));
  if (install_matrix == NULL)
  {
    bmi088->install_matrix[0] = 1.0f;
    bmi088->install_matrix[4] = 1.0f;
    bmi088->install_matrix[8] = 1.0f;
  }
  else
  {
    memcpy(bmi088->install_matrix, install_matrix,
           sizeof(bmi088->install_matrix));
  }
}

/**
 * @brief 设置运动加速度低通时间常数
 * @param bmi088 BMI088对象指针
 * @param lpf 低通时间常数（s），小于等于0表示不滤波
 */
void Bmi088ImuSetMotionAccelLpf(Bmi088Object *bmi088, float lpf)
{
  if (bmi088 == NULL)
  {
    return;
  }
  bmi088->motion_accel_lpf = lpf;
}

/**
 * @brief 配置并启用IMU刚体杆臂效应补偿
 * @param bmi088 BMI088对象指针
 * @param lever_arm 机体系下由IMU指向质心的杆臂向量（m），传NULL或全零禁用
 * @param diff_lpf_tau 微分一阶低通时间常数（s）
 */
void Bmi088ImuSetLeverArm(Bmi088Object *bmi088, const float lever_arm[3],
                           float diff_lpf_tau)
{
  if (bmi088 == NULL)
  {
    return;
  }
  LeverArmCompensatorInit(&bmi088->lever_arm, lever_arm, diff_lpf_tau);
}

/**
 * @brief 动态更新杆臂向量（如云台旋转导致的底盘质心相对位移）
 * @param bmi088 BMI088对象指针
 * @param lever_arm 机体系下由IMU指向质心的杆臂向量（m）
 */
void Bmi088ImuUpdateLeverArm(Bmi088Object *bmi088, const float lever_arm[3])
{
  if (bmi088 == NULL)
  {
    return;
  }
  LeverArmCompensatorSetArm(&bmi088->lever_arm, lever_arm);
}

/**
 * @brief 在线标定陀螺零偏和加速度比例
 * @param bmi088 BMI088对象指针
 * @param sample_count 采样次数
 * @param sample_delay_ms 采样间隔（ms）
 * @param g_norm_motion_threshold 重力模长波动阈值
 * @param gyro_motion_threshold 陀螺波动阈值
 * @return 标定状态
 */
Bmi088Status Bmi088ImuCalibrate(Bmi088Object *bmi088, uint16_t sample_count,
                                uint32_t sample_delay_ms,
                                float g_norm_motion_threshold,
                                float gyro_motion_threshold)
{
  float gyro_sum[3] = {0.0f, 0.0f, 0.0f};
  float gyro_min[3] = {0.0f, 0.0f, 0.0f};
  float gyro_max[3] = {0.0f, 0.0f, 0.0f};
  float g_norm_sum = 0.0f;
  float g_norm_min = 0.0f;
  float g_norm_max = 0.0f;

  if (bmi088 == NULL || !bmi088->is_inited || sample_count == 0U)
  {
    return kBmi088NoSensor;
  }

  bmi088->accel_scale = 1.0f;
  memset(bmi088->gyro_offset, 0, sizeof(bmi088->gyro_offset));
  memset(&bmi088->calibration, 0, sizeof(bmi088->calibration));

  for (uint16_t sample = 0; sample < sample_count; sample++)
  {
    Bmi088Status status = Bmi088Update(bmi088);
    if (status != kBmi088NoError)
    {
      return status;
    }
    if (bmi088->is_heater_enabled && bmi088->temp_updated_this_step)
    {
      (void)Bmi088HeaterControl(bmi088);
    }
    float g_norm = Bmi088VectorNorm3(bmi088->corrected_accel);

    if (sample == 0U)
    {
      g_norm_min = g_norm;
      g_norm_max = g_norm;
      memcpy(gyro_min, bmi088->corrected_gyro, sizeof(gyro_min));
      memcpy(gyro_max, bmi088->corrected_gyro, sizeof(gyro_max));
    }

    g_norm_sum += g_norm;
    if (g_norm < g_norm_min)
    {
      g_norm_min = g_norm;
    }
    else if (g_norm > g_norm_max)
    {
      g_norm_max = g_norm;
    }

    for (uint8_t i = 0; i < 3U; i++)
    {
      // 零偏在传感器坐标系中累计，与物理量转换时的扣除一致。
      gyro_sum[i] += bmi088->gyro[i];
      if (bmi088->corrected_gyro[i] < gyro_min[i])
      {
        gyro_min[i] = bmi088->corrected_gyro[i];
      }
      else if (bmi088->corrected_gyro[i] > gyro_max[i])
      {
        gyro_max[i] = bmi088->corrected_gyro[i];
      }
    }

    if (sample_delay_ms > 0U)
    {
      Bmi088DelayMs(sample_delay_ms);
    }
  }

  bmi088->calibration.sample_count = sample_count;
  bmi088->calibration.g_norm = g_norm_sum / (float)sample_count;
  bmi088->calibration.g_norm_range = g_norm_max - g_norm_min;
  bmi088->calibration.temperature_when_cali = bmi088->temperature;
  for (uint8_t i = 0; i < 3U; i++)
  {
    bmi088->calibration.gyro_range[i] = gyro_max[i] - gyro_min[i];
  }

  bool is_moving = bmi088->calibration.g_norm_range > g_norm_motion_threshold ||
                   bmi088->calibration.gyro_range[0] > gyro_motion_threshold ||
                   bmi088->calibration.gyro_range[1] > gyro_motion_threshold ||
                   bmi088->calibration.gyro_range[2] > gyro_motion_threshold;
  if (is_moving || bmi088->calibration.g_norm <= 0.0f)
  {
    bmi088->status = kBmi088CalibrateMotionError;
    return bmi088->status;
  }

  for (uint8_t i = 0; i < 3U; i++)
  {
    bmi088->gyro_offset[i] = gyro_sum[i] / (float)sample_count;
  }
  bmi088->g_norm = bmi088->calibration.g_norm;
  bmi088->accel_scale = bmi088->imu_eskf.gravity / bmi088->g_norm;
  bmi088->calibration.is_valid = true;
  bmi088->is_gyro_offset_inited = true;
  bmi088->status = kBmi088NoError;

  return bmi088->status;
}

/**
 * @brief 手动设置陀螺仪零偏
 * @param bmi088 BMI088对象指针
 * @param gyro_offset 传感器坐标系三轴陀螺仪零偏（rad/s）
 */
void Bmi088SetGyroOffset(Bmi088Object *bmi088, const float gyro_offset[3])
{
  if (bmi088 == NULL || gyro_offset == NULL)
  {
    return;
  }

  memcpy(bmi088->gyro_offset, gyro_offset, sizeof(bmi088->gyro_offset));
  bmi088->is_gyro_offset_inited = true;
}

/**
 * @brief 采样计算陀螺仪零偏，校准时应保持机器人静止
 * @param bmi088 BMI088对象指针
 * @param sample_count 采样次数
 * @param sample_delay_ms 采样间隔（ms）
 * @return 校准状态
 */
Bmi088Status Bmi088CalibrateGyroOffset(Bmi088Object *bmi088,
                                       uint16_t sample_count,
                                       uint32_t sample_delay_ms)
{
  float gyro_sum[3] = {0.0f, 0.0f, 0.0f};

  if (bmi088 == NULL || !bmi088->is_inited || sample_count == 0U)
  {
    return kBmi088NoSensor;
  }

  memset(bmi088->gyro_offset, 0, sizeof(bmi088->gyro_offset));
  for (uint16_t sample = 0; sample < sample_count; sample++)
  {
    if (!Bmi088ReadRawGyro(bmi088))
    {
      return kBmi088NoSensor;
    }
    for (uint8_t i = 0; i < 3U; i++)
    {
      gyro_sum[i] += bmi088->gyro_sensitivity * bmi088->raw.gyro[i];
    }
    if (sample_delay_ms > 0U)
    {
      Bmi088DelayMs(sample_delay_ms);
    }
  }

  for (uint8_t i = 0; i < 3U; i++)
  {
    bmi088->gyro_offset[i] = gyro_sum[i] / (float)sample_count;
  }
  bmi088->is_gyro_offset_inited = true;

  return kBmi088NoError;
}

/**
 * @brief 初始化BMI088恒温加热控制
 * @param bmi088 BMI088对象指针
 * @param htim 加热片PWM定时器
 * @param channel 加热片PWM通道
 * @param pid_config 恒温PID配置
 * @param target_temperature 目标温度（℃）
 */
void Bmi088HeaterInit(Bmi088Object *bmi088, TIM_HandleTypeDef *htim,
                      uint32_t channel, PidConfig *pid_config,
                      float target_temperature)
{
  if (bmi088 == NULL || htim == NULL || pid_config == NULL)
  {
    return;
  }

  PwmInit(htim, channel);
  PidInit(&bmi088->heater_pid, pid_config);
  bmi088->heater_htim = htim;
  bmi088->heater_channel = channel;
  bmi088->heater_target_temperature = target_temperature;
  bmi088->heater_duty_ratio = 0.0f;
  bmi088->is_heater_enabled = true;
}

/**
 * @brief 关闭BMI088恒温加热控制
 * @param bmi088 BMI088对象指针
 */
void Bmi088HeaterDisable(Bmi088Object *bmi088)
{
  if (bmi088 == NULL)
  {
    return;
  }

  if (bmi088->heater_htim != NULL)
  {
    PwmSetDutyRatio(bmi088->heater_htim, bmi088->heater_channel, 0.0f);
  }
  bmi088->heater_duty_ratio = 0.0f;
  bmi088->is_heater_enabled = false;
}

/**
 * @brief 执行一次BMI088恒温控制
 * @param bmi088 BMI088对象指针
 * @return 输出PWM占空比
 */
float Bmi088HeaterControl(Bmi088Object *bmi088)
{
  if (bmi088 == NULL || !bmi088->is_heater_enabled)
  {
    return 0.0f;
  }

  float duty_ratio =
      PidCalculate(&bmi088->heater_pid, bmi088->heater_target_temperature,
                   bmi088->temperature);
  if (duty_ratio < 0.0f)
  {
    duty_ratio = 0.0f;
  }
  else if (duty_ratio > 1.0f)
  {
    duty_ratio = 1.0f;
  }
  PwmSetDutyRatio(bmi088->heater_htim, bmi088->heater_channel, duty_ratio);

  bmi088->heater_duty_ratio = duty_ratio;
  return duty_ratio;
}
