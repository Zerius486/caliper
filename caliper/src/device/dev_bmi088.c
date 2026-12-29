#include "dev_bmi088.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"
#include "bsp_time.h"

enum
{
  kBmi088SpiReadFlag = 0x80U,
  kBmi088SpiTimeoutMs = 5U,

  // 加速度计寄存器
  kBmi088AccChipIdReg = 0x00U,
  kBmi088AccChipIdVal = 0x1EU,
  kBmi088AccXLsbReg = 0x12U,
  kBmi088TempMsbReg = 0x22U,
  kBmi088AccConfReg = 0x40U,
  kBmi088AccRangeReg = 0x41U,
  kBmi088AccPwrConfReg = 0x7CU,
  kBmi088AccPwrCtrlReg = 0x7DU,
  kBmi088AccSoftResetReg = 0x7EU,

  // 陀螺仪寄存器
  kBmi088GyroChipIdReg = 0x00U,
  kBmi088GyroChipIdVal = 0x0FU,
  kBmi088GyroXLsbReg = 0x02U,
  kBmi088GyroRangeReg = 0x0FU,
  kBmi088GyroBandwidthReg = 0x10U,
  kBmi088GyroLpm1Reg = 0x11U,
  kBmi088GyroSoftResetReg = 0x14U,
  kBmi088GyroIntCtrlReg = 0x15U,
  kBmi088GyroInt34IoConfReg = 0x16U,
  kBmi088GyroInt34IoMapReg = 0x18U,

  kBmi088SoftResetCmd = 0xB6U,
  kBmi088DefaultTempDivider = 50U,
  kBmi088DefaultFaultThreshold = 5U,

  kBmi088AsyncIdle = 0U,
  kBmi088AsyncAccel = 1U,
  kBmi088AsyncGyro = 2U,
  kBmi088AsyncTemp = 3U,
};

static const float kBmi088GravityNominal = 9.80665f;

static float Bmi088AccelSens(Bmi088AccelRange range)
{
  // BMI088 加速度计量程 = 3 * 2^range g
  uint32_t g_scale = 3U << (uint32_t)range;
  return ((float)g_scale * kBmi088GravityNominal) / 32768.0f;
}

static float Bmi088GyroSens(Bmi088GyroRange range)
{
  static const float kDpsMax[] = {2000.0f, 1000.0f, 500.0f, 250.0f, 125.0f};
  uint32_t idx = (uint32_t)range;
  if (idx >= (sizeof(kDpsMax) / sizeof(kDpsMax[0])))
  {
    idx = 0U;
  }
  return DegreeToRadian(kDpsMax[idx]) / 32768.0f;
}

static bool Bmi088WriteReg(Bmi088Sensor *dev, BspGpioPin cs, uint8_t reg, uint8_t val)
{
  uint8_t tx[2] = {(uint8_t)(reg & 0x7FU), val};
  uint8_t rx[2] = {0};
  return BspSpiTransferBlocking(dev->hspi, cs, tx, rx, 2U, kBmi088SpiTimeoutMs);
}

static bool Bmi088ReadAccelReg(Bmi088Sensor *dev, uint8_t reg, uint8_t *out)
{
  uint8_t tx[3] = {(uint8_t)(reg | kBmi088SpiReadFlag), 0x00U, 0x00U};
  uint8_t rx[3] = {0};
  if (!BspSpiTransferBlocking(dev->hspi, dev->accel_cs, tx, rx, 3U, kBmi088SpiTimeoutMs))
  {
    return false;
  }
  *out = rx[2];
  return true;
}

static bool Bmi088ReadGyroReg(Bmi088Sensor *dev, uint8_t reg, uint8_t *out)
{
  uint8_t tx[2] = {(uint8_t)(reg | kBmi088SpiReadFlag), 0x00U};
  uint8_t rx[2] = {0};
  if (!BspSpiTransferBlocking(dev->hspi, dev->gyro_cs, tx, rx, 2U, kBmi088SpiTimeoutMs))
  {
    return false;
  }
  *out = rx[1];
  return true;
}

static void Bmi088GuardDisableHook(void *device_ptr)
{
  Bmi088Sensor *dev = (Bmi088Sensor *)device_ptr;
  if (dev == NULL)
  {
    return;
  }
  dev->heater_enabled = false;
  dev->heater_duty = 0.0f;
  BspPwmStop(&dev->heater_pwm);
  PidReset(&dev->heater_pid);
}

static const PeripheralOps s_bmi088_peripheral_ops = {
    .on_disable = Bmi088GuardDisableHook,
    .on_offline = Bmi088GuardDisableHook,
    .on_resync = NULL,
    .on_reconnect_probe = NULL,
};

static void Bmi088RecordSpiError(Bmi088Sensor *dev)
{
  dev->last_status = kBmi088ErrSpi;
  if (dev->consecutive_errors < UINT8_MAX)
  {
    dev->consecutive_errors++;
  }
  if (dev->consecutive_errors >= dev->fault_threshold)
  {
    PeripheralGuardTriggerFault(&dev->guard, (uint32_t)kBmi088ErrSpi);
  }
}

static bool Bmi088ShouldReadTemp(Bmi088Sensor *dev)
{
  bool read_now = (dev->temp_read_counter == 0U);
  dev->temp_read_counter++;
  if (dev->temp_read_counter >= dev->temp_read_divider)
  {
    dev->temp_read_counter = 0U;
  }
  return read_now;
}

static void Bmi088AsyncStageCallback(bool ok, void *ctx)
{
  Bmi088Sensor *dev = (Bmi088Sensor *)ctx;
  if (dev == NULL)
  {
    return;
  }
  if (!ok)
  {
    dev->async_stage = kBmi088AsyncIdle;
    Bmi088RecordSpiError(dev);
    return;
  }

  if (dev->async_stage == kBmi088AsyncAccel)
  {
    dev->async_stage = kBmi088AsyncGyro;
    static const uint8_t kGyroTx[7] = {kBmi088GyroXLsbReg | kBmi088SpiReadFlag, 0, 0, 0, 0, 0, 0};
    if (!BspSpiTransferAsync(dev->hspi, dev->gyro_cs, kGyroTx, dev->async_gyro_rx, 7U,
                             Bmi088AsyncStageCallback, dev))
    {
      dev->async_stage = kBmi088AsyncIdle;
      Bmi088RecordSpiError(dev);
    }
    return;
  }

  if (dev->async_stage == kBmi088AsyncGyro)
  {
    if (Bmi088ShouldReadTemp(dev))
    {
      dev->async_stage = kBmi088AsyncTemp;
      static const uint8_t kTempTx[4] = {kBmi088TempMsbReg | kBmi088SpiReadFlag, 0, 0, 0};
      if (!BspSpiTransferAsync(dev->hspi, dev->accel_cs, kTempTx, dev->async_temp_rx, 4U,
                               Bmi088AsyncStageCallback, dev))
      {
        dev->async_stage = kBmi088AsyncIdle;
        Bmi088RecordSpiError(dev);
      }
      return;
    }

    dev->async_stage = kBmi088AsyncIdle;
    Bmi088DecodeRaw(dev, &dev->async_accel_rx[2], &dev->async_gyro_rx[1], NULL, BspGetTickMs(),
                    BspGetCycles());
    if (dev->on_sample_ready != NULL)
    {
      dev->on_sample_ready(dev->sample_ready_ctx);
    }
    return;
  }

  if (dev->async_stage == kBmi088AsyncTemp)
  {
    dev->async_stage = kBmi088AsyncIdle;
    Bmi088DecodeRaw(dev, &dev->async_accel_rx[2], &dev->async_gyro_rx[1], &dev->async_temp_rx[2],
                    BspGetTickMs(), BspGetCycles());
    if (dev->on_sample_ready != NULL)
    {
      dev->on_sample_ready(dev->sample_ready_ctx);
    }
  }
}

void Bmi088ConfigInit(Bmi088Config *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  memset(cfg, 0, sizeof(*cfg));
  cfg->name = "bmi088";
  cfg->accel_range = kBmi088AccelRange6g;
  cfg->gyro_range = kBmi088GyroRange2000Dps;
  cfg->temp_read_divider = kBmi088DefaultTempDivider;
  cfg->fault_threshold = kBmi088DefaultFaultThreshold;
  cfg->timeout_ms = kPeripheralDefaultTimeoutImuMs;
  cfg->heater_target_c = 45.0f;
}

Bmi088Status Bmi088Init(Bmi088Sensor *dev, const Bmi088Config *cfg)
{
  if (dev == NULL || cfg == NULL || cfg->hspi == NULL || cfg->accel_cs.port == NULL ||
      cfg->gyro_cs.port == NULL)
  {
    return kBmi088ErrInvalidArg;
  }

  memset(dev, 0, sizeof(*dev));
  dev->hspi = cfg->hspi;
  dev->accel_cs = cfg->accel_cs;
  dev->gyro_cs = cfg->gyro_cs;
  dev->accel_range = cfg->accel_range;
  dev->gyro_range = cfg->gyro_range;
  dev->accel_sensitivity = Bmi088AccelSens(cfg->accel_range);
  dev->gyro_sensitivity = Bmi088GyroSens(cfg->gyro_range);
  dev->temp_read_divider =
      (cfg->temp_read_divider > 0U) ? cfg->temp_read_divider : (uint16_t)kBmi088DefaultTempDivider;
  dev->fault_threshold =
      (cfg->fault_threshold > 0U) ? cfg->fault_threshold : (uint8_t)kBmi088DefaultFaultThreshold;
  dev->on_sample_ready = cfg->on_sample_ready;
  dev->sample_ready_ctx = cfg->sample_ready_ctx;

  (void)BspSpiInit(dev->hspi);
  PeripheralGuardInit(&dev->guard, (cfg->name != NULL) ? cfg->name : "bmi088", kPeripheralTypeImu,
                      cfg->timeout_ms, dev, &s_bmi088_peripheral_ops);

  // 1. 切换加速度计至 SPI 模式（拉低一次 CSB1 / 哑读）并软复位
  uint8_t chip_id = 0U;
  (void)Bmi088ReadAccelReg(dev, kBmi088AccChipIdReg, &chip_id);
  if (!Bmi088WriteReg(dev, dev->accel_cs, kBmi088AccSoftResetReg, kBmi088SoftResetCmd))
  {
    dev->last_status = kBmi088ErrSpi;
    return kBmi088ErrSpi;
  }
  HAL_Delay(5U);
  (void)Bmi088ReadAccelReg(dev, kBmi088AccChipIdReg, &chip_id);

  if (!Bmi088ReadAccelReg(dev, kBmi088AccChipIdReg, &chip_id) || chip_id != kBmi088AccChipIdVal)
  {
    dev->last_status = kBmi088ErrAccelId;
    PeripheralGuardTriggerFault(&dev->guard, (uint32_t)kBmi088ErrAccelId);
    return kBmi088ErrAccelId;
  }

  // 2. 开启加速度计电源并校验量程/采样率配置（1600 Hz, normal BWP）
  uint8_t val = 0U;
  if (!Bmi088WriteReg(dev, dev->accel_cs, kBmi088AccPwrConfReg, 0x00U) ||
      !Bmi088WriteReg(dev, dev->accel_cs, kBmi088AccPwrCtrlReg, 0x04U))
  {
    dev->last_status = kBmi088ErrAccelConfig;
    return kBmi088ErrAccelConfig;
  }
  HAL_Delay(5U);

  if (!Bmi088WriteReg(dev, dev->accel_cs, kBmi088AccConfReg, 0xACU) ||
      !Bmi088WriteReg(dev, dev->accel_cs, kBmi088AccRangeReg, (uint8_t)dev->accel_range) ||
      !Bmi088ReadAccelReg(dev, kBmi088AccRangeReg, &val) || val != (uint8_t)dev->accel_range)
  {
    dev->last_status = kBmi088ErrAccelConfig;
    PeripheralGuardTriggerFault(&dev->guard, (uint32_t)kBmi088ErrAccelConfig);
    return kBmi088ErrAccelConfig;
  }

  // 3. 陀螺仪软复位、CHIP_ID 校验、量程/1000 Hz ODR 与 INT3 (PE12) 数据就绪脉冲配置
  if (!Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroSoftResetReg, kBmi088SoftResetCmd))
  {
    dev->last_status = kBmi088ErrSpi;
    return kBmi088ErrSpi;
  }
  HAL_Delay(35U);

  if (!Bmi088ReadGyroReg(dev, kBmi088GyroChipIdReg, &chip_id) || chip_id != kBmi088GyroChipIdVal)
  {
    dev->last_status = kBmi088ErrGyroId;
    PeripheralGuardTriggerFault(&dev->guard, (uint32_t)kBmi088ErrGyroId);
    return kBmi088ErrGyroId;
  }

  if (!Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroLpm1Reg, 0x00U) ||
      !Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroRangeReg, (uint8_t)dev->gyro_range) ||
      !Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroBandwidthReg,
                      0x82U) ||                                           // 1000 Hz ODR, 116 Hz BW
      !Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroIntCtrlReg, 0x80U) || // 使能新数据中断
      !Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroInt34IoConfReg, 0x01U) || // INT3 推挽高有效
      !Bmi088WriteReg(dev, dev->gyro_cs, kBmi088GyroInt34IoMapReg, 0x01U) ||  // 映射到 INT3 (PE12)
      !Bmi088ReadGyroReg(dev, kBmi088GyroRangeReg, &val) ||
      val != (uint8_t)dev->gyro_range)
  {
    dev->last_status = kBmi088ErrGyroConfig;
    PeripheralGuardTriggerFault(&dev->guard, (uint32_t)kBmi088ErrGyroConfig);
    return kBmi088ErrGyroConfig;
  }

  // 4. 可选启动 24V 恒温加热片 PWM 与 PID（未显式传入 heater_pid_cfg 时使用保守 24V 默认参数）
  if (cfg->heater_pwm.htim != NULL && isfinite(cfg->heater_target_c) &&
      cfg->heater_target_c > 20.0f && cfg->heater_target_c <= 65.0f)
  {
    PidConfig default_heater_cfg;
    const PidConfig *pid_cfg = cfg->heater_pid_cfg;
    if (pid_cfg == NULL)
    {
      PidConfigInit(&default_heater_cfg);
      default_heater_cfg.kp = 0.08f;
      default_heater_cfg.ki = 0.02f;
      default_heater_cfg.kd = 0.0f;
      default_heater_cfg.sampling_time = (float)dev->temp_read_divider * 0.001f;
      default_heater_cfg.output_max = 1.0f;
      default_heater_cfg.integral_max = 0.5f;
      pid_cfg = &default_heater_cfg;
    }
    dev->heater_pwm = cfg->heater_pwm;
    dev->heater_target_c = cfg->heater_target_c;
    if (PidInit(&dev->heater_pid, pid_cfg) && BspPwmStart(&dev->heater_pwm))
    {
      dev->heater_enabled = true;
    }
  }

  PeripheralGuardNotifyCalibrated(&dev->guard);
  (void)PeripheralGuardEnable(&dev->guard);
  dev->last_status = kBmi088Ok;
  return kBmi088Ok;
}

bool Bmi088TriggerAsyncRead(Bmi088Sensor *dev)
{
  if (dev == NULL || dev->hspi == NULL || dev->async_stage != kBmi088AsyncIdle)
  {
    return false;
  }
  dev->async_stage = kBmi088AsyncAccel;
  static const uint8_t kAccTx[8] = {kBmi088AccXLsbReg | kBmi088SpiReadFlag, 0, 0, 0, 0, 0, 0, 0};
  if (!BspSpiTransferAsync(dev->hspi, dev->accel_cs, kAccTx, dev->async_accel_rx, 8U,
                           Bmi088AsyncStageCallback, dev))
  {
    dev->async_stage = kBmi088AsyncIdle;
    return false;
  }
  return true;
}

Bmi088Status Bmi088PollSyncRead(Bmi088Sensor *dev)
{
  if (dev == NULL || dev->hspi == NULL)
  {
    return kBmi088ErrInvalidArg;
  }

  static const uint8_t kAccTx[8] = {kBmi088AccXLsbReg | kBmi088SpiReadFlag, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t kGyroTx[7] = {kBmi088GyroXLsbReg | kBmi088SpiReadFlag, 0, 0, 0, 0, 0, 0};
  static const uint8_t kTempTx[4] = {kBmi088TempMsbReg | kBmi088SpiReadFlag, 0, 0, 0};

  uint8_t acc_rx[8] = {0};
  uint8_t gyro_rx[7] = {0};
  uint8_t temp_rx[4] = {0};

  if (!BspSpiTransferBlocking(dev->hspi, dev->accel_cs, kAccTx, acc_rx, 8U, kBmi088SpiTimeoutMs) ||
      !BspSpiTransferBlocking(dev->hspi, dev->gyro_cs, kGyroTx, gyro_rx, 7U, kBmi088SpiTimeoutMs))
  {
    Bmi088RecordSpiError(dev);
    return kBmi088ErrSpi;
  }

  const uint8_t *temp_ptr = NULL;
  if (Bmi088ShouldReadTemp(dev))
  {
    if (BspSpiTransferBlocking(dev->hspi, dev->accel_cs, kTempTx, temp_rx, 4U, kBmi088SpiTimeoutMs))
    {
      temp_ptr = &temp_rx[2];
    }
  }

  Bmi088DecodeRaw(dev, &acc_rx[2], &gyro_rx[1], temp_ptr, BspGetTickMs(), BspGetCycles());
  return kBmi088Ok;
}

void Bmi088DecodeRaw(Bmi088Sensor *dev, const uint8_t accel_payload[6],
                     const uint8_t gyro_payload[6], const uint8_t *temp_payload, uint32_t now_ms,
                     uint32_t now_cycles)
{
  if (dev == NULL || accel_payload == NULL || gyro_payload == NULL)
  {
    return;
  }

  int16_t ax = (int16_t)((uint16_t)accel_payload[0] | ((uint16_t)accel_payload[1] << 8U));
  int16_t ay = (int16_t)((uint16_t)accel_payload[2] | ((uint16_t)accel_payload[3] << 8U));
  int16_t az = (int16_t)((uint16_t)accel_payload[4] | ((uint16_t)accel_payload[5] << 8U));
  int16_t gx = (int16_t)((uint16_t)gyro_payload[0] | ((uint16_t)gyro_payload[1] << 8U));
  int16_t gy = (int16_t)((uint16_t)gyro_payload[2] | ((uint16_t)gyro_payload[3] << 8U));
  int16_t gz = (int16_t)((uint16_t)gyro_payload[4] | ((uint16_t)gyro_payload[5] << 8U));

  float accel[3] = {
      (float)ax * dev->accel_sensitivity,
      (float)ay * dev->accel_sensitivity,
      (float)az * dev->accel_sensitivity,
  };
  float gyro[3] = {
      (float)gx * dev->gyro_sensitivity,
      (float)gy * dev->gyro_sensitivity,
      (float)gz * dev->gyro_sensitivity,
  };

  bool update_temp = false;
  bool temp_ok = false;
  float temp_c = dev->temperature_c;
  if (temp_payload != NULL)
  {
    update_temp = true;
    // BMI088 数据手册：上电前 1.28 s 内 TEMP_MSB == 0x80 表示温度无效，绝不可解码为 -105 °C
    if (temp_payload[0] != 0x80U)
    {
      uint16_t raw_u11 =
          (uint16_t)(((uint16_t)temp_payload[0] << 3U) | ((uint16_t)temp_payload[1] >> 5U));
      int16_t raw_s11 = (raw_u11 > 1023U) ? (int16_t)((int32_t)raw_u11 - 2048) : (int16_t)raw_u11;
      temp_c = (float)raw_s11 * 0.125f + 23.0f;
      temp_ok = isfinite(temp_c) && (temp_c > -40.0f) && (temp_c < 105.0f);
    }
  }

  dev->consecutive_errors = 0U;
  dev->last_status = kBmi088Ok;
  PeripheralGuardFeed(&dev->guard, now_ms);
  if (PeripheralIsFault(&dev->guard))
  {
    (void)PeripheralGuardClearFault(&dev->guard, now_ms);
  }
  if (!PeripheralManagerIsEmergencyStopped() &&
      PeripheralGetState(&dev->guard) == kPeripheralStateDisabled)
  {
    (void)PeripheralGuardConfirmEnabled(&dev->guard);
  }

  BspSeqlockWriteBegin(&dev->seq);
  dev->accel_mps2[0] = accel[0];
  dev->accel_mps2[1] = accel[1];
  dev->accel_mps2[2] = accel[2];
  dev->gyro_rad_s[0] = gyro[0];
  dev->gyro_rad_s[1] = gyro[1];
  dev->gyro_rad_s[2] = gyro[2];
  if (update_temp)
  {
    dev->temp_valid = temp_ok;
    if (temp_ok)
    {
      dev->temperature_c = temp_c;
    }
  }
  dev->sample_count++;
  dev->timestamp_cycles = now_cycles;
  BspSeqlockWriteEnd(&dev->seq);
}

float Bmi088ServiceHeater(Bmi088Sensor *dev)
{
  if (dev == NULL)
  {
    return 0.0f;
  }

  Bmi088Sample sample;
  if (!Bmi088GetSample(dev, &sample))
  {
    return 0.0f;
  }

  uint32_t saved = BspEnterCritical();
  bool allow = dev->heater_enabled && sample.temp_valid && PeripheralIsOnline(&dev->guard) &&
               !PeripheralManagerIsEmergencyStopped();
  BspExitCritical(saved);

  if (!allow)
  {
    dev->heater_duty = 0.0f;
    (void)BspPwmSetDuty(&dev->heater_pwm, 0.0f);
    return 0.0f;
  }

  float raw = PidCalculate(&dev->heater_pid, dev->heater_target_c, sample.temperature_c);
  float duty = MathClamp(raw, 0.0f, 1.0f);
  // 单边 [0, 1] 限幅抗饱和跟踪，防止超温时积分深度负饱和导致降温响应迟钝
  if (duty != raw)
  {
    PidTrackOutput(&dev->heater_pid, duty - raw);
  }

  dev->heater_duty = duty;
  (void)BspPwmSetDuty(&dev->heater_pwm, duty);
  return duty;
}

void Bmi088DisableHeater(Bmi088Sensor *dev)
{
  if (dev == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  Bmi088GuardDisableHook(dev);
  BspExitCritical(saved);
}

bool Bmi088GetSample(const Bmi088Sensor *dev, Bmi088Sample *out)
{
  if (dev == NULL || out == NULL)
  {
    return false;
  }

  uint32_t seq;
  do
  {
    seq = BspSeqlockReadBegin(&dev->seq);
    out->accel_mps2[0] = dev->accel_mps2[0];
    out->accel_mps2[1] = dev->accel_mps2[1];
    out->accel_mps2[2] = dev->accel_mps2[2];
    out->gyro_rad_s[0] = dev->gyro_rad_s[0];
    out->gyro_rad_s[1] = dev->gyro_rad_s[1];
    out->gyro_rad_s[2] = dev->gyro_rad_s[2];
    out->temperature_c = dev->temperature_c;
    out->sample_count = dev->sample_count;
    out->timestamp_cycles = dev->timestamp_cycles;
    out->temp_valid = dev->temp_valid;
    out->guard_state = PeripheralGetState(&dev->guard);
  } while (BspSeqlockReadRetry(&dev->seq, seq));

  return true;
}
