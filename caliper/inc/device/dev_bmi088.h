/**
 * @file dev_bmi088.h
 * @brief BMI088 纯粹硬件传感器驱动（非阻塞初始化、SPI2 异步 DMA、24V 恒温防饱和与 Seqlock）
 * @note 姿态解算（ESKF / ZUPT / 杆臂 / 在线标定）已解耦至纯 C11 模块 alg_imu_ahrs。
 */

#ifndef DEV_BMI088_H
#define DEV_BMI088_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_pid.h"
#include "bsp_critical.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "dev_peripheral.h"

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kBmi088Ok = 0x00U,
    kBmi088ErrInvalidArg = 0x01U,
    kBmi088ErrAccelId = 0x02U,
    kBmi088ErrAccelConfig = 0x03U,
    kBmi088ErrGyroId = 0x04U,
    kBmi088ErrGyroConfig = 0x05U,
    kBmi088ErrSpi = 0x06U,
  } Bmi088Status;

  typedef enum
  {
    kBmi088AccelRange3g = 0U,
    kBmi088AccelRange6g = 1U,
    kBmi088AccelRange12g = 2U,
    kBmi088AccelRange24g = 3U,
  } Bmi088AccelRange;

  typedef enum
  {
    kBmi088GyroRange2000Dps = 0U,
    kBmi088GyroRange1000Dps = 1U,
    kBmi088GyroRange500Dps = 2U,
    kBmi088GyroRange250Dps = 3U,
    kBmi088GyroRange125Dps = 4U,
  } Bmi088GyroRange;

  /**
 * @brief 传感器只读采样快照（传感器本体坐标系，SI 单位制）
 */
  typedef struct
  {
    float accel_mps2[3];
    float gyro_rad_s[3];
    float temperature_c;
    uint32_t sample_count;
    uint32_t timestamp_cycles;
    bool temp_valid;
    PeripheralState guard_state;
  } Bmi088Sample;

  typedef void (*Bmi088SampleReadyCallback)(void *ctx);

  typedef struct
  {
    const char *name;
    SPI_HandleTypeDef *hspi;
    BspGpioPin accel_cs;
    BspGpioPin gyro_cs;
    Bmi088AccelRange accel_range;
    Bmi088GyroRange gyro_range;
    uint16_t temp_read_divider; // 温度读取降频系数（0 默认 50，即 1 kHz 下 20 Hz）
    uint8_t fault_threshold;    // 连续 SPI 故障触发 Fault 迟滞阈值（0 默认 5）
    uint32_t timeout_ms;        // 守护超时（0 默认 20 ms）
    // 可选 24V 加热片控制（heater_pwm.htim == NULL 表示不启用加热）
    BspPwmChannel heater_pwm;
    float heater_target_c;
    const PidConfig *heater_pid_cfg;
    // 可选异步 DMA 采样完成通知回调（如在 ISR 中唤醒 Gimbal 任务）
    Bmi088SampleReadyCallback on_sample_ready;
    void *sample_ready_ctx;
  } Bmi088Config;

  typedef struct
  {
    SPI_HandleTypeDef *hspi;
    BspGpioPin accel_cs;
    BspGpioPin gyro_cs;
    Bmi088AccelRange accel_range;
    Bmi088GyroRange gyro_range;
    float accel_sensitivity;
    float gyro_sensitivity;
    uint16_t temp_read_divider;
    uint16_t temp_read_counter;
    uint8_t fault_threshold;
    uint8_t consecutive_errors;

    // 异步 2/3 阶段 DMA 事务上下文（Accel -> Gyro -> [Temp]）
    uint8_t async_stage;
    uint8_t async_accel_rx[8];
    uint8_t async_gyro_rx[8];
    uint8_t async_temp_rx[4];
    Bmi088SampleReadyCallback on_sample_ready;
    void *sample_ready_ctx;

    // 无锁 Seqlock 发布采样数据
    BspSeqlock seq;
    float accel_mps2[3];
    float gyro_rad_s[3];
    float temperature_c;
    uint32_t sample_count;
    uint32_t timestamp_cycles;
    bool temp_valid;

    // 24V 恒温加热控制（单边 0..1 防积分饱和）
    BspPwmChannel heater_pwm;
    PidObject heater_pid;
    float heater_target_c;
    float heater_duty;
    bool heater_enabled;

    Bmi088Status last_status;
    PeripheralGuard guard;
  } Bmi088Sensor;

  /**
 * @brief 填充推荐默认配置（±6g, ±2000 dps, 50 分频读温, 5 次故障迟滞）
 */
  void Bmi088ConfigInit(Bmi088Config *cfg);

  /**
 * @brief 初始化 BMI088 硬件寄存器与自检（不含 880 ms 阻塞标定）
 */
  Bmi088Status Bmi088Init(Bmi088Sensor *dev, const Bmi088Config *cfg);

  /**
 * @brief 发起非阻塞异步 SPI2 DMA 采样链（Accel -> Gyro -> 降频 Temp），适合 EXTI PE12 或 1 kHz 触发
 */
  bool Bmi088TriggerAsyncRead(Bmi088Sensor *dev);

  /**
 * @brief 同步阻塞读取一次 Accel/Gyro/降频 Temp（适合早期启动或主机单测）
 */
  Bmi088Status Bmi088PollSyncRead(Bmi088Sensor *dev);

  /**
 * @brief 独立更新 24V 恒温加热 PID（仅在 temp_valid 且 heater_enabled 时输出，含单边抗饱和跟踪）
 */
  float Bmi088ServiceHeater(Bmi088Sensor *dev);

  /**
 * @brief 立即关断 24V 加热片 PWM 并复位加热积分
 */
  void Bmi088DisableHeater(Bmi088Sensor *dev);

  /**
 * @brief 无锁 Seqlock 读取最新传感器样本
 */
  bool Bmi088GetSample(const Bmi088Sensor *dev, Bmi088Sample *out);

  /**
 * @brief 解析原始 16 位传感器计数（供驱动内部与主机单测共用）
 */
  void Bmi088DecodeRaw(Bmi088Sensor *dev, const uint8_t accel_payload[6],
                       const uint8_t gyro_payload[6], const uint8_t *temp_payload, uint32_t now_ms,
                       uint32_t now_cycles);

#ifdef __cplusplus
}
#endif

#endif // DEV_BMI088_H
