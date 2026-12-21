#ifndef DEV_BMI088_H
#define DEV_BMI088_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_imu_eskf.h"
#include "alg_motion.h"
#include "alg_pid.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

// BMI088初始化和运行状态
typedef enum
{
  kBmi088NoError = 0x00,                // 无错误
  kBmi088AccelPowerControlError = 0x01, // 加速度计电源控制配置失败
  kBmi088AccelPowerConfigError = 0x02,  // 加速度计电源模式配置失败
  kBmi088AccelConfigError = 0x03,       // 加速度计采样配置失败
  kBmi088AccelRangeError = 0x04,        // 加速度计量程配置失败
  kBmi088AccelIntConfigError = 0x05,    // 加速度计中断电气配置失败
  kBmi088AccelIntMapError = 0x06,       // 加速度计中断映射失败
  kBmi088GyroRangeError = 0x07,         // 陀螺仪量程配置失败
  kBmi088GyroBandwidthError = 0x08,     // 陀螺仪带宽配置失败
  kBmi088GyroPowerModeError = 0x09,     // 陀螺仪电源模式配置失败
  kBmi088GyroDataReadyError = 0x0A,     // 陀螺仪数据就绪配置失败
  kBmi088GyroIntConfigError = 0x0B,     // 陀螺仪中断电气配置失败
  kBmi088GyroIntMapError = 0x0C,        // 陀螺仪中断映射失败
  kBmi088ImuEskfInitError = 0x20,       // IMU ESKF初始化失败
  kBmi088ImuEskfUpdateError = 0x21,     // IMU ESKF更新失败
  kBmi088HeaterConfigError = 0x22,      // 恒温控制配置失败
  kBmi088CalibrateMotionError = 0x23,   // 标定过程中检测到运动
  kBmi088NoSensor = 0xFF,               // 未检测到传感器或对象无效
} Bmi088Status;

// BMI088加速度计量程
typedef enum
{
  kBmi088AccelRange3g = 0, // +/-3g
  kBmi088AccelRange6g,     // +/-6g
  kBmi088AccelRange12g,    // +/-12g
  kBmi088AccelRange24g,    // +/-24g
} Bmi088AccelRange;

// BMI088陀螺仪量程
typedef enum
{
  kBmi088GyroRange2000Dps = 0, // +/-2000 deg/s
  kBmi088GyroRange1000Dps,     // +/-1000 deg/s
  kBmi088GyroRange500Dps,      // +/-500 deg/s
  kBmi088GyroRange250Dps,      // +/-250 deg/s
  kBmi088GyroRange125Dps,      // +/-125 deg/s
} Bmi088GyroRange;

typedef struct
{
  int16_t accel[3];    // 加速度原始值
  int16_t gyro[3];     // 陀螺仪原始值
  int16_t temperature; // 温度原始值
} Bmi088RawData;

// BMI088在线标定结果
typedef struct
{
  bool is_valid;               // 标定结果有效标志
  uint16_t sample_count;       // 标定采样次数
  float g_norm;                // 标定得到的重力模长（m/s^2）
  float g_norm_range;          // 标定期间重力模长波动
  float gyro_range[3];         // 标定期间三轴陀螺波动
  float temperature_when_cali; // 标定时温度（℃）
} Bmi088Calibration;

// BMI088 SPI 片选引脚配置（解耦具体开发板引脚宏）
typedef struct
{
  GPIO_TypeDef *accel_cs_port; // 加速度计片选 GPIO 端口
  uint16_t accel_cs_pin;       // 加速度计片选 GPIO 引脚
  GPIO_TypeDef *gyro_cs_port;  // 陀螺仪片选 GPIO 端口
  uint16_t gyro_cs_pin;        // 陀螺仪片选 GPIO 引脚
} Bmi088SpiPins;

// BMI088 IMU封装配置
typedef struct
{
  Bmi088SpiPins cs_pins;                 // SPI 片选引脚配置
  float dt;                              // EKF采样周期（s）
  float gravity;                         // 重力加速度（m/s^2）
  const float *q_diag;                   // ESKF过程噪声对角线，传NULL使用默认值
  const float *r_diag;                   // ESKF观测噪声对角线，传NULL使用默认值
  bool is_heater_enabled;                // 是否启用内部恒温控制
  PidConfig *heater_pid_config;          // 恒温PID配置
  TIM_HandleTypeDef *heater_htim;        // 加热片PWM定时器
  uint32_t heater_channel;               // 加热片PWM通道
  float heater_target_temperature;       // 目标温度（℃）
  uint32_t heater_warmup_timeout_ms;     // 标定前可选预热超时（ms，0 表示不阻塞等待）
  float heater_warmup_tolerance_c;       // 预热到位温度容差（℃，<=0 默认 1.5℃）
  uint16_t temp_read_divider;            // 温度读取降频系数（0 使用默认 50，1 kHz 下 20 Hz）
  bool is_auto_calibrate_enabled;        // 初始化时是否在线标定
  uint16_t calibration_sample_count;     // 在线标定采样次数
  uint32_t calibration_sample_delay_ms;  // 在线标定采样间隔（ms）
  float g_norm_motion_threshold;         // 标定重力波动阈值
  float gyro_motion_threshold;           // 标定陀螺波动阈值
  bool is_init_euler_from_accel_enabled; // 是否用加速度初始化roll/pitch
  uint16_t init_euler_sample_count;      // 初始姿态加速度采样次数
  uint32_t init_euler_sample_delay_ms;   // 初始姿态采样间隔（ms）
  const float *install_matrix;           // 传感器到机体系安装矩阵
  float motion_accel_lpf;                // 运动加速度低通时间常数（s）
  float lever_arm[3];                    // 机体系下IMU指向质心的杆臂向量（m）
  float lever_arm_diff_lpf;              // 杆臂/角速度微分一阶低通时间常数（s）
  bool is_zupt_enabled;                  // 是否启用保守静止零速修正（ZUPT）
  uint32_t zupt_window_ms;               // 连续静止确认时长（ms，0 使用默认 300ms）
  float zupt_gyro_threshold;             // 静止角速度及变化阈值（rad/s）
  float zupt_accel_threshold;            // 静止加计模长误差阈值（m/s²）
  float zupt_r;                          // ZUPT 观测噪声方差（(rad/s)²）
} Bmi088ImuConfig;

typedef struct
{
  SPI_HandleTypeDef *hspi;         // SPI句柄
  Bmi088SpiPins cs_pins;           // SPI 片选引脚配置
  Bmi088Status status;             // 当前状态
  Bmi088AccelRange accel_range;    // 加速度计量程
  Bmi088GyroRange gyro_range;      // 陀螺仪量程
  float accel_sensitivity;         // 加速度换算系数
  float gyro_sensitivity;          // 角速度换算系数
  float accel[3];                  // m/s^2
  float gyro[3];                   // rad/s
  float gyro_offset[3];            // 传感器坐标系零偏（rad/s）
  float accel_scale;               // 加速度整体比例修正
  float g_norm;                    // 标定得到的重力模长（m/s^2）
  float temperature;               // degC
  Bmi088RawData raw;               // 原始数据
  Bmi088Calibration calibration;   // 最近一次在线标定结果
  bool is_inited;                  // 初始化完成标志
  bool is_gyro_offset_inited;      // 陀螺仪零偏初始化标志
  uint16_t temp_read_divider;      // 温度寄存器读取降频系数（>=1）
  uint16_t temp_read_counter;      // 温度读取分频计数（初值0确保首拍必读）
  bool temp_updated_this_step;     // 本拍是否实际读取并更新温度
  ImuEskfObject imu_eskf;          // 内部无奇点四元数 ESKF 对象
  Quaternion quaternion;           // ESKF 输出名义姿态四元数（机体系->世界系）
  Euler euler;                     // ESKF 输出欧拉角（rad）
  EulerRate euler_rate;            // ESKF 输出欧拉角速度（rad/s）
  float gyro_bias[3];              // ESKF 估计陀螺零偏（rad/s）
  float corrected_accel[3];        // 安装误差修正后的加速度（m/s^2）
  float corrected_gyro[3];         // 安装误差修正后的角速度（rad/s）
  float com_accel[3];              // 杆臂补偿后的质心加速度（机体系，m/s^2）
  float motion_accel_body[3];      // 机体系运动加速度（m/s^2）
  float motion_accel_earth[3];     // 地面系运动加速度（m/s^2）
  float install_matrix[9];         // 传感器到机体系安装修正矩阵
  float motion_accel_lpf;          // 运动加速度低通时间常数（s）
  LeverArmCompensator lever_arm;   // 刚体杆臂效应补偿器
  uint32_t update_count;           // IMU更新计数
  AlgMatrixStatus imu_eskf_status; // 最近一次 ESKF 更新状态
  bool is_imu_enabled;             // IMU ESKF 使能标志
  bool is_data_ready;              // 已完成至少一次IMU更新
  bool is_zupt_enabled;            // ZUPT 使能标志
  bool zupt_active;                // 当前是否处于静止 ZUPT 修正态
  bool zupt_has_prev_gyro;         // 是否已缓存上一拍角速度
  uint32_t zupt_window_ms;         // 连续静止确认时长（ms）
  float zupt_stationary_ms;        // 当前累计静止时长（ms）
  float zupt_gyro_threshold;       // 静止角速度阈值（rad/s）
  float zupt_accel_threshold;      // 静止加计模长误差阈值（m/s²）
  float zupt_r;                    // ZUPT 观测噪声方差
  float zupt_prev_gyro[3];         // 上一拍修正角速度（rad/s）
  PidObject heater_pid;            // 恒温控制PID
  TIM_HandleTypeDef *heater_htim;  // 加热片PWM定时器
  uint32_t heater_channel;         // 加热片PWM通道
  float heater_target_temperature; // 目标温度（℃）
  float heater_duty_ratio;         // 最近一次恒温控制占空比
  bool is_heater_enabled;          // 恒温控制使能标志
  PeripheralGuard guard;           // 统一外设生命周期守护对象
} Bmi088Object;

extern Bmi088Object g_bmi088;

// API函数声明
void Bmi088ImuConfigInit(Bmi088ImuConfig *config, float dt);
Bmi088Status Bmi088Init(Bmi088Object *bmi088, SPI_HandleTypeDef *hspi,
                        const Bmi088SpiPins *cs_pins);
Bmi088Status Bmi088Update(Bmi088Object *bmi088);
Bmi088Status Bmi088ImuInit(Bmi088Object *bmi088, SPI_HandleTypeDef *hspi,
                           const Bmi088ImuConfig *config);
Bmi088Status Bmi088ImuUpdate(Bmi088Object *bmi088);
void Bmi088ImuReset(Bmi088Object *bmi088);
void Bmi088SetTempReadDivider(Bmi088Object *bmi088, uint16_t divider);
void Bmi088ImuSetEskfQr(Bmi088Object *bmi088,
                        const float q_diag[kEskfImuStateSize],
                        const float r_diag[kEskfImuMeasSize]);
Quaternion Bmi088ImuGetQuaternion(const Bmi088Object *bmi088);
void Bmi088ImuSetZuptEnabled(Bmi088Object *bmi088, bool enabled);
void Bmi088ImuSetInstallMatrix(Bmi088Object *bmi088,
                               const float install_matrix[9]);
void Bmi088ImuSetMotionAccelLpf(Bmi088Object *bmi088, float lpf);
void Bmi088ImuSetLeverArm(Bmi088Object *bmi088, const float lever_arm[3],
                           float diff_lpf_tau);
void Bmi088ImuUpdateLeverArm(Bmi088Object *bmi088, const float lever_arm[3]);
Bmi088Status Bmi088ImuCalibrate(Bmi088Object *bmi088, uint16_t sample_count,
                                uint32_t sample_delay_ms,
                                float g_norm_motion_threshold,
                                float gyro_motion_threshold);
void Bmi088SetGyroOffset(Bmi088Object *bmi088, const float gyro_offset[3]);
Bmi088Status Bmi088CalibrateGyroOffset(Bmi088Object *bmi088,
                                       uint16_t sample_count,
                                       uint32_t sample_delay_ms);
void Bmi088HeaterInit(Bmi088Object *bmi088, TIM_HandleTypeDef *htim,
                      uint32_t channel, PidConfig *pid_config,
                      float target_temperature);
void Bmi088HeaterDisable(Bmi088Object *bmi088);
float Bmi088HeaterControl(Bmi088Object *bmi088);

#endif // DEV_BMI088_H
