/**
 * @file alg_imu_ahrs.h
 * @brief 纯 C11 IMU 姿态解算管线（安装矩阵、非阻塞静止标定、杆臂补偿、ESKF 与保守 ZUPT）
 * @note 零 HAL / SPI / PWM 依赖，可脱离硬件在主机端 100% 回放测试。
 */

#ifndef ALG_IMU_AHRS_H
#define ALG_IMU_AHRS_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_attitude.h"
#include "alg_imu_eskf.h"
#include "alg_lever_arm.h"

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float dt;
    float gravity;
    const float *q_diag;
    const float *r_diag;
    const float *install_matrix; // 3x3 row-major（NULL 表示单位阵）
    float lever_arm[3];
    float lever_arm_diff_lpf;
    float motion_accel_lpf;
    // 非阻塞在线零偏标定配置（calibration_samples == 0 表示跳过标定直接运行）
    uint16_t calibration_samples;
    float calib_gyro_motion_threshold;
    float calib_gnorm_motion_threshold;
    // 保守静止 ZUPT 配置
    bool zupt_enabled;
    float zupt_window_s;
    float zupt_gyro_threshold;
    float zupt_accel_threshold;
    float zupt_r;
  } ImuAhrsConfig;

  typedef struct
  {
    Quaternion quaternion;
    Euler euler;
    EulerRate euler_rate;
    float gyro_body[3];
    float accel_body[3];
    float motion_accel_body[3];
    float motion_accel_earth[3];
    float gyro_bias[3];
    bool calibrated;
    bool zupt_active;
  } ImuAhrsOutput;

  typedef struct
  {
    ImuEskfObject eskf;
    LeverArmCompensator lever_arm;
    float install_matrix[9];
    float gyro_offset[3];
    float accel_scale;
    float motion_accel_lpf;

    // 非阻塞标定累积态
    uint16_t calib_target_samples;
    uint16_t calib_count;
    float calib_gyro_thresh;
    float calib_gnorm_thresh;
    float calib_gyro_sum[3];
    float calib_gyro_min[3];
    float calib_gyro_max[3];
    float calib_accel_sum[3];
    float calib_gnorm_sum;
    float calib_gnorm_min;
    float calib_gnorm_max;
    bool calibrated;

    // 保守静止 ZUPT 状态
    bool zupt_enabled;
    bool zupt_active;
    bool zupt_has_prev;
    float zupt_window_s;
    float zupt_stationary_s;
    float zupt_gyro_thresh;
    float zupt_accel_thresh;
    float zupt_r;
    float zupt_prev_gyro[3];

    ImuAhrsOutput out;
    bool initialized;
  } ImuAhrs;

  void ImuAhrsConfigInit(ImuAhrsConfig *cfg, float dt);
  bool ImuAhrsInit(ImuAhrs *ahrs, const ImuAhrsConfig *cfg);
  void ImuAhrsReset(ImuAhrs *ahrs);
  bool ImuAhrsStartCalibration(ImuAhrs *ahrs, uint16_t samples);
  bool ImuAhrsUpdate(ImuAhrs *ahrs, const float raw_accel[3], const float raw_gyro[3], float dt);
  bool ImuAhrsGetOutput(const ImuAhrs *ahrs, ImuAhrsOutput *out);

#ifdef __cplusplus
}
#endif

#endif // ALG_IMU_AHRS_H
