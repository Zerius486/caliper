#include "alg_imu_ahrs.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static void Mat3MulVec(const float m[9], const float v[3], float out[3])
{
  float x = v[0], y = v[1], z = v[2];
  out[0] = m[0] * x + m[1] * y + m[2] * z;
  out[1] = m[3] * x + m[4] * y + m[5] * z;
  out[2] = m[6] * x + m[7] * y + m[8] * z;
}

static float Vec3Norm(const float v[3])
{
  return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static bool Vec3Finite(const float v[3])
{
  return v != NULL && isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static void AhrsResetCalibAccum(ImuAhrs *ahrs)
{
  ahrs->calib_count = 0U;
  memset(ahrs->calib_gyro_sum, 0, sizeof(ahrs->calib_gyro_sum));
  memset(ahrs->calib_gyro_min, 0, sizeof(ahrs->calib_gyro_min));
  memset(ahrs->calib_gyro_max, 0, sizeof(ahrs->calib_gyro_max));
  memset(ahrs->calib_accel_sum, 0, sizeof(ahrs->calib_accel_sum));
  ahrs->calib_gnorm_sum = 0.0f;
  ahrs->calib_gnorm_min = 0.0f;
  ahrs->calib_gnorm_max = 0.0f;
}

void ImuAhrsConfigInit(ImuAhrsConfig *cfg, float dt)
{
  if (cfg == NULL)
  {
    return;
  }
  memset(cfg, 0, sizeof(*cfg));
  cfg->dt = (isfinite(dt) && dt > 0.0f) ? dt : 0.001f;
  cfg->gravity = 9.80665f;
  cfg->motion_accel_lpf = 0.02f;
  cfg->calibration_samples = 500U;
  cfg->calib_gyro_motion_threshold = 0.08f;
  cfg->calib_gnorm_motion_threshold = 0.5f;
  cfg->zupt_enabled = true;
  cfg->zupt_window_s = 0.35f;
  cfg->zupt_gyro_threshold = 0.02f;
  cfg->zupt_accel_threshold = 0.25f;
  cfg->zupt_r = 1.0e-3f;
}

bool ImuAhrsInit(ImuAhrs *ahrs, const ImuAhrsConfig *cfg)
{
  if (ahrs == NULL || cfg == NULL)
  {
    return false;
  }
  memset(ahrs, 0, sizeof(*ahrs));

  if (!ImuEskfInit(&ahrs->eskf, cfg->dt, cfg->gravity, cfg->q_diag, cfg->r_diag))
  {
    return false;
  }
  if (!LeverArmInit(&ahrs->lever_arm, cfg->lever_arm, cfg->lever_arm_diff_lpf))
  {
    return false;
  }

  if (cfg->install_matrix != NULL)
  {
    for (uint8_t i = 0U; i < 9U; ++i)
    {
      if (!isfinite(cfg->install_matrix[i]))
      {
        return false;
      }
      ahrs->install_matrix[i] = cfg->install_matrix[i];
    }
  }
  else
  {
    ahrs->install_matrix[0] = 1.0f;
    ahrs->install_matrix[4] = 1.0f;
    ahrs->install_matrix[8] = 1.0f;
  }

  ahrs->accel_scale = 1.0f;
  ahrs->motion_accel_lpf = (isfinite(cfg->motion_accel_lpf) && cfg->motion_accel_lpf >= 0.0f)
                               ? cfg->motion_accel_lpf
                               : 0.0f;
  ahrs->calib_target_samples = cfg->calibration_samples;
  ahrs->calib_gyro_thresh =
      (cfg->calib_gyro_motion_threshold > 0.0f) ? cfg->calib_gyro_motion_threshold : 0.08f;
  ahrs->calib_gnorm_thresh =
      (cfg->calib_gnorm_motion_threshold > 0.0f) ? cfg->calib_gnorm_motion_threshold : 0.5f;
  ahrs->calibrated = (cfg->calibration_samples == 0U);

  ahrs->zupt_enabled = cfg->zupt_enabled;
  ahrs->zupt_window_s = (cfg->zupt_window_s > 0.0f) ? cfg->zupt_window_s : 0.35f;
  ahrs->zupt_gyro_thresh = (cfg->zupt_gyro_threshold > 0.0f) ? cfg->zupt_gyro_threshold : 0.02f;
  ahrs->zupt_accel_thresh = (cfg->zupt_accel_threshold > 0.0f) ? cfg->zupt_accel_threshold : 0.25f;
  ahrs->zupt_r = (cfg->zupt_r > 0.0f) ? cfg->zupt_r : 1.0e-3f;

  ahrs->out.quaternion = QuaternionIdentity();
  ahrs->out.calibrated = ahrs->calibrated;
  ahrs->initialized = true;
  return true;
}

void ImuAhrsReset(ImuAhrs *ahrs)
{
  if (ahrs == NULL || !ahrs->initialized)
  {
    return;
  }
  ImuEskfReset(&ahrs->eskf);
  LeverArmReset(&ahrs->lever_arm);
  ahrs->zupt_active = false;
  ahrs->zupt_has_prev = false;
  ahrs->zupt_stationary_s = 0.0f;
  memset(&ahrs->out, 0, sizeof(ahrs->out));
  ahrs->out.quaternion = QuaternionIdentity();
  ahrs->out.calibrated = ahrs->calibrated;
}

bool ImuAhrsStartCalibration(ImuAhrs *ahrs, uint16_t samples)
{
  if (ahrs == NULL || !ahrs->initialized || samples == 0U)
  {
    return false;
  }
  ahrs->calib_target_samples = samples;
  ahrs->calibrated = false;
  ahrs->out.calibrated = false;
  AhrsResetCalibAccum(ahrs);
  return true;
}

bool ImuAhrsUpdate(ImuAhrs *ahrs, const float raw_accel[3], const float raw_gyro[3], float dt)
{
  if (ahrs == NULL || !ahrs->initialized || !Vec3Finite(raw_accel) || !Vec3Finite(raw_gyro))
  {
    return false;
  }

  float step_dt = (isfinite(dt) && dt > 0.0f) ? dt : ahrs->eskf.dt;

  // 1. 非阻塞在线静止标定（不破坏既有有效标定直到整窗静止收敛通过）
  if (!ahrs->calibrated)
  {
    float g_norm = Vec3Norm(raw_accel);
    if (ahrs->calib_count == 0U)
    {
      for (uint8_t i = 0U; i < 3U; ++i)
      {
        ahrs->calib_gyro_min[i] = raw_gyro[i];
        ahrs->calib_gyro_max[i] = raw_gyro[i];
      }
      ahrs->calib_gnorm_min = g_norm;
      ahrs->calib_gnorm_max = g_norm;
    }
    else
    {
      for (uint8_t i = 0U; i < 3U; ++i)
      {
        if (raw_gyro[i] < ahrs->calib_gyro_min[i])
        {
          ahrs->calib_gyro_min[i] = raw_gyro[i];
        }
        if (raw_gyro[i] > ahrs->calib_gyro_max[i])
        {
          ahrs->calib_gyro_max[i] = raw_gyro[i];
        }
      }
      if (g_norm < ahrs->calib_gnorm_min)
      {
        ahrs->calib_gnorm_min = g_norm;
      }
      if (g_norm > ahrs->calib_gnorm_max)
      {
        ahrs->calib_gnorm_max = g_norm;
      }
    }

    // 若窗口内检测到晃动则静默重开标定窗，避免阻塞或误锁定脏零偏
    bool motion_detected =
        ((ahrs->calib_gnorm_max - ahrs->calib_gnorm_min) > ahrs->calib_gnorm_thresh);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      if ((ahrs->calib_gyro_max[i] - ahrs->calib_gyro_min[i]) > ahrs->calib_gyro_thresh)
      {
        motion_detected = true;
      }
    }
    if (motion_detected)
    {
      AhrsResetCalibAccum(ahrs);
      return true;
    }

    for (uint8_t i = 0U; i < 3U; ++i)
    {
      ahrs->calib_gyro_sum[i] += raw_gyro[i];
      ahrs->calib_accel_sum[i] += raw_accel[i];
    }
    ahrs->calib_gnorm_sum += g_norm;
    ahrs->calib_count++;

    if (ahrs->calib_count >= ahrs->calib_target_samples)
    {
      float inv_n = 1.0f / (float)ahrs->calib_count;
      for (uint8_t i = 0U; i < 3U; ++i)
      {
        ahrs->gyro_offset[i] = ahrs->calib_gyro_sum[i] * inv_n;
      }
      float mean_g = ahrs->calib_gnorm_sum * inv_n;
      if (mean_g > 5.0f && mean_g < 15.0f)
      {
        ahrs->accel_scale = ahrs->eskf.gravity / mean_g;
      }

      // 用平均静止重力向量初始化 Roll / Pitch，缩短收敛过渡
      float mean_acc_s[3] = {
          ahrs->calib_accel_sum[0] * inv_n * ahrs->accel_scale,
          ahrs->calib_accel_sum[1] * inv_n * ahrs->accel_scale,
          ahrs->calib_accel_sum[2] * inv_n * ahrs->accel_scale,
      };
      float mean_acc_b[3];
      Mat3MulVec(ahrs->install_matrix, mean_acc_s, mean_acc_b);
      Euler init_e = {
          .roll = atan2f(mean_acc_b[1], mean_acc_b[2]),
          .pitch = atan2f(-mean_acc_b[0],
                          sqrtf(mean_acc_b[1] * mean_acc_b[1] + mean_acc_b[2] * mean_acc_b[2])),
          .yaw = 0.0f,
      };
      float zero_bias[3] = {0.0f, 0.0f, 0.0f};
      (void)ImuEskfSetEuler(&ahrs->eskf, init_e, zero_bias);
      ahrs->calibrated = true;
      ahrs->out.calibrated = true;
    }
    return true;
  }

  // 2. 安装矩阵变换与杆臂补偿
  float unbiased_gyro[3] = {
      raw_gyro[0] - ahrs->gyro_offset[0],
      raw_gyro[1] - ahrs->gyro_offset[1],
      raw_gyro[2] - ahrs->gyro_offset[2],
  };
  float scaled_accel[3] = {
      raw_accel[0] * ahrs->accel_scale,
      raw_accel[1] * ahrs->accel_scale,
      raw_accel[2] * ahrs->accel_scale,
  };
  float gyro_body[3];
  float accel_body[3];
  Mat3MulVec(ahrs->install_matrix, unbiased_gyro, gyro_body);
  Mat3MulVec(ahrs->install_matrix, scaled_accel, accel_body);

  float com_accel[3];
  (void)LeverArmUpdate(&ahrs->lever_arm, accel_body, gyro_body, step_dt, com_accel);

  // 3. ESKF 预测与重力更新
  if (ImuEskfUpdate(&ahrs->eskf, com_accel, gyro_body, step_dt) != kAlgMatrixOk)
  {
    return false;
  }

  // 4. 保守静止零速修正（ZUPT）
  ahrs->zupt_active = false;
  if (ahrs->zupt_enabled)
  {
    float g_norm = Vec3Norm(gyro_body);
    float a_err = fabsf(Vec3Norm(com_accel) - ahrs->eskf.gravity);
    float dg_norm = 0.0f;
    if (ahrs->zupt_has_prev)
    {
      float dg[3] = {
          gyro_body[0] - ahrs->zupt_prev_gyro[0],
          gyro_body[1] - ahrs->zupt_prev_gyro[1],
          gyro_body[2] - ahrs->zupt_prev_gyro[2],
      };
      dg_norm = Vec3Norm(dg);
    }
    ahrs->zupt_prev_gyro[0] = gyro_body[0];
    ahrs->zupt_prev_gyro[1] = gyro_body[1];
    ahrs->zupt_prev_gyro[2] = gyro_body[2];
    ahrs->zupt_has_prev = true;

    if (g_norm < ahrs->zupt_gyro_thresh && dg_norm < ahrs->zupt_gyro_thresh &&
        a_err < ahrs->zupt_accel_thresh)
    {
      if (ahrs->zupt_stationary_s < ahrs->zupt_window_s)
      {
        ahrs->zupt_stationary_s += step_dt;
      }
      if (ahrs->zupt_stationary_s >= ahrs->zupt_window_s)
      {
        if (ImuEskfUpdateZupt(&ahrs->eskf, gyro_body, ahrs->zupt_r) == kAlgMatrixOk)
        {
          ahrs->zupt_active = true;
        }
      }
    }
    else
    {
      ahrs->zupt_stationary_s = 0.0f;
    }
  }

  // 5. 运动加速度去重力与一阶低通
  float raw_motion_body[3] = {
      com_accel[0] - ahrs->eskf.predicted_accel[0],
      com_accel[1] - ahrs->eskf.predicted_accel[1],
      com_accel[2] - ahrs->eskf.predicted_accel[2],
  };
  float alpha =
      (ahrs->motion_accel_lpf > 0.0f) ? (step_dt / (ahrs->motion_accel_lpf + step_dt)) : 1.0f;
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    ahrs->out.motion_accel_body[i] += alpha * (raw_motion_body[i] - ahrs->out.motion_accel_body[i]);
  }
  QuaternionRotateVec(ahrs->eskf.q, ahrs->out.motion_accel_body, ahrs->out.motion_accel_earth);

  ImuEskfGetState(&ahrs->eskf, &ahrs->out.quaternion, &ahrs->out.euler, &ahrs->out.euler_rate,
                  ahrs->out.gyro_bias);
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    ahrs->out.gyro_body[i] = ahrs->eskf.corrected_gyro[i];
    ahrs->out.accel_body[i] = com_accel[i];
  }
  ahrs->out.calibrated = true;
  ahrs->out.zupt_active = ahrs->zupt_active;
  return true;
}

bool ImuAhrsGetOutput(const ImuAhrs *ahrs, ImuAhrsOutput *out)
{
  if (ahrs == NULL || !ahrs->initialized || out == NULL)
  {
    return false;
  }
  *out = ahrs->out;
  return true;
}
