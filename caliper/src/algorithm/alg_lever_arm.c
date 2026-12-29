#include "alg_lever_arm.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static void Cross3(const float a[3], const float b[3], float out[3])
{
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

static bool Vec3Finite(const float v[3])
{
  return v != NULL && isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

bool LeverArmInit(LeverArmCompensator *comp, const float lever_arm[3], float diff_lpf_tau)
{
  if (comp == NULL || !Vec3Finite(lever_arm) || !isfinite(diff_lpf_tau) || diff_lpf_tau < 0.0f)
  {
    return false;
  }
  memset(comp, 0, sizeof(*comp));
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    comp->lever_arm[i] = lever_arm[i];
    comp->prev_lever_arm[i] = lever_arm[i];
  }
  comp->diff_lpf_tau = diff_lpf_tau;
  comp->arm_static = true;
  return true;
}

void LeverArmReset(LeverArmCompensator *comp)
{
  if (comp == NULL)
  {
    return;
  }
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    comp->prev_lever_arm[i] = comp->lever_arm[i];
    comp->lever_arm_vel[i] = 0.0f;
    comp->prev_lever_arm_vel[i] = 0.0f;
    comp->lever_arm_acc[i] = 0.0f;
    comp->prev_gyro[i] = 0.0f;
    comp->gyro_dot[i] = 0.0f;
  }
  comp->initialized = false;
  comp->arm_static = true;
}

bool LeverArmSetArm(LeverArmCompensator *comp, const float lever_arm[3])
{
  if (comp == NULL || !Vec3Finite(lever_arm))
  {
    return false;
  }
  bool changed = false;
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    if (comp->lever_arm[i] != lever_arm[i])
    {
      changed = true;
    }
    comp->lever_arm[i] = lever_arm[i];
  }
  if (changed)
  {
    comp->arm_static = false;
  }
  return true;
}

bool LeverArmUpdate(LeverArmCompensator *comp, const float accel[3], const float gyro[3], float dt,
                    float out_accel[3])
{
  if (comp == NULL || !Vec3Finite(accel) || !Vec3Finite(gyro) || out_accel == NULL ||
      !isfinite(dt) || !(dt > 0.0f))
  {
    return false;
  }

  float r[3] = {comp->lever_arm[0], comp->lever_arm[1], comp->lever_arm[2]};
  if (r[0] == 0.0f && r[1] == 0.0f && r[2] == 0.0f && comp->arm_static)
  {
    out_accel[0] = accel[0];
    out_accel[1] = accel[1];
    out_accel[2] = accel[2];
    return true;
  }

  float alpha = (comp->diff_lpf_tau > 0.0f) ? (dt / (comp->diff_lpf_tau + dt)) : 1.0f;
  float inv_dt = 1.0f / dt;

  if (!comp->initialized)
  {
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      comp->prev_gyro[i] = gyro[i];
      comp->prev_lever_arm[i] = r[i];
      comp->gyro_dot[i] = 0.0f;
      comp->lever_arm_vel[i] = 0.0f;
      comp->prev_lever_arm_vel[i] = 0.0f;
      comp->lever_arm_acc[i] = 0.0f;
    }
    comp->initialized = true;
  }
  else
  {
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      float raw_gd = (gyro[i] - comp->prev_gyro[i]) * inv_dt;
      comp->gyro_dot[i] += alpha * (raw_gd - comp->gyro_dot[i]);
      comp->prev_gyro[i] = gyro[i];
    }

    if (!comp->arm_static)
    {
      bool still_moving = false;
      for (uint8_t i = 0U; i < 3U; ++i)
      {
        float raw_v = (r[i] - comp->prev_lever_arm[i]) * inv_dt;
        comp->lever_arm_vel[i] += alpha * (raw_v - comp->lever_arm_vel[i]);
        float raw_a = (comp->lever_arm_vel[i] - comp->prev_lever_arm_vel[i]) * inv_dt;
        comp->lever_arm_acc[i] += alpha * (raw_a - comp->lever_arm_acc[i]);
        comp->prev_lever_arm[i] = r[i];
        comp->prev_lever_arm_vel[i] = comp->lever_arm_vel[i];
        if (fabsf(comp->lever_arm_vel[i]) > 1.0e-5f || fabsf(comp->lever_arm_acc[i]) > 1.0e-4f)
        {
          still_moving = true;
        }
      }
      if (!still_moving)
      {
        comp->arm_static = true;
      }
    }
  }

  // a_com = a_imu + alpha x r + omega x (omega x r) + 2*(omega x r_dot) + r_ddot
  float tangential[3];
  float omega_cross_r[3];
  float centripetal[3];
  Cross3(comp->gyro_dot, r, tangential);
  Cross3(gyro, r, omega_cross_r);
  Cross3(gyro, omega_cross_r, centripetal);

  if (comp->arm_static)
  {
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      out_accel[i] = accel[i] + tangential[i] + centripetal[i];
    }
  }
  else
  {
    float coriolis[3];
    Cross3(gyro, comp->lever_arm_vel, coriolis);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      out_accel[i] =
          accel[i] + tangential[i] + centripetal[i] + 2.0f * coriolis[i] + comp->lever_arm_acc[i];
    }
  }
  return true;
}
