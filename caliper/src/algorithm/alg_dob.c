#include "alg_dob.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

bool DobInit(DobObject *dob, const DobConfig *config)
{
  if (dob == NULL || config == NULL)
  {
    return false;
  }
  if (!isfinite(config->j_motor) || config->j_motor < 0.0f || !isfinite(config->j_load) ||
      config->j_load < 0.0f || !isfinite(config->reduction_ratio) ||
      !(config->reduction_ratio > 0.0f) || !isfinite(config->torque_constant) ||
      !(config->torque_constant > 0.0f) || !isfinite(config->sampling_time) ||
      !(config->sampling_time > 0.0f) || !isfinite(config->filter_cutoff_hz) ||
      !(config->filter_cutoff_hz > 0.0f) || !isfinite(config->max_compensation) ||
      config->max_compensation < 0.0f)
  {
    return false;
  }

  float j_eq =
      config->j_motor + config->j_load / (config->reduction_ratio * config->reduction_ratio);
  if (!isfinite(j_eq) || !(j_eq > 0.0f))
  {
    return false;
  }

  float wc = ALG_TWO_PI_F * config->filter_cutoff_hz;
  float decay = expf(-wc * config->sampling_time);
  if (!isfinite(decay) || decay < 0.0f || decay >= 1.0f)
  {
    return false;
  }

  memset(dob, 0, sizeof(*dob));
  dob->config = *config;
  dob->j_equivalent = j_eq;
  dob->inv_torque_constant = 1.0f / config->torque_constant;
  dob->filter_decay = decay;
  dob->filter_derivative_gain = (1.0f - decay) / config->sampling_time;
  dob->initialized = true;
  return true;
}

void DobReset(DobObject *dob)
{
  if (dob == NULL)
  {
    return;
  }
  dob->filtered_current = 0.0f;
  dob->filtered_omega = 0.0f;
  dob->estimated_disturbance = 0.0f;
  dob->compensation_current = 0.0f;
  dob->has_sample = false;
}

float DobUpdate(DobObject *dob, float actual_torque_current, float rotor_omega)
{
  if (dob == NULL || !dob->initialized || !isfinite(actual_torque_current) ||
      !isfinite(rotor_omega))
  {
    if (dob != NULL)
    {
      dob->estimated_disturbance = 0.0f;
      dob->compensation_current = 0.0f;
    }
    return 0.0f;
  }

  if (!dob->has_sample)
  {
    dob->filtered_current = actual_torque_current;
    dob->filtered_omega = rotor_omega;
    dob->estimated_disturbance = 0.0f;
    dob->compensation_current = 0.0f;
    dob->has_sample = true;
    return 0.0f;
  }

  float alpha = 1.0f - dob->filter_decay;
  dob->filtered_current += alpha * (actual_torque_current - dob->filtered_current);

  float omega_dot = (rotor_omega - dob->filtered_omega) * dob->filter_derivative_gain;
  dob->filtered_omega += alpha * (rotor_omega - dob->filtered_omega);

  // J * d(omega)/dt = Kt * i - d  =>  d_hat = Q(s)[Kt * i - J * s * omega]
  float disturbance =
      dob->config.torque_constant * dob->filtered_current - dob->j_equivalent * omega_dot;
  dob->estimated_disturbance = disturbance;

  float comp = disturbance * dob->inv_torque_constant;
  if (dob->config.max_compensation > 0.0f)
  {
    comp = MathClamp(comp, -dob->config.max_compensation, dob->config.max_compensation);
  }
  dob->compensation_current = comp;
  return comp;
}
