#include "alg_feedforward.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

static float SanitizeOrZero(float v)
{
  return isfinite(v) ? v : 0.0f;
}

void GimbalFeedforwardConfigInit(GimbalFeedforwardConfig *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  memset(cfg, 0, sizeof(*cfg));
  cfg->coulomb_smooth_omega = 0.1f;
}

bool GimbalFeedforwardInit(GimbalFeedforward *ff, const GimbalFeedforwardConfig *config)
{
  if (ff == NULL || config == NULL)
  {
    return false;
  }
  memset(ff, 0, sizeof(*ff));
  ff->config = *config;
  ff->config.kv_vel = SanitizeOrZero(config->kv_vel);
  ff->config.ka_acc = SanitizeOrZero(config->ka_acc);
  ff->config.kv_viscous = SanitizeOrZero(config->kv_viscous);
  ff->config.kc_coulomb = SanitizeOrZero(config->kc_coulomb);
  ff->config.coulomb_smooth_omega =
      (isfinite(config->coulomb_smooth_omega) && config->coulomb_smooth_omega > 0.0f)
          ? config->coulomb_smooth_omega
          : 0.1f;
  ff->config.kg_gravity = SanitizeOrZero(config->kg_gravity);
  ff->config.gravity_zero_angle = SanitizeOrZero(config->gravity_zero_angle);
  ff->config.omega_ff_limit = (isfinite(config->omega_ff_limit) && config->omega_ff_limit > 0.0f)
                                  ? config->omega_ff_limit
                                  : 0.0f;
  ff->config.acc_ff_limit =
      (isfinite(config->acc_ff_limit) && config->acc_ff_limit > 0.0f) ? config->acc_ff_limit : 0.0f;
  ff->config.output_ff_limit = (isfinite(config->output_ff_limit) && config->output_ff_limit > 0.0f)
                                   ? config->output_ff_limit
                                   : 0.0f;
  ff->config.lpf_cutoff_hz = (isfinite(config->lpf_cutoff_hz) && config->lpf_cutoff_hz > 0.0f)
                                 ? config->lpf_cutoff_hz
                                 : 0.0f;
  ff->initialized = true;
  return true;
}

void GimbalFeedforwardReset(GimbalFeedforward *ff)
{
  if (ff == NULL)
  {
    return;
  }
  ff->omega_filtered = 0.0f;
  ff->accel_filtered = 0.0f;
  memset(&ff->last_output, 0, sizeof(ff->last_output));
}

void GimbalFeedforwardSetEnabled(GimbalFeedforward *ff, bool enabled)
{
  if (ff == NULL)
  {
    return;
  }
  ff->config.enabled = enabled;
  if (!enabled)
  {
    GimbalFeedforwardReset(ff);
  }
}

bool GimbalFeedforwardLoadSysidModel(GimbalFeedforward *ff, const SysidModel *model,
                                     float torque_constant)
{
  if (ff == NULL || !ff->initialized || model == NULL || !isfinite(torque_constant) ||
      !(torque_constant > 0.0f) || !isfinite(model->inertia) || model->inertia <= 0.0f ||
      !isfinite(model->viscous) || model->viscous < 0.0f || !isfinite(model->friction) ||
      model->friction < 0.0f)
  {
    return false;
  }

  ff->config.ka_acc = model->inertia * torque_constant;
  ff->config.kv_viscous = model->viscous * torque_constant;
  ff->config.kc_coulomb = model->friction * torque_constant;

  if (isfinite(model->gravity_amplitude) && model->gravity_amplitude > 0.0f &&
      isfinite(model->gravity_zero_angle))
  {
    ff->config.kg_gravity = model->gravity_amplitude * torque_constant;
    ff->config.gravity_zero_angle = model->gravity_zero_angle;
  }
  else
  {
    // 加载无重力辨识模型时显式清零旧重力幅值，避免残留污染
    ff->config.kg_gravity = 0.0f;
    ff->config.gravity_zero_angle = 0.0f;
  }
  return true;
}

GimbalFeedforwardOutput GimbalFeedforwardCalculate(GimbalFeedforward *ff, float target_omega,
                                                   float target_accel, float current_angle,
                                                   float dt)
{
  GimbalFeedforwardOutput out = {0.0f, 0.0f, 0.0f, 0.0f};
  if (ff == NULL || !ff->initialized || !ff->config.enabled || !isfinite(dt) || !(dt > 0.0f) ||
      !isfinite(target_omega) || !isfinite(target_accel) || !isfinite(current_angle))
  {
    if (ff != NULL)
    {
      ff->last_output = out;
    }
    return out;
  }

  if (ff->config.acc_ff_limit > 0.0f)
  {
    target_accel = MathClamp(target_accel, -ff->config.acc_ff_limit, ff->config.acc_ff_limit);
  }

  float alpha = 1.0f;
  if (ff->config.lpf_cutoff_hz > 0.0f)
  {
    float tau = 1.0f / (ALG_TWO_PI_F * ff->config.lpf_cutoff_hz);
    alpha = dt / (tau + dt);
  }
  ff->omega_filtered += alpha * (target_omega - ff->omega_filtered);
  ff->accel_filtered += alpha * (target_accel - ff->accel_filtered);

  if (ff->config.enable_velocity_ff)
  {
    float w_ff = ff->config.kv_vel * ff->omega_filtered;
    if (ff->config.omega_ff_limit > 0.0f)
    {
      w_ff = MathClamp(w_ff, -ff->config.omega_ff_limit, ff->config.omega_ff_limit);
    }
    out.omega_ff = w_ff;
  }

  float accel_ff = 0.0f;
  float dist_ff = 0.0f;

  if (ff->config.enable_dynamic_ff)
  {
    accel_ff = ff->config.ka_acc * ff->accel_filtered;
    // 用 x / sqrt(1 + x^2)（硬件单指令 VSQRT.F32）替代慢速 tanhf 平滑符号函数
    float x = ff->omega_filtered / ff->config.coulomb_smooth_omega;
    float smooth_sign = x / sqrtf(1.0f + x * x);
    dist_ff += ff->config.kv_viscous * ff->omega_filtered + ff->config.kc_coulomb * smooth_sign;
  }

  if (ff->config.enable_gravity_ff)
  {
    dist_ff += ff->config.kg_gravity * cosf(current_angle + ff->config.gravity_zero_angle);
  }

  float total = accel_ff + dist_ff;
  if (ff->config.output_ff_limit > 0.0f && fabsf(total) > ff->config.output_ff_limit)
  {
    // 联合等比缩放，保证 out.accel_ff + out.dist_ff == out.output_ff 严格一致
    float scale = ff->config.output_ff_limit / fabsf(total);
    accel_ff *= scale;
    dist_ff *= scale;
    total = accel_ff + dist_ff;
  }

  out.accel_ff = accel_ff;
  out.dist_ff = dist_ff;
  out.output_ff = total;
  ff->last_output = out;
  return out;
}
