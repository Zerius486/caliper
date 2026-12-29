#include "alg_gravity_comp.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

static float ComputeLutSpring(const GravityCompConfig *cfg, float angle)
{
  if (cfg->lut_angles == NULL || cfg->lut_torques == NULL || cfg->lut_count == 0U)
  {
    return 0.0f;
  }

  // 校验端点及表项有限性与严格单调性
  for (uint16_t i = 0U; i < cfg->lut_count; ++i)
  {
    if (!isfinite(cfg->lut_angles[i]) || !isfinite(cfg->lut_torques[i]))
    {
      return 0.0f;
    }
    if (i > 0U && !(cfg->lut_angles[i] > cfg->lut_angles[i - 1U]))
    {
      return 0.0f;
    }
  }

  if (cfg->lut_count == 1U || angle <= cfg->lut_angles[0])
  {
    return cfg->lut_torques[0];
  }
  uint16_t last = (uint16_t)(cfg->lut_count - 1U);
  if (angle >= cfg->lut_angles[last])
  {
    return cfg->lut_torques[last];
  }

  // 二分查找所在区间
  uint16_t lo = 0U;
  uint16_t hi = last;
  while ((uint32_t)(hi - lo) > 1U)
  {
    uint16_t mid = (uint16_t)(lo + (hi - lo) / 2U);
    if (angle < cfg->lut_angles[mid])
    {
      hi = mid;
    }
    else
    {
      lo = mid;
    }
  }

  float t = (angle - cfg->lut_angles[lo]) / (cfg->lut_angles[hi] - cfg->lut_angles[lo]);
  return cfg->lut_torques[lo] + t * (cfg->lut_torques[hi] - cfg->lut_torques[lo]);
}

static float ComputeLinkageSpring(const GravityCompConfig *cfg, float angle)
{
  if (!isfinite(cfg->linkage_r1) || !isfinite(cfg->linkage_r2) || !(cfg->linkage_r1 > 0.0f) ||
      !(cfg->linkage_r2 > 0.0f) || !isfinite(cfg->linkage_angle_offset) ||
      !isfinite(cfg->linkage_rest_length) || !isfinite(cfg->linkage_stiffness) ||
      !isfinite(cfg->linkage_preload))
  {
    return 0.0f;
  }

  float alpha = angle + cfg->linkage_angle_offset;
  // 用 (r1 - r2)^2 + 4*r1*r2*sin^2(alpha/2) 替代余弦定理，消除 r1≈r2 且 alpha≈0 时的相减精度损失
  float dr = cfg->linkage_r1 - cfg->linkage_r2;
  float sh = sinf(0.5f * alpha);
  float len_sq = dr * dr + 4.0f * cfg->linkage_r1 * cfg->linkage_r2 * sh * sh;
  if (!(len_sq > 1.0e-12f))
  {
    return 0.0f;
  }
  float len = sqrtf(len_sq);
  float force = cfg->linkage_preload + cfg->linkage_stiffness * (len - cfg->linkage_rest_length);
  if (cfg->linkage_tension_only && force < 0.0f)
  {
    force = 0.0f;
  }

  float moment_arm = (cfg->linkage_r1 * cfg->linkage_r2 * sinf(alpha)) / len;
  float sign =
      (isfinite(cfg->linkage_torque_sign) && cfg->linkage_torque_sign < 0.0f) ? -1.0f : 1.0f;
  return sign * force * moment_arm;
}

static float ComputeSpringTorque(const GravityCompConfig *cfg, float angle)
{
  float tau = 0.0f;
  float d = angle - (isfinite(cfg->spring_eq_angle_rad) ? cfg->spring_eq_angle_rad : 0.0f);

  switch (cfg->spring_mode)
  {
  case kSpringCompLinearTorsion:
    if (isfinite(cfg->spring_tau0) && isfinite(cfg->spring_k1))
    {
      tau = cfg->spring_tau0 + cfg->spring_k1 * d;
    }
    break;
  case kSpringCompPolynomial:
    if (isfinite(cfg->spring_tau0) && isfinite(cfg->spring_k1) && isfinite(cfg->spring_k2) &&
        isfinite(cfg->spring_k3))
    {
      tau = cfg->spring_tau0 + d * (cfg->spring_k1 + d * (cfg->spring_k2 + d * cfg->spring_k3));
    }
    break;
  case kSpringCompLinkage:
    tau = ComputeLinkageSpring(cfg, angle);
    break;
  case kSpringCompLookupTable:
    tau = ComputeLutSpring(cfg, angle);
    break;
  case kSpringCompNone:
  default:
    break;
  }

  if (cfg->custom_spring_fn != NULL)
  {
    float extra = cfg->custom_spring_fn(angle, cfg->custom_spring_ctx);
    if (isfinite(extra))
    {
      tau += extra;
    }
  }
  return isfinite(tau) ? tau : 0.0f;
}

static GravityCompOutput FinalizeOutput(const GravityCompConfig *cfg, float g_tau, float s_tau)
{
  GravityCompOutput out = {0.0f, 0.0f, 0.0f};
  out.gravity_torque = isfinite(g_tau) ? g_tau : 0.0f;
  out.spring_torque = isfinite(s_tau) ? s_tau : 0.0f;
  float total = out.gravity_torque + out.spring_torque;
  if (isfinite(cfg->output_limit) && cfg->output_limit > 0.0f)
  {
    total = MathClamp(total, -cfg->output_limit, cfg->output_limit);
  }
  out.total_torque = isfinite(total) ? total : 0.0f;
  return out;
}

void GravityCompConfigInit(GravityCompConfig *config)
{
  if (config == NULL)
  {
    return;
  }
  memset(config, 0, sizeof(*config));
  config->linkage_torque_sign = 1.0f;
}

GravityCompOutput GravityCompCalculate(const GravityCompConfig *config, float joint_angle_rad)
{
  GravityCompOutput zero = {0.0f, 0.0f, 0.0f};
  if (config == NULL || !isfinite(joint_angle_rad))
  {
    return zero;
  }

  float g_tau = 0.0f;
  if (config->enable_gravity && isfinite(config->kg_gravity) && isfinite(config->com_phase_rad))
  {
    g_tau = config->kg_gravity * cosf(joint_angle_rad + config->com_phase_rad);
  }
  float s_tau = ComputeSpringTorque(config, joint_angle_rad);
  return FinalizeOutput(config, g_tau, s_tau);
}

GravityCompOutput GravityCompCalculate3D(const GravityCompConfig *config, float joint_angle_rad,
                                         float gravity_z_x, float gravity_z_z)
{
  GravityCompOutput zero = {0.0f, 0.0f, 0.0f};
  if (config == NULL || !isfinite(joint_angle_rad) || !isfinite(gravity_z_x) ||
      !isfinite(gravity_z_z))
  {
    return zero;
  }

  float g_tau = 0.0f;
  if (config->enable_gravity && isfinite(config->kg_gravity) && isfinite(config->com_phase_rad))
  {
    // 右手 FLU 系下绕 +Y 低头 pitch = theta，单位重力在 XZ 平面投影为 (+sin(theta), cos(theta))
    float c_phi = cosf(config->com_phase_rad);
    float s_phi = sinf(config->com_phase_rad);
    g_tau = config->kg_gravity * (gravity_z_z * c_phi - gravity_z_x * s_phi);
  }
  float s_tau = ComputeSpringTorque(config, joint_angle_rad);
  return FinalizeOutput(config, g_tau, s_tau);
}
