#include "alg_gravity_comp.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

static float SanitizeFinite(float v)
{
  return isfinite(v) ? v : 0.0f;
}

static float ComputeLutSpring(const GravityCompConfig *config, float angle_rad)
{
  if (config->lut_angles == NULL || config->lut_torques == NULL ||
      config->lut_count < 2U)
  {
    return 0.0f;
  }

  uint16_t n = config->lut_count;
  if (angle_rad <= config->lut_angles[0])
  {
    return SanitizeFinite(config->lut_torques[0]);
  }
  if (angle_rad >= config->lut_angles[n - 1U])
  {
    return SanitizeFinite(config->lut_torques[n - 1U]);
  }

  for (uint16_t i = 0U; i + 1U < n; ++i)
  {
    float x0 = config->lut_angles[i];
    float x1 = config->lut_angles[i + 1U];
    if (angle_rad >= x0 && angle_rad <= x1)
    {
      float span = x1 - x0;
      if (!isfinite(span) || span <= 1.0e-9f)
      {
        return SanitizeFinite(config->lut_torques[i]);
      }
      float t = (angle_rad - x0) / span;
      float y0 = SanitizeFinite(config->lut_torques[i]);
      float y1 = SanitizeFinite(config->lut_torques[i + 1U]);
      return y0 + t * (y1 - y0);
    }
  }
  return 0.0f;
}

static float ComputeSpringTorque(const GravityCompConfig *config,
                                 float joint_angle_rad)
{
  float spring_tau = 0.0f;

  switch (config->spring_mode)
  {
  case kSpringCompLinearTorsion:
  {
    float d = joint_angle_rad - SanitizeFinite(config->spring_eq_angle_rad);
    spring_tau = SanitizeFinite(config->spring_tau0) +
                 SanitizeFinite(config->spring_k1) * d;
    break;
  }
  case kSpringCompPolynomial:
  {
    float d = joint_angle_rad - SanitizeFinite(config->spring_eq_angle_rad);
    float d2 = d * d;
    spring_tau = SanitizeFinite(config->spring_tau0) +
                 SanitizeFinite(config->spring_k1) * d +
                 SanitizeFinite(config->spring_k2) * d2 +
                 SanitizeFinite(config->spring_k3) * d2 * d;
    break;
  }
  case kSpringCompLinkage:
  {
    float r1 = config->linkage_r1;
    float r2 = config->linkage_r2;
    if (isfinite(r1) && isfinite(r2) && r1 > 0.0f && r2 > 0.0f)
    {
      float alpha =
          joint_angle_rad + SanitizeFinite(config->linkage_angle_offset);
      float len_sq =
          r1 * r1 + r2 * r2 - 2.0f * r1 * r2 * cosf(alpha);
      float length = (len_sq > 0.0f) ? sqrtf(len_sq) : 0.0f;
      if (length > 1.0e-6f)
      {
        float force = SanitizeFinite(config->linkage_preload) +
                      SanitizeFinite(config->linkage_stiffness) *
                          (length - SanitizeFinite(config->linkage_rest_length));
        if (config->linkage_tension_only && force < 0.0f)
        {
          force = 0.0f;
        }
        float sign = (config->linkage_torque_sign < 0.0f) ? -1.0f : 1.0f;
        spring_tau = sign * force * r1 * r2 * sinf(alpha) / length;
      }
    }
    break;
  }
  case kSpringCompLookupTable:
    spring_tau = ComputeLutSpring(config, joint_angle_rad);
    break;
  case kSpringCompNone:
  default:
    break;
  }

  if (config->custom_spring_fn != NULL)
  {
    spring_tau +=
        SanitizeFinite(config->custom_spring_fn(joint_angle_rad,
                                                config->custom_spring_ctx));
  }

  return SanitizeFinite(spring_tau);
}

static GravityCompOutput FinalizeOutput(const GravityCompConfig *config,
                                        float gravity_tau, float spring_tau)
{
  GravityCompOutput out = {0.0f, 0.0f, 0.0f};
  out.gravity_torque = SanitizeFinite(gravity_tau);
  out.spring_torque = SanitizeFinite(spring_tau);
  float total = out.gravity_torque + out.spring_torque;
  if (isfinite(config->output_limit) && config->output_limit > 0.0f)
  {
    total = MathClamp(total, -config->output_limit, config->output_limit);
  }
  out.total_torque = SanitizeFinite(total);
  return out;
}

/**
 * @brief 使用安全默认值初始化重力与弹性补偿配置
 * @param config 配置指针
 */
void GravityCompConfigInit(GravityCompConfig *config)
{
  if (config == NULL)
  {
    return;
  }
  memset(config, 0, sizeof(*config));
  config->enable_gravity = true;
  config->spring_mode = kSpringCompNone;
  config->linkage_torque_sign = 1.0f;
}

/**
 * @brief 计算 2D 平面关节重力（含质心相位偏角）与弹簧/扭簧非线性补偿
 * @param config 配置指针
 * @param joint_angle_rad 关节相对零位角度（rad）
 * @return 分项及合成限幅后的补偿量
 */
GravityCompOutput GravityCompCalculate(const GravityCompConfig *config,
                                       float joint_angle_rad)
{
  GravityCompOutput out = {0.0f, 0.0f, 0.0f};
  if (config == NULL || !isfinite(joint_angle_rad))
  {
    return out;
  }

  float gravity_tau = 0.0f;
  if (config->enable_gravity && isfinite(config->kg_gravity))
  {
    float phi = SanitizeFinite(config->com_phase_rad);
    gravity_tau = config->kg_gravity * cosf(joint_angle_rad + phi);
  }

  float spring_tau = ComputeSpringTorque(config, joint_angle_rad);
  return FinalizeOutput(config, gravity_tau, spring_tau);
}

/**
 * @brief 计算 3D 坡面感知关节重力（含质心相位偏角）与弹簧/扭簧非线性补偿
 * @note 设世界竖直单位向量在关节连体坐标（X 沿参考杆方向，Z 垂直于参考杆向上）的分量为
 *       (gravity_z_x, gravity_z_z)；在平地（FLU 绕 +Y 旋转 -theta 抬起 +theta）时为
 *       (+sin(theta), cos(theta))，故 gravity_z_z * cos(phi) - gravity_z_x * sin(phi) == cos(theta + phi)。
 * @param config 配置指针
 * @param joint_angle_rad 关节相对机械零位角度（rad，用于弹簧项）
 * @param gravity_z_x 世界竖直轴在连体 X 方向投影
 * @param gravity_z_z 世界竖直轴在连体 Z 方向投影
 * @return 分项及合成限幅后的补偿量
 */
GravityCompOutput GravityCompCalculate3D(const GravityCompConfig *config,
                                         float joint_angle_rad,
                                         float gravity_z_x, float gravity_z_z)
{
  GravityCompOutput out = {0.0f, 0.0f, 0.0f};
  if (config == NULL || !isfinite(joint_angle_rad))
  {
    return out;
  }

  float gravity_tau = 0.0f;
  if (config->enable_gravity && isfinite(config->kg_gravity) &&
      isfinite(gravity_z_x) && isfinite(gravity_z_z))
  {
    float phi = SanitizeFinite(config->com_phase_rad);
    gravity_tau =
        config->kg_gravity * (gravity_z_z * cosf(phi) - gravity_z_x * sinf(phi));
  }

  float spring_tau = ComputeSpringTorque(config, joint_angle_rad);
  return FinalizeOutput(config, gravity_tau, spring_tau);
}
