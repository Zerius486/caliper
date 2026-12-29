#include "alg_ladrc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

static bool LadrcRecomputeGains(LadrcObject *ladrc)
{
  float h = ladrc->dt;
  float alpha = -expm1f(-ladrc->omega_0 * h);
  float delta = -expm1f(-ladrc->omega_c * h);

  if (!isfinite(alpha) || !isfinite(delta) || !(alpha > 0.0f) || !(delta > 0.0f))
  {
    return false;
  }

  float inv_h = 1.0f / h;
  ladrc->lv1 = alpha * (2.0f - alpha);
  ladrc->lv2 = (alpha * alpha) * inv_h;
  if (ladrc->order == kLadrcOrder1st)
  {
    ladrc->l1 = ladrc->lv1;
    ladrc->l2 = ladrc->lv2;
    ladrc->l3 = 0.0f;
    ladrc->kp = delta * inv_h;
    ladrc->kd = 0.0f;
  }
  else
  {
    float a2 = alpha * alpha;
    float a3 = a2 * alpha;
    ladrc->l1 = alpha * (3.0f - 3.0f * alpha + a2);
    ladrc->l2 = 1.5f * a2 * (2.0f - alpha) * inv_h;
    ladrc->l3 = a3 * inv_h * inv_h;
    ladrc->kp = (delta * delta) * inv_h * inv_h;
    ladrc->kd = 0.5f * delta * (4.0f - delta) * inv_h;
  }
  return true;
}

void LadrcConfigInit(LadrcConfig *cfg, LadrcOrder order, float dt_s)
{
  if (cfg == NULL)
  {
    return;
  }
  memset(cfg, 0, sizeof(*cfg));
  cfg->order = (order == kLadrcOrder2nd) ? kLadrcOrder2nd : kLadrcOrder1st;
  cfg->omega_c = 20.0f;
  cfg->omega_0 = 80.0f;
  cfg->b0 = 100.0f;
  cfg->dt = (isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.001f;
  cfg->output_max = 10.0f;
}

bool LadrcInit(LadrcObject *ladrc, const LadrcConfig *cfg)
{
  if (ladrc == NULL || cfg == NULL)
  {
    return false;
  }
  if ((cfg->order != kLadrcOrder1st && cfg->order != kLadrcOrder2nd) || !isfinite(cfg->omega_0) ||
      !(cfg->omega_0 > 0.0f) || !isfinite(cfg->omega_c) || !(cfg->omega_c > 0.0f) ||
      !isfinite(cfg->b0) || !(cfg->b0 > 0.0f) || !isfinite(cfg->dt) || !(cfg->dt > 0.0f) ||
      !isfinite(cfg->output_max) || !(cfg->output_max > 0.0f))
  {
    return false;
  }

  memset(ladrc, 0, sizeof(*ladrc));
  ladrc->order = cfg->order;
  ladrc->omega_0 = cfg->omega_0;
  ladrc->omega_c = cfg->omega_c;
  ladrc->b0 = cfg->b0;
  ladrc->inv_b0 = 1.0f / cfg->b0;
  ladrc->dt = cfg->dt;
  ladrc->output_max = cfg->output_max;
  ladrc->angle_wrap_enabled = cfg->angle_wrap_enabled;
  ladrc->is_first_run = true;

  if (!LadrcRecomputeGains(ladrc))
  {
    return false;
  }
  ladrc->initialized = true;
  return true;
}

void LadrcReset(LadrcObject *ladrc)
{
  if (ladrc == NULL)
  {
    return;
  }
  ladrc->z1 = 0.0f;
  ladrc->z2 = 0.0f;
  ladrc->z3 = 0.0f;
  ladrc->u_prev = 0.0f;
  ladrc->last_dist_ff = 0.0f;
  ladrc->output = 0.0f;
  ladrc->is_saturated = false;
  ladrc->is_first_run = true;
}

bool LadrcSetBandwidths(LadrcObject *ladrc, float omega_0, float omega_c)
{
  if (ladrc == NULL || !ladrc->initialized || !isfinite(omega_0) || !(omega_0 > 0.0f) ||
      !isfinite(omega_c) || !(omega_c > 0.0f))
  {
    return false;
  }
  float old_w0 = ladrc->omega_0;
  float old_wc = ladrc->omega_c;
  ladrc->omega_0 = omega_0;
  ladrc->omega_c = omega_c;
  if (!LadrcRecomputeGains(ladrc))
  {
    ladrc->omega_0 = old_w0;
    ladrc->omega_c = old_wc;
    return false;
  }
  return true;
}

bool LadrcSetB0(LadrcObject *ladrc, float b0)
{
  if (ladrc == NULL || !ladrc->initialized || !isfinite(b0) || !(b0 > 0.0f))
  {
    return false;
  }
  // 仅更新 b0 与 inv_b0，免去不必要的 expm1f 重算
  ladrc->b0 = b0;
  ladrc->inv_b0 = 1.0f / b0;
  return true;
}

bool LadrcSetDt(LadrcObject *ladrc, float dt_s)
{
  if (ladrc == NULL || !ladrc->initialized || !isfinite(dt_s) || !(dt_s > 0.0f))
  {
    return false;
  }
  float old_dt = ladrc->dt;
  ladrc->dt = dt_s;
  if (!LadrcRecomputeGains(ladrc))
  {
    ladrc->dt = old_dt;
    return false;
  }
  return true;
}

void LadrcSetAngleWrap(LadrcObject *ladrc, bool enabled)
{
  if (ladrc != NULL)
  {
    ladrc->angle_wrap_enabled = enabled;
  }
}

void LadrcTrackOutput(LadrcObject *ladrc, float actual_ladrc_u)
{
  if (ladrc == NULL || !ladrc->initialized || !isfinite(actual_ladrc_u))
  {
    return;
  }
  ladrc->u_prev = MathClamp(actual_ladrc_u, -ladrc->output_max, ladrc->output_max);
}

void LadrcTrackTotalOutput(LadrcObject *ladrc, float actual_total_output)
{
  if (ladrc == NULL || !ladrc->initialized || !isfinite(actual_total_output))
  {
    return;
  }
  ladrc->u_prev = actual_total_output - ladrc->last_dist_ff;
}

float LadrcCalculate(LadrcObject *ladrc, float ref, float feedback)
{
  return LadrcCalculateFull(ladrc, ref, feedback, 0.0f, 0.0f);
}

float LadrcCalculateFull(LadrcObject *ladrc, float ref, float feedback, float ref_accel_ff,
                         float dist_ff)
{
  if (ladrc == NULL || !ladrc->initialized || !isfinite(ref) || !isfinite(feedback) ||
      !isfinite(ref_accel_ff) || !isfinite(dist_ff))
  {
    if (ladrc != NULL)
    {
      ladrc->output = 0.0f;
      ladrc->is_saturated = false;
    }
    return 0.0f;
  }

  float h = ladrc->dt;
  bool wrap = ladrc->angle_wrap_enabled && (ladrc->order == kLadrcOrder2nd);

  if (ladrc->is_first_run)
  {
    ladrc->z1 = wrap ? MathWrapPi(feedback) : feedback;
    ladrc->z2 = 0.0f;
    ladrc->z3 = 0.0f;
    ladrc->u_prev = 0.0f;
    ladrc->is_first_run = false;
  }
  else if (ladrc->order == kLadrcOrder1st)
  {
    // 1 阶 ZOH 当前观测器预测 + 校正
    float z1_pred = ladrc->z1 + h * (ladrc->z2 + ladrc->b0 * ladrc->u_prev);
    float z2_pred = ladrc->z2;
    float e = feedback - z1_pred;
    ladrc->z1 = z1_pred + ladrc->l1 * e;
    ladrc->z2 = z2_pred + ladrc->l2 * e;
  }
  else
  {
    // 2 阶 ZOH 当前观测器预测 + 校正（支持连续环绕角防 ±π 冲击）
    float a_eff = ladrc->z3 + ladrc->b0 * ladrc->u_prev;
    float z1_pred = ladrc->z1 + h * ladrc->z2 + 0.5f * h * h * a_eff;
    if (wrap)
    {
      z1_pred = MathWrapPi(z1_pred);
    }
    float z2_pred = ladrc->z2 + h * a_eff;
    float z3_pred = ladrc->z3;
    float e = wrap ? MathAngleDiff(feedback, z1_pred) : (feedback - z1_pred);
    ladrc->z1 = wrap ? MathWrapPi(z1_pred + ladrc->l1 * e) : (z1_pred + ladrc->l1 * e);
    ladrc->z2 = z2_pred + ladrc->l2 * e;
    ladrc->z3 = z3_pred + ladrc->l3 * e;
  }

  // 双语义前馈：ref_accel_ff 进入 u0 并保留在 u_prev 防被 LESO 抵消；dist_ff 在输出级叠加并从 u_prev 扣除
  float err = wrap ? MathAngleDiff(ref, ladrc->z1) : (ref - ladrc->z1);
  float u0;
  float u_ladrc;
  if (ladrc->order == kLadrcOrder1st)
  {
    u0 = ladrc->kp * err + ref_accel_ff;
    u_ladrc = (u0 - ladrc->z2) * ladrc->inv_b0;
  }
  else
  {
    u0 = ladrc->kp * err - ladrc->kd * ladrc->z2 + ref_accel_ff;
    u_ladrc = (u0 - ladrc->z3) * ladrc->inv_b0;
  }

  float raw_total = u_ladrc + dist_ff;
  float clamped = MathClamp(raw_total, -ladrc->output_max, ladrc->output_max);
  ladrc->output = clamped;
  ladrc->is_saturated = (clamped != raw_total);
  ladrc->last_dist_ff = dist_ff;
  ladrc->u_prev = clamped - dist_ff;
  return clamped;
}

float LadrcCalculateWithVelocity(LadrcObject *ladrc, float ref_pos, float feedback_pos,
                                 float ref_vel, float feedback_vel, float ref_accel_ff,
                                 float dist_ff)
{
  if (ladrc == NULL || !ladrc->initialized || ladrc->order != kLadrcOrder2nd ||
      !isfinite(ref_pos) || !isfinite(feedback_pos) || !isfinite(ref_vel) ||
      !isfinite(feedback_vel) || !isfinite(ref_accel_ff) || !isfinite(dist_ff))
  {
    if (ladrc != NULL)
    {
      ladrc->output = 0.0f;
      ladrc->is_saturated = false;
    }
    return 0.0f;
  }

  float h = ladrc->dt;
  bool wrap = ladrc->angle_wrap_enabled;
  float pos_fb = wrap ? MathWrapPi(feedback_pos) : feedback_pos;

  // 降阶 2 态速度-扰动 ZOH ESO：[z2 = v_hat, z3 = f_hat]，免去对位置二次微分放大噪声
  if (ladrc->is_first_run)
  {
    ladrc->z1 = pos_fb;
    ladrc->z2 = feedback_vel;
    ladrc->z3 = 0.0f;
    ladrc->u_prev = 0.0f;
    ladrc->is_first_run = false;
  }
  else
  {
    float z2_pred = ladrc->z2 + h * (ladrc->z3 + ladrc->b0 * ladrc->u_prev);
    float z3_pred = ladrc->z3;
    float e_v = feedback_vel - z2_pred;
    ladrc->z1 = pos_fb;
    ladrc->z2 = z2_pred + ladrc->lv1 * e_v;
    ladrc->z3 = z3_pred + ladrc->lv2 * e_v;
  }

  float err_p = wrap ? MathAngleDiff(ref_pos, pos_fb) : (ref_pos - pos_fb);
  float err_v = ref_vel - feedback_vel;
  float u0 = ladrc->kp * err_p + ladrc->kd * err_v + ref_accel_ff;
  float u_ladrc = (u0 - ladrc->z3) * ladrc->inv_b0;

  float raw_total = u_ladrc + dist_ff;
  float clamped = MathClamp(raw_total, -ladrc->output_max, ladrc->output_max);
  ladrc->output = clamped;
  ladrc->is_saturated = (clamped != raw_total);
  ladrc->last_dist_ff = dist_ff;
  ladrc->u_prev = clamped - dist_ff;
  return clamped;
}
