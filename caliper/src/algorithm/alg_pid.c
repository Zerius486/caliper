#include "alg_pid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

void PidConfigInit(PidConfig *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  memset(cfg, 0, sizeof(*cfg));
  cfg->sampling_time = 0.001f;
  cfg->output_max = 1.0f;
  cfg->d_lpf_alpha = 1.0f;
}

bool PidInit(PidObject *pid, const PidConfig *cfg)
{
  if (pid == NULL || cfg == NULL)
  {
    return false;
  }
  if (!isfinite(cfg->kp) || cfg->kp < 0.0f || !isfinite(cfg->ki) || cfg->ki < 0.0f ||
      !isfinite(cfg->kd) || cfg->kd < 0.0f || !isfinite(cfg->kff) ||
      !isfinite(cfg->sampling_time) || !(cfg->sampling_time > 0.0f) || !isfinite(cfg->output_max) ||
      !(cfg->output_max > 0.0f) || !isfinite(cfg->integral_max) || cfg->integral_max < 0.0f ||
      !isfinite(cfg->deadband_threshold) || cfg->deadband_threshold < 0.0f ||
      !isfinite(cfg->integral_separate_threshold) || cfg->integral_separate_threshold < 0.0f ||
      !isfinite(cfg->d_lpf_alpha) || cfg->d_lpf_alpha < 0.0f || cfg->d_lpf_alpha > 1.0f)
  {
    return false;
  }

  memset(pid, 0, sizeof(*pid));
  pid->kp = cfg->kp;
  pid->ki = cfg->ki;
  pid->kd = cfg->kd;
  pid->kff = cfg->kff;
  pid->sampling_time = cfg->sampling_time;
  pid->inv_dt = 1.0f / cfg->sampling_time;
  pid->output_max = cfg->output_max;
  pid->integral_max = cfg->integral_max;
  pid->d_lpf_alpha = (cfg->d_lpf_alpha > 0.0f) ? cfg->d_lpf_alpha : 1.0f;
  pid->deadband_threshold = cfg->deadband_threshold;
  pid->integral_separate_threshold = cfg->integral_separate_threshold;
  pid->derivative_on_feedback = cfg->derivative_on_feedback;
  pid->integral_separate_enabled = cfg->integral_separate_enabled;
  pid->angle_wrap_enabled = cfg->angle_wrap_enabled;
  pid->is_first_run = true;
  pid->initialized = true;
  return true;
}

void PidReset(PidObject *pid)
{
  if (pid == NULL)
  {
    return;
  }
  pid->target = 0.0f;
  pid->previous_target = 0.0f;
  pid->feedback = 0.0f;
  pid->previous_feedback = 0.0f;
  pid->error = 0.0f;
  pid->previous_error = 0.0f;
  pid->last_d_error = 0.0f;
  pid->p_out = 0.0f;
  pid->i_out = 0.0f;
  pid->d_out = 0.0f;
  pid->ff_out = 0.0f;
  pid->raw_output = 0.0f;
  pid->output = 0.0f;
  pid->is_saturated = false;
  pid->is_first_run = true;
}

bool PidSetGains(PidObject *pid, float kp, float ki, float kd)
{
  if (pid == NULL || !pid->initialized || !isfinite(kp) || kp < 0.0f || !isfinite(ki) ||
      ki < 0.0f || !isfinite(kd) || kd < 0.0f)
  {
    return false;
  }

  // 直接调整 i_out 吸收 P/D 跳变实现无扰切换（无 ki 除法、不漂移 integral_max）
  if (!pid->is_first_run)
  {
    float delta_p = (kp - pid->kp) * pid->error;
    float delta_d = (kd - pid->kd) * pid->last_d_error;
    if (ki > 0.0f && pid->integral_max > 0.0f)
    {
      pid->i_out = MathClamp(pid->i_out - delta_p - delta_d, -pid->integral_max, pid->integral_max);
    }
    else
    {
      pid->i_out = 0.0f;
    }
  }
  else if (ki == 0.0f)
  {
    pid->i_out = 0.0f;
  }

  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  return true;
}

bool PidSetLimits(PidObject *pid, float output_max, float integral_max)
{
  if (pid == NULL || !pid->initialized || !isfinite(output_max) || !(output_max > 0.0f) ||
      !isfinite(integral_max) || integral_max < 0.0f)
  {
    return false;
  }
  pid->output_max = output_max;
  pid->integral_max = integral_max;
  pid->i_out = MathClamp(pid->i_out, -integral_max, integral_max);
  return true;
}

void PidTrackOutput(PidObject *pid, float output_delta)
{
  if (pid == NULL || !pid->initialized || !isfinite(output_delta) || pid->ki <= 0.0f ||
      pid->integral_max <= 0.0f)
  {
    return;
  }
  // 外部限幅/功率分配退饱和反算直接作用于 i_out，免除 1/ki 除法风险
  pid->i_out = MathClamp(pid->i_out + output_delta, -pid->integral_max, pid->integral_max);
}

float PidCalculate(PidObject *pid, float target, float feedback)
{
  if (pid == NULL || !pid->initialized || !isfinite(target) || !isfinite(feedback))
  {
    if (pid != NULL)
    {
      pid->raw_output = 0.0f;
      pid->output = 0.0f;
      pid->is_saturated = false;
    }
    return 0.0f;
  }

  pid->target = target;
  pid->feedback = feedback;
  pid->error = pid->angle_wrap_enabled ? MathAngleDiff(target, feedback) : (target - feedback);

  pid->p_out = pid->kp * pid->error;

  float raw_d_rate = 0.0f;
  if (pid->is_first_run)
  {
    pid->previous_target = target;
    pid->previous_feedback = feedback;
    pid->previous_error = pid->error;
    pid->last_d_error = 0.0f;
    pid->d_out = 0.0f;
    pid->ff_out = 0.0f;
    pid->is_first_run = false;
  }
  else
  {
    if (pid->derivative_on_feedback)
    {
      float df = pid->angle_wrap_enabled ? MathAngleDiff(feedback, pid->previous_feedback)
                                         : (feedback - pid->previous_feedback);
      raw_d_rate = -df * pid->inv_dt;
    }
    else
    {
      float de = pid->angle_wrap_enabled ? MathAngleDiff(pid->error, pid->previous_error)
                                         : (pid->error - pid->previous_error);
      raw_d_rate = de * pid->inv_dt;
    }
    // D 项一阶低通滤波，抑制 1 kHz 微分噪声放大
    pid->last_d_error += pid->d_lpf_alpha * (raw_d_rate - pid->last_d_error);
    pid->d_out = pid->kd * pid->last_d_error;

    float d_ref = pid->angle_wrap_enabled ? MathAngleDiff(target, pid->previous_target)
                                          : (target - pid->previous_target);
    pid->ff_out = pid->kff * d_ref * pid->inv_dt;
  }

  // 先试算未叠加本拍增量时的合成输出，按梯形增量 delta_i 符号执行条件抗饱和
  float delta_i = 0.5f * (pid->error + pid->previous_error) * pid->sampling_time * pid->ki;
  float pre_total = pid->p_out + pid->i_out + pid->d_out + pid->ff_out;
  bool in_deadband =
      (pid->deadband_threshold > 0.0f) && (fabsf(pre_total) < pid->deadband_threshold);
  bool separated =
      pid->integral_separate_enabled && (fabsf(pid->error) > pid->integral_separate_threshold);

  if (pid->ki > 0.0f && pid->integral_max > 0.0f && !separated && !in_deadband)
  {
    bool sat_high = (pre_total >= pid->output_max) && (delta_i > 0.0f);
    bool sat_low = (pre_total <= -pid->output_max) && (delta_i < 0.0f);
    if (!sat_high && !sat_low)
    {
      pid->i_out = MathClamp(pid->i_out + delta_i, -pid->integral_max, pid->integral_max);
    }
  }
  else if (pid->ki == 0.0f)
  {
    pid->i_out = 0.0f;
  }

  float raw = pid->p_out + pid->i_out + pid->d_out + pid->ff_out;
  if (pid->deadband_threshold > 0.0f && fabsf(raw) < pid->deadband_threshold)
  {
    raw = 0.0f;
  }

  pid->raw_output = raw;
  if (!isfinite(raw))
  {
    pid->output = 0.0f;
    pid->is_saturated = false;
  }
  else
  {
    float clamped = MathClamp(raw, -pid->output_max, pid->output_max);
    pid->output = clamped;
    pid->is_saturated = (clamped != raw);
  }

  pid->previous_target = target;
  pid->previous_feedback = feedback;
  pid->previous_error = pid->error;
  return pid->output;
}
