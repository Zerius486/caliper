#include "alg_power.h"

#include "alg_conversion.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct
{
  const PowerMotorModel *models;
  const float *desired;
  const float *omegas;
  const float *weights;
  const PowerChannelInput *channels;
  const uint8_t *indices;
} PowerView;

static inline const PowerMotorModel *PowerViewModel(const PowerView *view, uint8_t k)
{
  return (view->channels != NULL) ? &view->channels[view->indices[k]].model : &view->models[k];
}

static inline float PowerViewDesired(const PowerView *view, uint8_t k)
{
  return (view->channels != NULL) ? view->channels[view->indices[k]].desired_command
                                  : view->desired[k];
}

static inline float PowerViewOmega(const PowerView *view, uint8_t k)
{
  return (view->channels != NULL) ? view->channels[view->indices[k]].omega : view->omegas[k];
}

static inline float PowerViewWeight(const PowerView *view, uint8_t k)
{
  float w = (view->channels != NULL) ? view->channels[view->indices[k]].weight
                                     : ((view->weights != NULL) ? view->weights[k] : 1.0f);
  return (isfinite(w) && w > 1.0e-6f) ? w : 1.0f;
}

static bool PowerModelFinite(const PowerMotorModel *model)
{
  return model != NULL && isfinite(model->copper_loss) && isfinite(model->torque_constant) &&
         isfinite(model->iron_loss) && isfinite(model->idle_loss);
}

static float PowerMotorMinPower(const PowerMotorModel *model, float desired_cmd, float omega,
                                float *out_motor_p, float *out_passive, bool *out_braking)
{
  float motor_p = PowerEstimateMotor(model, desired_cmd, omega);
  float passive = fmaxf(model->iron_loss * omega * omega + model->idle_loss, 0.0f);
  float b = model->torque_constant * omega;
  bool braking = (b * desired_cmd < 0.0f);
  float p_min;

  if (braking)
  {
    if (model->copper_loss > 1.0e-9f)
    {
      float i_opt = -b / (2.0f * model->copper_loss);
      p_min =
          (fabsf(desired_cmd) <= fabsf(i_opt)) ? motor_p : PowerEstimateMotor(model, i_opt, omega);
    }
    else
    {
      p_min = motor_p;
    }
  }
  else
  {
    p_min = fminf(motor_p, passive);
  }

  if (out_motor_p != NULL)
  {
    *out_motor_p = motor_p;
  }
  if (out_passive != NULL)
  {
    *out_passive = passive;
  }
  if (out_braking != NULL)
  {
    *out_braking = braking;
  }
  return p_min;
}

void PowerBudgetConfigInit(PowerBudgetConfig *config)
{
  if (config == NULL)
  {
    return;
  }
  config->mode = kPowerModeRefereeOnly;
  config->referee_buffer_target = 40.0f;
  config->referee_buffer_danger = 15.0f;
  config->referee_buffer_kp = 2.0f;
  config->min_power_ratio = 0.70f;
  config->supercap_energy_min = 15.0f;
  config->supercap_kp = 2.0f;
  config->boost_margin_watts = 60.0f;
  config->supercap_timeout_ms = 200U;
}

bool PowerBudgetInit(PowerBudgetController *ctrl, const PowerBudgetConfig *config)
{
  if (ctrl == NULL || config == NULL ||
      (config->mode != kPowerModeRefereeOnly && config->mode != kPowerModeSupercapAssist) ||
      !isfinite(config->referee_buffer_target) || !isfinite(config->referee_buffer_danger) ||
      !isfinite(config->referee_buffer_kp) || !isfinite(config->min_power_ratio) ||
      !isfinite(config->supercap_energy_min) || !isfinite(config->supercap_kp) ||
      !isfinite(config->boost_margin_watts) || config->referee_buffer_danger < 0.0f ||
      config->referee_buffer_target < config->referee_buffer_danger ||
      config->referee_buffer_kp < 0.0f || config->min_power_ratio <= 0.0f ||
      config->min_power_ratio > 1.0f || config->supercap_energy_min < 0.0f ||
      config->supercap_energy_min > 100.0f || config->supercap_kp < 0.0f ||
      config->boost_margin_watts < 0.0f)
  {
    return false;
  }

  memset(ctrl, 0, sizeof(*ctrl));
  ctrl->config = *config;
  ctrl->initialized = true;
  return true;
}

void PowerBudgetReset(PowerBudgetController *ctrl)
{
  if (ctrl == NULL)
  {
    return;
  }
  ctrl->power_budget = 0.0f;
  ctrl->last_cap_tick = 0U;
  ctrl->cap_recovery_tick = 0U;
  ctrl->has_cap_sample = false;
  ctrl->cap_recovering = false;
  ctrl->supercap_active = false;
  ctrl->supercap_fault_latched = false;
}

float PowerBudgetUpdateRefereeOnly(PowerBudgetController *ctrl, float referee_power_limit,
                                   float referee_buffer_energy)
{
  return PowerBudgetUpdateEx(ctrl, referee_power_limit, referee_buffer_energy, NULL);
}

float PowerBudgetUpdateEx(PowerBudgetController *ctrl, float referee_power_limit,
                          float referee_buffer_energy, const PowerSupercapInput *supercap)
{
  if (ctrl == NULL || !ctrl->initialized)
  {
    return 0.0f;
  }
  if (!isfinite(referee_power_limit) || referee_power_limit <= 0.0f)
  {
    ctrl->power_budget = 0.0f;
    ctrl->supercap_active = false;
    return 0.0f;
  }

  bool use_supercap = (supercap != NULL && supercap->enabled);
  bool cap_online = use_supercap && supercap->online;
  float cap_energy_pct = use_supercap ? supercap->energy_pct : 0.0f;
  bool cap_fault = use_supercap && supercap->fault;
  uint32_t now_ms = (supercap != NULL) ? supercap->now_ms : 0U;

  const PowerBudgetConfig *c = &ctrl->config;
  float safe_buffer =
      isfinite(referee_buffer_energy) ? MathClamp(referee_buffer_energy, 0.0f, 250.0f) : 0.0f;
  float min_power = referee_power_limit * c->min_power_ratio;

  // 1. 裁判系统缓冲能量闭环（始终作为连续单调的硬兜底）
  float buffer_budget =
      referee_power_limit + c->referee_buffer_kp * (safe_buffer - c->referee_buffer_target);
  float max_referee_budget =
      referee_power_limit + fmaxf(0.0f, safe_buffer - c->referee_buffer_danger);
  buffer_budget = MathClamp(buffer_budget, min_power, max_referee_budget);
  if (safe_buffer < c->referee_buffer_danger)
  {
    float danger_at_edge =
        fminf(MathClamp(referee_power_limit + c->referee_buffer_kp * (c->referee_buffer_danger -
                                                                      c->referee_buffer_target),
                        min_power, referee_power_limit),
              referee_power_limit * 0.85f);
    float danger_ratio = MathClamp(safe_buffer / fmaxf(c->referee_buffer_danger, 1.0f), 0.0f, 1.0f);
    float danger_cap = min_power + (danger_at_edge - min_power) * danger_ratio;
    buffer_budget = fminf(buffer_budget, danger_cap);
  }

  if (!use_supercap || c->mode != kPowerModeSupercapAssist)
  {
    ctrl->supercap_active = false;
    ctrl->power_budget = buffer_budget;
    return ctrl->power_budget;
  }

  // 2. 超电健康检查与无符号回绕安全的消抖恢复
  bool cap_data_valid = cap_online && !cap_fault && isfinite(cap_energy_pct) &&
                        cap_energy_pct >= 0.0f && cap_energy_pct <= 105.0f;
  if (cap_data_valid)
  {
    ctrl->last_cap_tick = now_ms;
    ctrl->has_cap_sample = true;
    if (ctrl->supercap_fault_latched)
    {
      if (!ctrl->cap_recovering)
      {
        ctrl->cap_recovering = true;
        ctrl->cap_recovery_tick = now_ms;
      }
      else if ((uint32_t)(now_ms - ctrl->cap_recovery_tick) >= c->supercap_timeout_ms)
      {
        ctrl->supercap_fault_latched = false;
        ctrl->cap_recovering = false;
      }
    }
  }
  else
  {
    ctrl->cap_recovering = false;
    if (cap_fault ||
        (ctrl->has_cap_sample && (uint32_t)(now_ms - ctrl->last_cap_tick) > c->supercap_timeout_ms))
    {
      ctrl->supercap_fault_latched = true;
    }
  }

  if (!ctrl->supercap_fault_latched && cap_data_valid && cap_energy_pct > c->supercap_energy_min &&
      safe_buffer > c->referee_buffer_danger)
  {
    float cap_extra = MathClamp(c->supercap_kp * (cap_energy_pct - c->supercap_energy_min), 0.0f,
                                c->boost_margin_watts);
    float buf_span = fmaxf(c->referee_buffer_target - c->referee_buffer_danger, 1.0f);
    float buf_gate = MathClamp((safe_buffer - c->referee_buffer_danger) / buf_span, 0.0f, 1.0f);
    float cap_budget = MathClamp(buffer_budget + buf_gate * cap_extra, min_power,
                                 referee_power_limit + c->boost_margin_watts);
    ctrl->supercap_active = (buf_gate * cap_extra > 1.0e-3f);
    ctrl->power_budget = cap_budget;
  }
  else
  {
    ctrl->supercap_active = false;
    ctrl->power_budget = buffer_budget;
  }

  return ctrl->power_budget;
}

float PowerBudgetUpdate(PowerBudgetController *ctrl, float referee_power_limit,
                        float referee_buffer_energy, bool cap_online, float cap_energy_pct,
                        bool cap_fault, uint32_t now_ms)
{
  PowerSupercapInput supercap = {
      .enabled = (ctrl != NULL && ctrl->config.mode == kPowerModeSupercapAssist),
      .online = cap_online,
      .energy_pct = cap_energy_pct,
      .fault = cap_fault,
      .now_ms = now_ms,
  };
  return PowerBudgetUpdateEx(ctrl, referee_power_limit, referee_buffer_energy,
                             supercap.enabled ? &supercap : NULL);
}

float PowerEstimateMotor(const PowerMotorModel *model, float current, float omega)
{
  if (!PowerModelFinite(model) || !isfinite(current) || !isfinite(omega))
  {
    return 0.0f;
  }
  float p = model->copper_loss * current * current + model->torque_constant * omega * current +
            model->iron_loss * omega * omega + model->idle_loss;
  return (isfinite(p) && p > 0.0f) ? p : 0.0f;
}

float PowerEstimateTotal(const PowerMotorModel *models, const float *currents, const float *omegas,
                         uint8_t count)
{
  if (models == NULL || currents == NULL || omegas == NULL || count > POWER_MAX_MOTORS)
  {
    return 0.0f;
  }
  float total = 0.0f;
  for (uint8_t i = 0U; i < count; ++i)
  {
    total += PowerEstimateMotor(&models[i], currents[i], omegas[i]);
  }
  return total;
}

static float PowerSolveScaleQuadratic(float a, float b, float c)
{
  if (a > 1.0e-9f)
  {
    float disc = b * b - 4.0f * a * c;
    if (!(disc >= 0.0f))
    {
      return 0.0f;
    }
    return MathClamp((-b + sqrtf(disc)) / (2.0f * a), 0.0f, 1.0f);
  }
  if (b > 1.0e-9f)
  {
    return MathClamp(-c / b, 0.0f, 1.0f);
  }
  return (c <= 0.0f) ? 1.0f : 0.0f;
}

static float PowerSolveMotorCurrentForBudget(const PowerMotorModel *model, float desired_current,
                                             float omega, float allocated_power)
{
  if (PowerEstimateMotor(model, desired_current, omega) <= allocated_power)
  {
    return desired_current;
  }
  if (fabsf(desired_current) <= 1.0e-6f)
  {
    return 0.0f;
  }

  float a = model->copper_loss;
  float b = model->torque_constant * omega;
  float p_passive = model->iron_loss * omega * omega + model->idle_loss;
  float c = p_passive - allocated_power;

  if (a > 1.0e-9f)
  {
    float i_opt = -b / (2.0f * a);
    float disc = b * b - 4.0f * a * c;
    if (b * desired_current < 0.0f)
    {
      if (fabsf(desired_current) <= fabsf(i_opt))
      {
        return desired_current;
      }
      if (!(disc >= 0.0f))
      {
        return i_opt;
      }
      float sqrt_disc = sqrtf(disc);
      if (desired_current >= 0.0f)
      {
        return MathClamp((-b + sqrt_disc) / (2.0f * a), i_opt, desired_current);
      }
      return MathClamp((-b - sqrt_disc) / (2.0f * a), desired_current, i_opt);
    }

    if (allocated_power <= p_passive || !(disc >= 0.0f))
    {
      return 0.0f;
    }
    float sqrt_disc = sqrtf(disc);
    if (desired_current >= 0.0f)
    {
      return MathClamp((-b + sqrt_disc) / (2.0f * a), 0.0f, desired_current);
    }
    return MathClamp((-b - sqrt_disc) / (2.0f * a), desired_current, 0.0f);
  }

  if (b * desired_current < 0.0f)
  {
    return desired_current;
  }
  float rem_p = allocated_power - p_passive;
  if (rem_p <= 0.0f || fabsf(b) <= 1.0e-9f)
  {
    return 0.0f;
  }
  float max_i = rem_p / b;
  return (desired_current >= 0.0f) ? MathClamp(max_i, 0.0f, desired_current)
                                   : MathClamp(max_i, desired_current, 0.0f);
}

static void PowerEvalScaledValueAndDeriv(const float a[POWER_MAX_MOTORS],
                                         const float b[POWER_MAX_MOTORS],
                                         const float p_passive[POWER_MAX_MOTORS], uint8_t count,
                                         float scale, float *out_val, float *out_deriv)
{
  float val = 0.0f;
  float deriv = 0.0f;
  for (uint8_t i = 0U; i < count; ++i)
  {
    float p = (a[i] * scale + b[i]) * scale + p_passive[i];
    if (p > 0.0f)
    {
      val += p;
      deriv += 2.0f * a[i] * scale + b[i];
    }
  }
  *out_val = val;
  *out_deriv = deriv;
}

static float PowerSolveRootSafeguarded(const float a[POWER_MAX_MOTORS],
                                       const float b[POWER_MAX_MOTORS],
                                       const float p_passive[POWER_MAX_MOTORS], uint8_t count,
                                       float budget, float lo, float hi)
{
  float s = 0.5f * (lo + hi);
  for (uint8_t iter = 0U; iter < 14U; ++iter)
  {
    float val = 0.0f;
    float deriv = 0.0f;
    PowerEvalScaledValueAndDeriv(a, b, p_passive, count, s, &val, &deriv);
    float diff = val - budget;
    if (diff <= 0.0f)
    {
      lo = s;
    }
    else
    {
      hi = s;
    }
    if ((hi - lo) <= 1.0e-5f || fabsf(diff) <= 1.0e-4f)
    {
      break;
    }
    float next = (deriv > 1.0e-6f) ? (s - diff / deriv) : (0.5f * (lo + hi));
    if (!(next > lo && next < hi))
    {
      next = 0.5f * (lo + hi);
    }
    s = next;
  }
  return lo;
}

static float PowerAllocateCore(const PowerView *view, uint8_t count, float budget,
                               PowerAllocStrategy strategy, float *out_commands)
{
  if (!isfinite(budget) || budget <= 0.0f)
  {
    for (uint8_t i = 0U; i < count; ++i)
    {
      out_commands[i] = 0.0f;
    }
    float total_zero = 0.0f;
    for (uint8_t i = 0U; i < count; ++i)
    {
      total_zero += PowerEstimateMotor(PowerViewModel(view, i), 0.0f, PowerViewOmega(view, i));
    }
    return total_zero;
  }

  float motor_p[POWER_MAX_MOTORS];
  float p_passive[POWER_MAX_MOTORS];
  float p_min[POWER_MAX_MOTORS];
  bool is_braking[POWER_MAX_MOTORS];
  float total_p = 0.0f;
  bool any_braking = false;

  for (uint8_t i = 0U; i < count; ++i)
  {
    const PowerMotorModel *m = PowerViewModel(view, i);
    float u_des = PowerViewDesired(view, i);
    float omega = PowerViewOmega(view, i);
    if (!PowerModelFinite(m) || !isfinite(u_des) || !isfinite(omega))
    {
      for (uint8_t k = 0U; k < count; ++k)
      {
        out_commands[k] = 0.0f;
      }
      return 0.0f;
    }
    p_min[i] = PowerMotorMinPower(m, u_des, omega, &motor_p[i], &p_passive[i], &is_braking[i]);
    if (is_braking[i])
    {
      any_braking = true;
    }
    total_p += motor_p[i];
    out_commands[i] = u_des;
  }

  if (total_p <= budget)
  {
    return total_p;
  }

  if (strategy == kPowerAllocKktWeighted)
  {
    bool active[POWER_MAX_MOTORS];
    float p_alloc[POWER_MAX_MOTORS];
    float inv_w[POWER_MAX_MOTORS];

    for (uint8_t i = 0U; i < count; ++i)
    {
      active[i] = (motor_p[i] > p_min[i] + 1.0e-5f);
      p_alloc[i] = motor_p[i];
      inv_w[i] = 1.0f / PowerViewWeight(view, i);
    }

    for (uint8_t iter = 0U; iter < count; ++iter)
    {
      float fixed_p = 0.0f;
      float active_p = 0.0f;
      float sum_inv_w = 0.0f;
      for (uint8_t i = 0U; i < count; ++i)
      {
        if (active[i])
        {
          active_p += motor_p[i];
          sum_inv_w += inv_w[i];
        }
        else
        {
          fixed_p += p_alloc[i];
        }
      }

      if (sum_inv_w <= 0.0f)
      {
        break;
      }
      if (fixed_p >= budget)
      {
        for (uint8_t i = 0U; i < count; ++i)
        {
          if (active[i])
          {
            p_alloc[i] = p_min[i];
          }
        }
        break;
      }

      float lambda = (active_p + fixed_p - budget) / sum_inv_w;
      bool clipped = false;
      for (uint8_t i = 0U; i < count; ++i)
      {
        if (!active[i])
        {
          continue;
        }
        float trial = motor_p[i] - lambda * inv_w[i];
        if (trial <= p_min[i] + 1.0e-6f)
        {
          p_alloc[i] = p_min[i];
          active[i] = false;
          clipped = true;
        }
      }
      if (!clipped)
      {
        for (uint8_t i = 0U; i < count; ++i)
        {
          if (active[i])
          {
            p_alloc[i] = motor_p[i] - lambda * inv_w[i];
          }
        }
        break;
      }
    }

    float final_total = 0.0f;
    for (uint8_t i = 0U; i < count; ++i)
    {
      const PowerMotorModel *m = PowerViewModel(view, i);
      float omega = PowerViewOmega(view, i);
      out_commands[i] =
          PowerSolveMotorCurrentForBudget(m, PowerViewDesired(view, i), omega, p_alloc[i]);
      final_total += PowerEstimateMotor(m, out_commands[i], omega);
    }
    return final_total;
  }

  // 等比例缩放：纯驱动走 O(1) 二次求根；混象限利用分段凸性执行次梯度二分 + 保护牛顿法
  if (!any_braking)
  {
    float fixed_p = 0.0f;
    float a = 0.0f;
    float b = 0.0f;
    float passive_scalable_sum = 0.0f;
    bool scalable[POWER_MAX_MOTORS];

    for (uint8_t i = 0U; i < count; ++i)
    {
      const PowerMotorModel *m = PowerViewModel(view, i);
      float u_des = PowerViewDesired(view, i);
      float omega = PowerViewOmega(view, i);
      scalable[i] = (motor_p[i] > p_passive[i] + 1.0e-5f);
      if (scalable[i])
      {
        a += m->copper_loss * u_des * u_des;
        b += m->torque_constant * omega * u_des;
        passive_scalable_sum += p_passive[i];
      }
      else
      {
        fixed_p += motor_p[i];
      }
    }
    float scale = PowerSolveScaleQuadratic(a, b, fixed_p + passive_scalable_sum - budget);
    float final_total = 0.0f;
    for (uint8_t i = 0U; i < count; ++i)
    {
      if (scalable[i])
      {
        out_commands[i] = PowerViewDesired(view, i) * scale;
      }
      final_total +=
          PowerEstimateMotor(PowerViewModel(view, i), out_commands[i], PowerViewOmega(view, i));
    }
    return final_total;
  }

  float a_arr[POWER_MAX_MOTORS];
  float b_arr[POWER_MAX_MOTORS];
  for (uint8_t i = 0U; i < count; ++i)
  {
    const PowerMotorModel *m = PowerViewModel(view, i);
    float u_des = PowerViewDesired(view, i);
    a_arr[i] = m->copper_loss * u_des * u_des;
    b_arr[i] = m->torque_constant * PowerViewOmega(view, i) * u_des;
  }

  float p0 = 0.0f;
  float dp0 = 0.0f;
  PowerEvalScaledValueAndDeriv(a_arr, b_arr, p_passive, count, 0.0f, &p0, &dp0);

  float scale = 0.0f;
  if (p0 <= budget)
  {
    scale = PowerSolveRootSafeguarded(a_arr, b_arr, p_passive, count, budget, 0.0f, 1.0f);
  }
  else
  {
    // 总功率函数凸且次梯度单调不减，通过次梯度二分快速定位极小点 s_min
    float s_min = 0.0f;
    float p_min_total = p0;
    if (dp0 < 0.0f)
    {
      float p1 = 0.0f;
      float dp1 = 0.0f;
      PowerEvalScaledValueAndDeriv(a_arr, b_arr, p_passive, count, 1.0f, &p1, &dp1);
      if (dp1 <= 0.0f)
      {
        s_min = 1.0f;
        p_min_total = p1;
      }
      else
      {
        float lo = 0.0f;
        float hi = 1.0f;
        for (uint8_t iter = 0U; iter < 16U; ++iter)
        {
          float mid = 0.5f * (lo + hi);
          float pm = 0.0f;
          float dpm = 0.0f;
          PowerEvalScaledValueAndDeriv(a_arr, b_arr, p_passive, count, mid, &pm, &dpm);
          if (dpm < 0.0f)
          {
            lo = mid;
          }
          else
          {
            hi = mid;
          }
          s_min = mid;
          p_min_total = pm;
          if ((hi - lo) <= 1.0e-4f || fabsf(dpm) <= 1.0e-4f)
          {
            break;
          }
        }
      }
    }
    scale = (p_min_total <= budget)
                ? PowerSolveRootSafeguarded(a_arr, b_arr, p_passive, count, budget, s_min, 1.0f)
                : s_min;
  }

  float final_total = 0.0f;
  for (uint8_t i = 0U; i < count; ++i)
  {
    out_commands[i] = PowerViewDesired(view, i) * scale;
    final_total +=
        PowerEstimateMotor(PowerViewModel(view, i), out_commands[i], PowerViewOmega(view, i));
  }
  return final_total;
}

float PowerAllocate(const PowerMotorModel *models, const float *desired_currents,
                    const float *omegas, const float *weights, uint8_t count, float budget,
                    PowerAllocStrategy strategy, float *allocated_currents)
{
  if (models == NULL || desired_currents == NULL || omegas == NULL || allocated_currents == NULL ||
      count == 0U || count > POWER_MAX_MOTORS)
  {
    return 0.0f;
  }

  PowerView view = {
      .models = models,
      .desired = desired_currents,
      .omegas = omegas,
      .weights = weights,
      .channels = NULL,
      .indices = NULL,
  };
  return PowerAllocateCore(&view, count, budget, strategy, allocated_currents);
}

bool PowerAllocateByDomain(const PowerChannelInput *channels, uint8_t count,
                           PowerSupplyDomain target_domain, float domain_budget,
                           const PowerAllocStrategy *level_strategies,
                           const float *level_budget_caps, PowerMultiAllocResult *result)
{
  if (channels == NULL || result == NULL || count == 0U || count > POWER_MAX_MOTORS ||
      !isfinite(domain_budget))
  {
    return false;
  }

  memset(result, 0, sizeof(*result));
  float remaining = (domain_budget > 0.0f) ? domain_budget : 0.0f;

  // 预计算目标域各优先级的不可削减基础损耗（铁损 + 静耗），避免高优先级透支导致总功率越界
  float level_min_power[POWER_MAX_PRIORITY_LEVELS] = {0};
  for (uint8_t i = 0U; i < count; ++i)
  {
    float u_des = isfinite(channels[i].desired_command) ? channels[i].desired_command : 0.0f;
    float omega = isfinite(channels[i].omega) ? channels[i].omega : 0.0f;
    if (channels[i].supply_domain != target_domain)
    {
      result->allocated_commands[i] = u_des;
      result->channel_powers[i] = PowerEstimateMotor(&channels[i].model, u_des, omega);
      continue;
    }
    uint8_t prio = channels[i].priority;
    if (prio >= (uint8_t)POWER_MAX_PRIORITY_LEVELS)
    {
      prio = (uint8_t)(POWER_MAX_PRIORITY_LEVELS - 1U);
    }
    level_min_power[prio] += PowerMotorMinPower(&channels[i].model, u_des, omega, NULL, NULL, NULL);
  }

  float total_used = 0.0f;
  for (uint8_t prio = 0U; prio < (uint8_t)POWER_MAX_PRIORITY_LEVELS; ++prio)
  {
    uint8_t idxs[POWER_MAX_MOTORS];
    float allocated[POWER_MAX_MOTORS];
    uint8_t level_count = 0U;

    for (uint8_t i = 0U; i < count; ++i)
    {
      if (channels[i].supply_domain != target_domain)
      {
        continue;
      }
      uint8_t ch_prio = channels[i].priority;
      if (ch_prio >= (uint8_t)POWER_MAX_PRIORITY_LEVELS)
      {
        ch_prio = (uint8_t)(POWER_MAX_PRIORITY_LEVELS - 1U);
      }
      if (ch_prio == prio)
      {
        idxs[level_count++] = i;
      }
    }

    if (level_count == 0U)
    {
      continue;
    }

    float lower_reserved = 0.0f;
    for (uint8_t p = (uint8_t)(prio + 1U); p < (uint8_t)POWER_MAX_PRIORITY_LEVELS; ++p)
    {
      lower_reserved += level_min_power[p];
    }

    float level_budget = fmaxf(0.0f, remaining - lower_reserved);
    if (level_budget_caps != NULL && isfinite(level_budget_caps[prio]) &&
        level_budget_caps[prio] >= 0.0f)
    {
      level_budget = fminf(level_budget, level_budget_caps[prio]);
    }

    PowerAllocStrategy strategy =
        (level_strategies != NULL) ? level_strategies[prio] : kPowerAllocProportional;

    PowerView view = {
        .models = NULL,
        .desired = NULL,
        .omegas = NULL,
        .weights = NULL,
        .channels = channels,
        .indices = idxs,
    };
    float level_used = PowerAllocateCore(&view, level_count, level_budget, strategy, allocated);

    for (uint8_t k = 0U; k < level_count; ++k)
    {
      uint8_t idx = idxs[k];
      result->allocated_commands[idx] = allocated[k];
      result->channel_powers[idx] =
          PowerEstimateMotor(&channels[idx].model, allocated[k], channels[idx].omega);
    }
    total_used += level_used;
    remaining = fmaxf(0.0f, remaining - level_used);
  }

  result->domain_total_power = total_used;
  result->remaining_budget = remaining;
  return true;
}

static const float kPowerSysidScale[4] = {1.0f, 100.0f, 1000.0f, 10000.0f};

static void PowerSysidBoundCovariance(float cov[4][4])
{
  float scale[4];
  for (int i = 0; i < 4; ++i)
  {
    if (!isfinite(cov[i][i]) || cov[i][i] < 1.0e-6f)
    {
      cov[i][i] = 1.0e-6f;
    }
    for (int j = i + 1; j < 4; ++j)
    {
      float sym = 0.5f * (cov[i][j] + cov[j][i]);
      if (!isfinite(sym))
      {
        sym = 0.0f;
      }
      cov[i][j] = sym;
      cov[j][i] = sym;
    }
    scale[i] = (cov[i][i] > 100.0f) ? sqrtf(100.0f / cov[i][i]) : 1.0f;
  }
  for (int i = 0; i < 4; ++i)
  {
    for (int j = 0; j < 4; ++j)
    {
      cov[i][j] *= scale[i] * scale[j];
    }
  }
}

bool PowerSysidInit(PowerModelSysid *sysid, const PowerMotorModel *initial_sum, float forgetting)
{
  if (sysid == NULL || !PowerModelFinite(initial_sum) || initial_sum->idle_loss < 0.0f ||
      initial_sum->copper_loss < 0.0f || initial_sum->torque_constant < 0.0f ||
      initial_sum->iron_loss < 0.0f || !isfinite(forgetting) || forgetting <= 0.5f ||
      forgetting > 1.0f)
  {
    return false;
  }

  memset(sysid, 0, sizeof(*sysid));
  sysid->theta[0] = initial_sum->idle_loss;
  sysid->theta[1] = initial_sum->copper_loss;
  sysid->theta[2] = initial_sum->torque_constant;
  sysid->theta[3] = initial_sum->iron_loss;
  sysid->forgetting = forgetting;

  sysid->min_theta[0] = 0.0f;
  sysid->max_theta[0] = 30.0f;
  sysid->min_theta[1] = 0.0f;
  sysid->max_theta[1] = 10.0f;
  sysid->min_theta[2] = 0.0f;
  sysid->max_theta[2] = 5.0f;
  sysid->min_theta[3] = 0.0f;
  sysid->max_theta[3] = 0.1f;

  sysid->covariance[0][0] = 4.0f;
  sysid->covariance[1][1] = 10.0f;
  sysid->covariance[2][2] = 10.0f;
  sysid->covariance[3][3] = 4.0f;
  sysid->initialized = true;
  return true;
}

bool PowerSysidUpdate(PowerModelSysid *sysid, const float *currents, const float *omegas,
                      uint8_t count, float measured_power)
{
  if (sysid == NULL || !sysid->initialized || currents == NULL || omegas == NULL || count == 0U ||
      count > POWER_MAX_MOTORS || !isfinite(measured_power) || measured_power < 0.0f)
  {
    return false;
  }

  float x_raw[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  for (uint8_t i = 0U; i < count; ++i)
  {
    if (!isfinite(currents[i]) || !isfinite(omegas[i]))
    {
      return false;
    }
    x_raw[1] += currents[i] * currents[i];
    x_raw[2] += omegas[i] * currents[i];
    x_raw[3] += omegas[i] * omegas[i];
  }

  float xs[4];
  float theta_s[4];
  for (int i = 0; i < 4; ++i)
  {
    xs[i] = x_raw[i] / kPowerSysidScale[i];
    theta_s[i] = sysid->theta[i] * kPowerSysidScale[i];
  }

  float dynamic_energy = xs[1] * xs[1] + xs[2] * xs[2] + xs[3] * xs[3];
  if (dynamic_energy < 1.0e-5f)
  {
    return false;
  }

  float pred = 0.0f;
  float px[4] = {0};
  for (int i = 0; i < 4; ++i)
  {
    pred += theta_s[i] * xs[i];
    for (int j = 0; j < 4; ++j)
    {
      px[i] += sysid->covariance[i][j] * xs[j];
    }
  }

  float denom = sysid->forgetting;
  for (int i = 0; i < 4; ++i)
  {
    denom += xs[i] * px[i];
  }
  if (!isfinite(denom) || denom <= 1.0e-6f)
  {
    return false;
  }

  float err = measured_power - pred;
  for (int i = 0; i < 4; ++i)
  {
    float updated_physical = (theta_s[i] + px[i] * err / denom) / kPowerSysidScale[i];
    sysid->theta[i] = MathClamp(updated_physical, sysid->min_theta[i], sysid->max_theta[i]);
    for (int j = i; j < 4; ++j)
    {
      float v = (sysid->covariance[i][j] - px[i] * px[j] / denom) / sysid->forgetting;
      sysid->covariance[i][j] = v;
      sysid->covariance[j][i] = v;
    }
  }
  PowerSysidBoundCovariance(sysid->covariance);
  sysid->sample_count++;
  return true;
}
