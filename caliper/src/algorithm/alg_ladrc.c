#include "alg_ladrc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

static bool LadrcIsOrderValid(LadrcOrder order)
{
  return order == kLadrcOrder1st || order == kLadrcOrder2nd;
}

static bool LadrcRecomputeGains(LadrcObject *ladrc)
{
  if (ladrc == NULL || !LadrcIsOrderValid(ladrc->order) ||
      !isfinite(ladrc->omega_0) || ladrc->omega_0 <= 0.0f ||
      !isfinite(ladrc->omega_c) || ladrc->omega_c <= 0.0f ||
      !isfinite(ladrc->b0) || ladrc->b0 <= 0.0f ||
      !isfinite(ladrc->sampling_time) || ladrc->sampling_time <= 0.0f ||
      !isfinite(ladrc->output_max) || ladrc->output_max <= 0.0f)
  {
    return false;
  }

  float h = ladrc->sampling_time;
  float alpha = -expm1f(-ladrc->omega_0 * h);
  float delta = -expm1f(-ladrc->omega_c * h);
  if (!isfinite(alpha) || !isfinite(delta) || alpha <= 0.0f || delta <= 0.0f)
  {
    return false;
  }

  ladrc->inv_b0 = 1.0f / ladrc->b0;
  if (ladrc->order == kLadrcOrder1st)
  {
    ladrc->l1 = alpha * (2.0f - alpha);
    ladrc->l2 = (alpha * alpha) / h;
    ladrc->l3 = 0.0f;
    ladrc->kp = delta / h;
    ladrc->kd = 0.0f;
  }
  else
  {
    ladrc->l1 = alpha * (3.0f - 3.0f * alpha + alpha * alpha);
    ladrc->l2 = (3.0f * alpha * alpha * (2.0f - alpha)) / (2.0f * h);
    ladrc->l3 = (alpha * alpha * alpha) / (h * h);
    ladrc->kp = (delta * delta) / (h * h);
    ladrc->kd = (delta * (4.0f - delta)) / (2.0f * h);
  }

  return isfinite(ladrc->l1) && isfinite(ladrc->l2) && isfinite(ladrc->l3) &&
         isfinite(ladrc->kp) && isfinite(ladrc->kd) && isfinite(ladrc->inv_b0);
}

/**
 * @brief 填充 LADRC 配置结构体
 */
void LadrcConfigInit(LadrcConfig *config, LadrcOrder order, float omega_0,
                     float omega_c, float b0, float sampling_time,
                     float output_max)
{
  if (config == NULL)
  {
    return;
  }
  config->order = order;
  config->omega_0 = omega_0;
  config->omega_c = omega_c;
  config->b0 = b0;
  config->sampling_time = sampling_time;
  config->output_max = output_max;
}

/**
 * @brief 初始化 ZOH 离散 LADRC 控制器并预计算离散增益
 * @param ladrc LADRC 对象指针
 * @param config 配置结构体指针
 * @return true 参数合法并初始化成功; false 参数非法（控制器保持失能）
 */
bool LadrcInit(LadrcObject *ladrc, const LadrcConfig *config)
{
  if (ladrc == NULL)
  {
    return false;
  }

  memset(ladrc, 0, sizeof(*ladrc));
  if (config == NULL)
  {
    return false;
  }

  ladrc->order = config->order;
  ladrc->omega_0 = config->omega_0;
  ladrc->omega_c = config->omega_c;
  ladrc->b0 = config->b0;
  ladrc->sampling_time = config->sampling_time;
  ladrc->output_max = config->output_max;

  if (!LadrcRecomputeGains(ladrc))
  {
    memset(ladrc, 0, sizeof(*ladrc));
    return false;
  }

  ladrc->is_enabled = true;
  return true;
}

/**
 * @brief 复位 LADRC 扩张状态观测器内部状态，保留配置与预计算增益
 */
void LadrcReset(LadrcObject *ladrc)
{
  if (ladrc == NULL)
  {
    return;
  }
  ladrc->has_sample = false;
  ladrc->z1 = 0.0f;
  ladrc->z2 = 0.0f;
  ladrc->z3 = 0.0f;
  ladrc->u_prev = 0.0f;
  ladrc->ff_dist_prev = 0.0f;
  ladrc->reference = 0.0f;
  ladrc->feedback = 0.0f;
  ladrc->output = 0.0f;
}

/**
 * @brief 运行期调整观测器带宽 omega_0 与控制器带宽 omega_c（重算 ZOH 增益，不复位状态）
 */
bool LadrcSetBandwidth(LadrcObject *ladrc, float omega_0, float omega_c)
{
  if (ladrc == NULL || !ladrc->is_enabled || !isfinite(omega_0) ||
      omega_0 <= 0.0f || !isfinite(omega_c) || omega_c <= 0.0f)
  {
    return false;
  }

  float prev_omega_0 = ladrc->omega_0;
  float prev_omega_c = ladrc->omega_c;
  ladrc->omega_0 = omega_0;
  ladrc->omega_c = omega_c;
  if (!LadrcRecomputeGains(ladrc))
  {
    ladrc->omega_0 = prev_omega_0;
    ladrc->omega_c = prev_omega_c;
    (void)LadrcRecomputeGains(ladrc);
    return false;
  }
  return true;
}

/**
 * @brief 运行期更新控制增益估计 b0
 */
bool LadrcSetB0(LadrcObject *ladrc, float b0)
{
  if (ladrc == NULL || !ladrc->is_enabled || !isfinite(b0) || b0 <= 0.0f)
  {
    return false;
  }

  float prev_b0 = ladrc->b0;
  ladrc->b0 = b0;
  if (!LadrcRecomputeGains(ladrc))
  {
    ladrc->b0 = prev_b0;
    (void)LadrcRecomputeGains(ladrc);
    return false;
  }
  return true;
}

/**
 * @brief 更新离散步长 h（s）并重算 ZOH 观测器与控制器增益
 */
bool LadrcSetSamplingTime(LadrcObject *ladrc, float sampling_time)
{
  if (ladrc == NULL || !ladrc->is_enabled || !isfinite(sampling_time) ||
      sampling_time <= 0.0f)
  {
    return false;
  }

  float prev_h = ladrc->sampling_time;
  ladrc->sampling_time = sampling_time;
  if (!LadrcRecomputeGains(ladrc))
  {
    ladrc->sampling_time = prev_h;
    (void)LadrcRecomputeGains(ladrc);
    return false;
  }
  return true;
}

/**
 * @brief 按任务周期（ms）更新离散步长 h 并重算 ZOH 增益
 */
bool LadrcSetPeriodMs(LadrcObject *ladrc, uint32_t period_ms)
{
  if (period_ms == 0U)
  {
    return false;
  }
  return LadrcSetSamplingTime(ladrc, (float)period_ms * 0.001f);
}

/**
 * @brief 通用任务周期回调适配器（供 AppTaskBindPeriod 绑定）
 */
void LadrcPeriodCallback(void *context, uint32_t period_ms)
{
  (void)LadrcSetPeriodMs((LadrcObject *)context, period_ms);
}

/**
 * @brief 执行一步 ZOH 离散 LADRC 更新（无外部前馈）
 */
float LadrcCalculate(LadrcObject *ladrc, float reference, float feedback)
{
  return LadrcCalculateWithFeedforward(ladrc, reference, 0.0f, 0.0f, feedback);
}

/**
 * @brief 执行一步 ZOH 离散 LADRC 更新（兼容旧接口：ff_output 视为扰动抵消前馈）
 * @param ladrc LADRC 对象指针
 * @param reference 目标值（速度或位置）
 * @param ref_velocity 2阶位置环参考速度前馈（rad/s，1阶时忽略）
 * @param ff_output 外部扰动抵消前馈（重力/摩擦等，A 或 Nm）
 * @param feedback 实测反馈值
 * @return 限幅后的控制输出
 */
float LadrcCalculateWithFeedforward(LadrcObject *ladrc, float reference,
                                    float ref_velocity, float ff_output,
                                    float feedback)
{
  if (ladrc == NULL)
  {
    return 0.0f;
  }
  float ref_dot = (ladrc->order == kLadrcOrder2nd) ? ref_velocity : 0.0f;
  return LadrcCalculateFull(ladrc, reference, ref_dot, 0.0f, ff_output,
                            feedback);
}

/**
 * @brief 执行一步 ZOH 离散 LADRC 更新（区分参考加速度前馈与扰动抵消前馈）
 * @param ladrc LADRC 对象指针
 * @param reference 目标值（1阶为速度，2阶为位置）
 * @param ref_dot 参考一阶导（1阶为参考加速度 r_dot 并入 u0，2阶为参考速度 r_dot）
 * @param ref_ddot 参考二阶导（2阶为参考加速度 r_ddot 并入 u0，1阶时忽略）
 * @param ff_disturbance 扰动抵消前馈（重力/摩擦等，从 LESO 输入 u_prev 剔除）
 * @param feedback 实测反馈值
 * @return 限幅后的控制输出
 */
float LadrcCalculateFull(LadrcObject *ladrc, float reference, float ref_dot,
                         float ref_ddot, float ff_disturbance, float feedback)
{
  if (ladrc == NULL)
  {
    return 0.0f;
  }
  if (!ladrc->is_enabled || !isfinite(reference) || !isfinite(feedback) ||
      !isfinite(ref_dot) || !isfinite(ref_ddot) || !isfinite(ff_disturbance) ||
      ladrc->sampling_time <= 0.0f || ladrc->b0 <= 0.0f)
  {
    ladrc->output = 0.0f;
    return 0.0f;
  }

  ladrc->reference = reference;
  ladrc->feedback = feedback;

  float h = ladrc->sampling_time;
  if (!ladrc->has_sample)
  {
    ladrc->z1 = feedback;
    ladrc->z2 = 0.0f;
    ladrc->z3 = 0.0f;
    ladrc->u_prev = 0.0f;
    ladrc->ff_dist_prev = 0.0f;
    ladrc->has_sample = true;
  }
  else if (ladrc->order == kLadrcOrder1st)
  {
    float z1_pred = ladrc->z1 + h * (ladrc->z2 + ladrc->b0 * ladrc->u_prev);
    float z2_pred = ladrc->z2;
    float err = feedback - z1_pred;
    ladrc->z1 = z1_pred + ladrc->l1 * err;
    ladrc->z2 = z2_pred + ladrc->l2 * err;
  }
  else
  {
    float accel_prev = ladrc->z3 + ladrc->b0 * ladrc->u_prev;
    float z1_pred = ladrc->z1 + h * ladrc->z2 + 0.5f * h * h * accel_prev;
    float z2_pred = ladrc->z2 + h * accel_prev;
    float z3_pred = ladrc->z3;
    float err = feedback - z1_pred;
    ladrc->z1 = z1_pred + ladrc->l1 * err;
    ladrc->z2 = z2_pred + ladrc->l2 * err;
    ladrc->z3 = z3_pred + ladrc->l3 * err;
  }

  float u0 = 0.0f;
  float dist = 0.0f;
  if (ladrc->order == kLadrcOrder1st)
  {
    u0 = ladrc->kp * (reference - ladrc->z1) + ref_dot;
    dist = ladrc->z2;
  }
  else
  {
    u0 = ladrc->kp * (reference - ladrc->z1) +
         ladrc->kd * (ref_dot - ladrc->z2) + ref_ddot;
    dist = ladrc->z3;
  }

  float u_raw = (u0 - dist) * ladrc->inv_b0 + ff_disturbance;
  float output = MathClamp(u_raw, -ladrc->output_max, ladrc->output_max);
  ladrc->output = output;
  ladrc->ff_dist_prev = ff_disturbance;
  // 仅剔除扰动抵消前馈；参考加速度前馈分量 (ref_ddot / b0) 须留在 u_prev 中供 LESO 建模
  ladrc->u_prev = output - ff_disturbance;
  return output;
}

/**
 * @brief 外部限幅/功率分配后同步实际执行控制量，防止 LESO 扰动估计饱和
 * @param ladrc LADRC 对象指针
 * @param executed_output 实际执行量（不含扰动抵消前馈的反馈+参考加速度分量）
 */
void LadrcTrackOutput(LadrcObject *ladrc, float executed_output)
{
  if (ladrc == NULL || !ladrc->is_enabled || !isfinite(executed_output))
  {
    return;
  }
  ladrc->u_prev = executed_output;
}

/**
 * @brief 按总执行输出同步 LESO 输入，内部自动扣除上一拍扰动抵消前馈
 * @param ladrc LADRC 对象指针
 * @param executed_total_output 外部限幅/功率分配后的总输出（A 或 Nm）
 */
void LadrcTrackTotalOutput(LadrcObject *ladrc, float executed_total_output)
{
  if (ladrc == NULL || !ladrc->is_enabled || !isfinite(executed_total_output))
  {
    return;
  }
  ladrc->u_prev = executed_total_output - ladrc->ff_dist_prev;
}
