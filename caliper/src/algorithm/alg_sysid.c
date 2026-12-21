#include "alg_sysid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static int SysidParamDim(SysidGravityMode mode)
{
  return (mode == kSysidGravityCosSin) ? 5 : 4;
}

static bool SysidGravityModeValid(SysidGravityMode mode)
{
  return mode == kSysidGravityNone || mode == kSysidGravityCos ||
         mode == kSysidGravityCosSin;
}

/**
 * @brief 初始化固定尺寸积分辨识器
 * @param sysid 辨识器对象指针
 * @param config 配置结构体指针
 * @return 是否成功
 */
bool SysidInit(SysidObject *sysid, const SysidConfig *config)
{
  if (sysid == NULL || config == NULL || !isfinite(config->sampling_time) ||
      config->sampling_time <= 0.0f || !isfinite(config->window_time) ||
      config->window_time < config->sampling_time ||
      !isfinite(config->current_scale) || config->current_scale <= 0.0f ||
      !isfinite(config->omega_scale) || config->omega_scale <= 0.0f ||
      !isfinite(config->memory_time) || config->memory_time < 0.0f ||
      !isfinite(config->minimum_speed) || config->minimum_speed < 0.0f ||
      config->current_delay_samples > SYSID_MAX_CURRENT_DELAY ||
      (config->method != kSysidExponential && config->method != kSysidSubspace) ||
      !SysidGravityModeValid(config->gravity_mode))
  {
    return false;
  }
  memset(sysid, 0, sizeof(*sysid));
  sysid->config = *config;
  int dim = SysidParamDim(config->gravity_mode);
  for (int i = 0; i < dim; i++)
  {
    sysid->covariance[i][i] = 10000.0f;
    sysid->information[i][i] = 0.0001;
  }
  sysid->initialized = true;
  return true;
}

/**
 * @brief 计算角速度方向，零速处使用连续过渡
 */
static float SysidDirection(float omega, float scale)
{
  return fminf(fmaxf(omega / (0.01f * scale), -1.0f), 1.0f);
}

/**
 * @brief 完全原地 Cholesky 对称正定矩阵求逆（零局部矩阵栈开销）
 * @param mat 输入正定矩阵，成功后原地覆写为逆矩阵
 * @param dim 有效阶数（1..SYSID_MAX_PARAMS）
 * @return 是否为有限正定矩阵
 */
static bool SysidInvertInPlace(double mat[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS],
                               int dim)
{
  // 1. 原地 Cholesky 分解：下三角存放 L
  for (int i = 0; i < dim; i++)
  {
    for (int j = 0; j <= i; j++)
    {
      double value = mat[i][j];
      for (int k = 0; k < j; k++)
      {
        value -= mat[i][k] * mat[j][k];
      }
      if (!isfinite(value) || (i == j && value <= 0.0))
      {
        return false;
      }
      mat[i][j] = (i == j) ? sqrt(value) : (value / mat[j][j]);
    }
  }

  // 2. 原地下三角求逆：下三角存放 L^{-1}（按行从左到右不覆写未读元素）
  for (int i = 0; i < dim; i++)
  {
    double inv_diag = 1.0 / mat[i][i];
    for (int j = 0; j < i; j++)
    {
      double sum = 0.0;
      for (int k = j; k < i; k++)
      {
        sum += mat[i][k] * mat[k][j];
      }
      double entry = -sum * inv_diag;
      if (!isfinite(entry))
      {
        return false;
      }
      mat[i][j] = entry;
    }
    mat[i][i] = inv_diag;
    if (!isfinite(mat[i][i]))
    {
      return false;
    }
  }

  // 3. 原地计算 A^{-1} = (L^{-1})^T * L^{-1}（仅写下三角，随后镜像至上三角）
  for (int i = 0; i < dim; i++)
  {
    for (int j = 0; j <= i; j++)
    {
      double sum = 0.0;
      for (int k = i; k < dim; k++)
      {
        sum += mat[k][i] * mat[k][j];
      }
      if (!isfinite(sum))
      {
        return false;
      }
      mat[i][j] = sum;
    }
  }
  for (int i = 0; i < dim; i++)
  {
    for (int j = 0; j < i; j++)
    {
      mat[j][i] = mat[i][j];
    }
  }
  return true;
}

/**
 * @brief 累计回归向量与实际电流的充分统计量
 */
static void SysidAccumulate(SysidStatistics *statistics,
                            const float x[SYSID_MAX_PARAMS], int dim, float y,
                            float decay)
{
  for (int i = 0; i < dim; i++)
  {
    statistics->output[i] = decay * statistics->output[i] + (double)x[i] * y;
    for (int j = 0; j < dim; j++)
    {
      statistics->information[i][j] =
          decay * statistics->information[i][j] + (double)x[i] * x[j];
    }
  }
  statistics->energy = decay * statistics->energy + (double)y * y;
  statistics->count++;
}

/**
 * @brief 计算指定模型在记录窗口上的残差平方和
 */
static double SysidResidual(const SysidStatistics *statistics,
                            const double coefficient[SYSID_MAX_PARAMS], int dim)
{
  double residual = statistics->energy;
  for (int i = 0; i < dim; i++)
  {
    residual -= 2.0 * coefficient[i] * statistics->output[i];
    for (int j = 0; j < dim; j++)
    {
      residual +=
          coefficient[i] * statistics->information[i][j] * coefficient[j];
    }
  }
  return fmax(residual, 0.0);
}

/**
 * @brief 枚举阻尼与摩擦非负约束并重新拟合自由参数（仅保留单份工作矩阵）
 */
static bool SysidFit(const SysidStatistics *statistics, int dim,
                     double coefficient[SYSID_MAX_PARAMS], double *variance)
{
  double best = INFINITY;
  double work[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];
  for (unsigned int mask = 0U; mask < 4U; mask++)
  {
    bool fixed[SYSID_MAX_PARAMS] = {false, (mask & 1U) != 0U,
                                    (mask & 2U) != 0U, false, false};
    for (int i = 0; i < dim; i++)
    {
      for (int j = 0; j < dim; j++)
      {
        work[i][j] = (fixed[i] || fixed[j])
                         ? (i == j ? 1.0 : 0.0)
                         : statistics->information[i][j];
      }
    }
    if (!SysidInvertInPlace(work, dim))
    {
      continue;
    }
    double candidate[SYSID_MAX_PARAMS] = {0};
    bool finite_ok = true;
    for (int i = 0; i < dim; i++)
    {
      if (fixed[i])
      {
        continue;
      }
      for (int j = 0; j < dim; j++)
      {
        if (!fixed[j])
        {
          candidate[i] += work[i][j] * statistics->output[j];
        }
      }
      if (!isfinite(candidate[i]))
      {
        finite_ok = false;
        break;
      }
    }
    if (!finite_ok || candidate[1] < 0.0 || candidate[2] < 0.0)
    {
      continue;
    }
    double residual = SysidResidual(statistics, candidate, dim);
    if (residual < best)
    {
      best = residual;
      memcpy(coefficient, candidate, sizeof(candidate));
      if (variance != NULL)
      {
        unsigned int parameters =
            (unsigned int)dim - (fixed[1] ? 1U : 0U) - (fixed[2] ? 1U : 0U);
        double noise = fmax(residual, 1.0e-12 * statistics->energy);
        *variance = noise / fmax((double)statistics->count - parameters, 1.0) *
                    work[0][0];
      }
    }
  }
  return isfinite(best);
}

/**
 * @brief 用相邻不重叠的动态数据段检验惯量与交叉预测
 */
static void SysidValidate(SysidObject *sysid, int dim)
{
  if (sysid->block.count < SYSID_VALIDATION_WINDOWS)
  {
    return;
  }
  sysid->validation_status = kSysidInsufficientSamples;
  sysid->validation_fitness = 0.0f;
  double current[SYSID_MAX_PARAMS], previous[SYSID_MAX_PARAMS];
  double current_variance, previous_variance;
  if (sysid->previous_block.count >= SYSID_VALIDATION_WINDOWS)
  {
    sysid->validation_status = kSysidInsufficientExcitation;
    if (!SysidFit(&sysid->block, dim, current, &current_variance) ||
        !SysidFit(&sysid->previous_block, dim, previous, &previous_variance))
    {
      sysid->previous_block = sysid->block;
      memset(&sysid->block, 0, sizeof(sysid->block));
      return;
    }
    double a = 1.0 - SysidResidual(&sysid->block, previous, dim) /
                         fmax(sysid->block.energy, 1.0e-12);
    double b = 1.0 - SysidResidual(&sysid->previous_block, current, dim) /
                         fmax(sysid->previous_block.energy, 1.0e-12);
    sysid->validation_fitness = (float)fmin(a, b);
    bool validated = current[0] > 3.0 * sqrt(current_variance) &&
                     previous[0] > 3.0 * sqrt(previous_variance) &&
                     fabs(current[0] - previous[0]) <=
                         3.0 * sqrt(current_variance + previous_variance) &&
                     sysid->validation_fitness >= 0.75f;
    if (current[0] <= 0.0 || previous[0] <= 0.0)
    {
      sysid->validation_status = kSysidInvalidModel;
    }
    else if (current[0] > 3.0 * sqrt(current_variance) &&
             previous[0] > 3.0 * sqrt(previous_variance))
    {
      sysid->validation_status =
          validated ? kSysidModelReady : kSysidInconsistentModel;
    }
  }
  sysid->previous_block = sysid->block;
  memset(&sysid->block, 0, sizeof(sysid->block));
}

/**
 * @brief 按标量观测执行 SIFt-RLS（单工作矩阵原地求逆，压低栈占用）
 */
static bool SysidSubspaceUpdate(SysidObject *sysid,
                                const float x[SYSID_MAX_PARAMS], int dim,
                                float error, float decay)
{
  double rx[SYSID_MAX_PARAMS] = {0};
  double norm = 0.0;
  double projection = 0.0;
  for (int i = 0; i < dim; i++)
  {
    norm += (double)x[i] * x[i];
    for (int j = 0; j < dim; j++)
    {
      rx[i] += sysid->information[i][j] * x[j];
    }
    projection += x[i] * rx[i];
  }
  if (norm < 1.0e-8 || !isfinite(projection) || projection <= 0.0)
  {
    return false;
  }

  double work[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];
  double forget_coeff = (1.0 - decay) / projection;
  for (int i = 0; i < dim; i++)
  {
    for (int j = 0; j < dim; j++)
    {
      work[i][j] = sysid->information[i][j] - forget_coeff * rx[i] * rx[j] +
                   (double)x[i] * x[j];
    }
  }
  if (!SysidInvertInPlace(work, dim))
  {
    return false;
  }

  for (int i = 0; i < dim; i++)
  {
    double gain = 0.0;
    for (int j = 0; j < dim; j++)
    {
      gain += work[i][j] * x[j];
    }
    sysid->coefficient[i] += (float)(gain * error);
    for (int j = 0; j < dim; j++)
    {
      sysid->covariance[i][j] = (float)work[i][j];
      sysid->information[i][j] +=
          (double)x[i] * x[j] - forget_coeff * rx[i] * rx[j];
    }
  }
  return true;
}

/**
 * @brief 用非重叠积分窗口更新电流坐标机械模型（无角度版本，兼容原 4 参数接口）
 */
bool SysidUpdate(SysidObject *sysid, float current, float omega)
{
  return SysidUpdateWithAngle(sysid, current, omega, 0.0f);
}

/**
 * @brief 用非重叠积分窗口更新电流坐标机械模型（支持重力基函数模式）
 * @param sysid 辨识器对象指针
 * @param current 实际反馈电流（A）
 * @param omega 与控制器一致的角速度（rad/s）
 * @param angle 当前机构角度（rad，gravity_mode 为 None 时忽略）
 * @return 是否完成一个辨识窗口
 */
bool SysidUpdateWithAngle(SysidObject *sysid, float current, float omega,
                          float angle)
{
  if (sysid == NULL || !sysid->initialized || !isfinite(current) ||
      !isfinite(omega) || !isfinite(angle))
  {
    return false;
  }
  sysid->current_history[sysid->history_index] = current;
  uint8_t delay = sysid->config.current_delay_samples;
  uint8_t index =
      (uint8_t)((sysid->history_index + SYSID_MAX_CURRENT_DELAY + 1U - delay) %
                (SYSID_MAX_CURRENT_DELAY + 1U));
  sysid->history_index =
      (uint8_t)((sysid->history_index + 1U) % (SYSID_MAX_CURRENT_DELAY + 1U));
  if (sysid->history_count < delay)
  {
    sysid->history_count++;
    return false;
  }
  current = sysid->current_history[index];
  const SysidConfig *config = &sysid->config;
  int dim = SysidParamDim(config->gravity_mode);
  float minimum_speed = config->minimum_speed > 0.0f
                            ? config->minimum_speed
                            : 0.01f * config->omega_scale;
  if (!sysid->has_sample)
  {
    sysid->has_sample = true;
    sysid->start_omega = omega;
    sysid->previous_omega = omega;
    sysid->previous_current = current;
    sysid->previous_angle = angle;
    sysid->sliding_window = fabsf(omega) >= minimum_speed;
    return false;
  }
  float dt = config->sampling_time;
  sysid->sliding_window = sysid->sliding_window &&
                          fabsf(omega) >= minimum_speed &&
                          omega * sysid->start_omega > 0.0f;
  sysid->integral[0] += 0.5f * (current + sysid->previous_current) * dt;
  sysid->integral[1] += 0.5f * (omega + sysid->previous_omega) * dt;
  sysid->integral[2] +=
      0.5f *
      (SysidDirection(omega, config->omega_scale) +
       SysidDirection(sysid->previous_omega, config->omega_scale)) *
      dt;
  if (config->gravity_mode != kSysidGravityNone)
  {
    sysid->integral_cos +=
        0.5f * (cosf(angle) + cosf(sysid->previous_angle)) * dt;
    if (config->gravity_mode == kSysidGravityCosSin)
    {
      sysid->integral[3] +=
          0.5f * (sinf(angle) + sinf(sysid->previous_angle)) * dt;
    }
  }
  sysid->previous_omega = omega;
  sysid->previous_current = current;
  sysid->previous_angle = angle;
  sysid->elapsed += dt;
  if (sysid->elapsed + 0.25f * dt < config->window_time)
  {
    return false;
  }

  float x[SYSID_MAX_PARAMS] = {0};
  x[0] = (omega - sysid->start_omega) / config->omega_scale;
  x[1] = sysid->integral[1] / (config->omega_scale * config->window_time);
  x[2] = sysid->integral[2] / config->window_time;
  if (config->gravity_mode == kSysidGravityNone)
  {
    x[3] = sysid->elapsed / config->window_time;
  }
  else
  {
    x[3] = sysid->integral_cos / config->window_time;
    if (config->gravity_mode == kSysidGravityCosSin)
    {
      x[4] = sysid->integral[3] / config->window_time;
    }
  }
  float y = sysid->integral[0] / (config->current_scale * config->window_time);
  if (!sysid->sliding_window)
  {
    sysid->rejected_windows++;
    memset(sysid->integral, 0, sizeof(sysid->integral));
    sysid->integral_cos = 0.0f;
    sysid->elapsed = 0.0f;
    sysid->start_omega = omega;
    sysid->sliding_window = fabsf(omega) >= minimum_speed;
    return true;
  }
  float prediction = 0.0f;
  float px[SYSID_MAX_PARAMS] = {0};
  for (int i = 0; i < dim; i++)
  {
    prediction += x[i] * sysid->coefficient[i];
    for (int j = 0; j < dim; j++)
    {
      px[i] += sysid->covariance[i][j] * x[j];
    }
  }
  float decay = config->memory_time > 0.0f
                    ? expf(-sysid->elapsed / config->memory_time)
                    : 1.0f;
  decay = fmaxf(decay, 0.5f);
  float denominator = decay;
  for (int i = 0; i < dim; i++)
  {
    denominator += x[i] * px[i];
  }
  float error = y - prediction;
  bool updated = false;
  if (config->method == kSysidSubspace)
  {
    updated = SysidSubspaceUpdate(sysid, x, dim, error, decay);
  }
  else if (isfinite(denominator) && denominator > 1.0e-9f)
  {
    for (int i = 0; i < dim; i++)
    {
      sysid->coefficient[i] += px[i] * error / denominator;
      for (int j = i; j < dim; j++)
      {
        float value =
            (sysid->covariance[i][j] - px[i] * px[j] / denominator) / decay;
        if (i == j)
        {
          value = fmaxf(value, 1.0e-9f);
        }
        sysid->covariance[i][j] = value;
        sysid->covariance[j][i] = value;
      }
    }
    // 限制未观测方向的协方差增长
    float scale[SYSID_MAX_PARAMS];
    for (int i = 0; i < dim; i++)
    {
      scale[i] = sqrtf(fminf(10000.0f / sysid->covariance[i][i], 1.0f));
    }
    for (int i = 0; i < dim; i++)
    {
      for (int j = 0; j < dim; j++)
      {
        sysid->covariance[i][j] *= scale[i] * scale[j];
      }
    }
    updated = true;
  }
  if (updated)
  {
    sysid->excitation = decay * sysid->excitation + x[0] * x[0];
    sysid->count++;
    SysidAccumulate(&sysid->statistics, x, dim, y, decay);
    // 匀速窗口参与摩擦/重力估计，不消耗惯量验证的数据段
    if (fabsf(x[0]) > 0.0002f)
    {
      SysidAccumulate(&sysid->block, x, dim, y, 1.0f);
      SysidValidate(sysid, dim);
    }
  }
  memset(sysid->integral, 0, sizeof(sysid->integral));
  sysid->integral_cos = 0.0f;
  sysid->elapsed = 0.0f;
  sysid->start_omega = omega;
  sysid->sliding_window = fabsf(omega) >= minimum_speed;
  return true;
}

/**
 * @brief 读取具有足够动态激励的机械模型
 */
bool SysidGetModel(const SysidObject *sysid, SysidModel *model)
{
  if (sysid == NULL || model == NULL || !sysid->initialized)
  {
    return false;
  }
  *model = (SysidModel){.count = sysid->count,
                        .validation_fitness = sysid->validation_fitness,
                        .status = sysid->count < 2U * SYSID_VALIDATION_WINDOWS
                                      ? kSysidInsufficientSamples
                                      : kSysidInvalidModel};
  int dim = SysidParamDim(sysid->config.gravity_mode);
  for (int i = 0; i < dim; i++)
  {
    if (!isfinite(sysid->covariance[i][i]) || sysid->covariance[i][i] <= 0.0f)
    {
      return false;
    }
  }

  // 直接在协方差 P 上以 Schur 补闭式求解 min_{theta_F=0} (theta-theta_hat)^T P^{-1} (theta-theta_hat)
  double best_cost = INFINITY;
  double coefficient[SYSID_MAX_PARAMS] = {0};
  double c1 = (double)sysid->coefficient[1];
  double c2 = (double)sysid->coefficient[2];
  double p11 = (double)sysid->covariance[1][1];
  double p12 = (double)sysid->covariance[1][2];
  double p21 = (double)sysid->covariance[2][1];
  double p22 = (double)sysid->covariance[2][2];

  for (unsigned int mask = 0U; mask < 4U; mask++)
  {
    bool fix1 = (mask & 1U) != 0U;
    bool fix2 = (mask & 2U) != 0U;
    double lam1 = 0.0;
    double lam2 = 0.0;
    double cost = 0.0;

    if (fix1 && fix2)
    {
      double det = p11 * p22 - p12 * p21;
      if (!isfinite(det) || det <= 1.0e-18)
      {
        continue;
      }
      lam1 = (p22 * c1 - p12 * c2) / det;
      lam2 = (p11 * c2 - p21 * c1) / det;
      cost = c1 * lam1 + c2 * lam2;
    }
    else if (fix1)
    {
      lam1 = c1 / p11;
      cost = c1 * lam1;
    }
    else if (fix2)
    {
      lam2 = c2 / p22;
      cost = c2 * lam2;
    }
    if (!isfinite(cost) || !isfinite(lam1) || !isfinite(lam2))
    {
      continue;
    }

    double candidate[SYSID_MAX_PARAMS] = {0};
    bool ok = true;
    for (int i = 0; i < dim; i++)
    {
      double val = (double)sysid->coefficient[i] -
                   (double)sysid->covariance[i][1] * lam1 -
                   (double)sysid->covariance[i][2] * lam2;
      if (!isfinite(val))
      {
        ok = false;
        break;
      }
      candidate[i] = val;
    }
    if (fix1)
    {
      candidate[1] = 0.0;
    }
    if (fix2)
    {
      candidate[2] = 0.0;
    }
    if (!ok || candidate[1] < 0.0 || candidate[2] < 0.0)
    {
      continue;
    }
    if (cost < best_cost)
    {
      best_cost = cost;
      memcpy(coefficient, candidate, sizeof(coefficient));
    }
  }
  if (!isfinite(best_cost))
  {
    return false;
  }
  model->inertia = (float)coefficient[0] * sysid->config.current_scale *
                   sysid->config.window_time / sysid->config.omega_scale;
  model->viscous = (float)coefficient[1] * sysid->config.current_scale /
                   sysid->config.omega_scale;
  model->friction = (float)coefficient[2] * sysid->config.current_scale;
  if (sysid->config.gravity_mode == kSysidGravityNone)
  {
    model->bias = (float)coefficient[3] * sysid->config.current_scale;
    model->gravity_cos = 0.0f;
    model->gravity_sin = 0.0f;
    model->gravity_amplitude = 0.0f;
    model->gravity_zero_angle = 0.0f;
  }
  else if (sysid->config.gravity_mode == kSysidGravityCos)
  {
    model->bias = 0.0f;
    model->gravity_cos = (float)coefficient[3] * sysid->config.current_scale;
    model->gravity_sin = 0.0f;
    model->gravity_amplitude = fabsf(model->gravity_cos);
    model->gravity_zero_angle =
        (model->gravity_cos >= 0.0f) ? 0.0f : (float)M_PI;
  }
  else
  {
    model->bias = 0.0f;
    model->gravity_cos = (float)coefficient[3] * sysid->config.current_scale;
    model->gravity_sin = (float)coefficient[4] * sysid->config.current_scale;
    model->gravity_amplitude = hypotf(model->gravity_cos, model->gravity_sin);
    model->gravity_zero_angle =
        atan2f(-model->gravity_sin, model->gravity_cos);
  }
  model->fitness =
      (float)(1.0 - SysidResidual(&sysid->statistics, coefficient, dim) /
                        fmax(sysid->statistics.energy, 1.0e-12));
  model->validation_fitness = sysid->validation_fitness;
  model->count = sysid->count;
  bool physical = isfinite(model->inertia) && model->inertia > 0.0f &&
                  isfinite(model->viscous) && model->viscous >= 0.0f &&
                  isfinite(model->friction) && isfinite(model->bias) &&
                  isfinite(model->gravity_cos) &&
                  isfinite(model->gravity_sin) && isfinite(model->fitness) &&
                  model->fitness >= 0.75f;
  if (model->count < 2U * SYSID_VALIDATION_WINDOWS)
  {
    model->status = kSysidInsufficientSamples;
  }
  else if (!physical)
  {
    model->status = kSysidInvalidModel;
  }
  else if (sysid->excitation <= 1.0e-4f || sysid->covariance[0][0] >= 100.0f)
  {
    model->status = kSysidInsufficientExcitation;
  }
  else
  {
    model->status = sysid->validation_status;
  }
  return model->status == kSysidModelReady;
}

/**
 * @brief 清除跨阶段的积分窗口，保留已辨识参数与电流历史
 */
void SysidResetWindow(SysidObject *sysid)
{
  if (sysid != NULL)
  {
    memset(sysid->integral, 0, sizeof(sysid->integral));
    sysid->integral_cos = 0.0f;
    sysid->elapsed = 0.0f;
    sysid->has_sample = false;
  }
}

/**
 * @brief 初始化独立速度预测，后续样本不再修改模型
 */
bool SysidPredictionInit(SysidPrediction *prediction, const SysidConfig *config,
                         const SysidModel *model)
{
  if (prediction == NULL || config == NULL || model == NULL ||
      !isfinite(config->sampling_time) || config->sampling_time <= 0.0f ||
      !isfinite(config->minimum_speed) || config->minimum_speed < 0.0f ||
      !isfinite(config->omega_scale) || config->omega_scale <= 0.0f ||
      config->current_delay_samples > SYSID_MAX_CURRENT_DELAY ||
      !SysidGravityModeValid(config->gravity_mode) ||
      !isfinite(model->inertia) || model->inertia <= 0.0f ||
      !isfinite(model->viscous) || model->viscous < 0.0f ||
      !isfinite(model->friction) || model->friction < 0.0f ||
      !isfinite(model->bias) || !isfinite(model->gravity_cos) ||
      !isfinite(model->gravity_sin))
  {
    return false;
  }
  memset(prediction, 0, sizeof(*prediction));
  prediction->config = *config;
  prediction->model = *model;
  return true;
}

/**
 * @brief 用配对电流自由预测连续滑动片段（无角度版本，兼容原接口）
 */
bool SysidPredictionUpdate(SysidPrediction *prediction, float current,
                           float omega)
{
  return SysidPredictionUpdateWithAngle(prediction, current, omega, 0.0f);
}

/**
 * @brief 用配对电流自由预测连续滑动片段（支持扣除重力负载项）
 */
bool SysidPredictionUpdateWithAngle(SysidPrediction *prediction, float current,
                                    float omega, float angle)
{
  if (prediction == NULL || !isfinite(current) || !isfinite(omega) ||
      !isfinite(angle) || prediction->model.inertia <= 0.0f)
  {
    return false;
  }
  uint8_t delay = prediction->config.current_delay_samples;
  prediction->current_history[prediction->history_index] = current;
  uint8_t index = (uint8_t)((prediction->history_index +
                             SYSID_MAX_CURRENT_DELAY + 1U - delay) %
                            (SYSID_MAX_CURRENT_DELAY + 1U));
  prediction->history_index = (uint8_t)((prediction->history_index + 1U) %
                                        (SYSID_MAX_CURRENT_DELAY + 1U));
  if (prediction->history_count < delay)
  {
    prediction->history_count++;
    return false;
  }
  current = prediction->current_history[index];
  float minimum = prediction->config.minimum_speed > 0.0f
                      ? prediction->config.minimum_speed
                      : 0.01f * prediction->config.omega_scale;
  if (fabsf(omega) < minimum)
  {
    prediction->active = false;
    prediction->previous_current = current;
    return false;
  }
  if (!prediction->active || omega * prediction->initial <= 0.0f ||
      prediction->elapsed >= 0.25f)
  {
    prediction->predicted = omega;
    prediction->initial = omega;
    prediction->elapsed = 0.0f;
    prediction->previous_current = current;
    prediction->active = true;
    prediction->segments++;
    return false;
  }
  const SysidModel *model = &prediction->model;
  float dt = prediction->config.sampling_time;
  float gravity_load = 0.0f;
  if (prediction->config.gravity_mode != kSysidGravityNone)
  {
    gravity_load = model->gravity_cos * cosf(angle) +
                   model->gravity_sin * sinf(angle);
  }
  float input =
      0.5f * (current + prediction->previous_current) - model->bias - gravity_load;
  float velocity = prediction->predicted;
  float direction =
      velocity == 0.0f ? copysignf(1.0f, input) : copysignf(1.0f, velocity);
  float force = input - model->friction * direction;
  float rate = model->viscous / model->inertia;
  float next = expf(-rate * dt) * velocity +
               force / model->inertia *
                   (rate > 1.0e-6f ? -expm1f(-rate * dt) / rate : dt);
  if ((velocity == 0.0f || velocity * next < 0.0f) &&
      fabsf(input) <= model->friction)
  {
    next = 0.0f;
  }
  prediction->predicted = next;
  prediction->previous_current = current;
  prediction->elapsed += dt;
  double error = (double)next - omega;
  double change = (double)omega - prediction->initial;
  prediction->error += error * error;
  prediction->energy += change * change;
  prediction->samples++;
  return true;
}

/**
 * @brief 读取独立片段的速度预测质量
 */
bool SysidPredictionGetResult(const SysidPrediction *prediction,
                              SysidModel *model)
{
  if (prediction == NULL || model == NULL || prediction->samples == 0U)
  {
    return false;
  }
  model->velocity_rmse = (float)sqrt(prediction->error / prediction->samples);
  model->velocity_fitness =
      (float)(1.0 - prediction->error / fmax(prediction->energy, 1.0e-12));
  return prediction->samples * prediction->config.sampling_time >= 0.5f &&
         prediction->segments >= 4U &&
         prediction->energy > 1.0e-4 * prediction->config.omega_scale *
                                  prediction->config.omega_scale &&
         isfinite(model->velocity_fitness) && model->velocity_fitness >= 0.75f;
}
