#include "alg_sysid.h"

#include "alg_conversion.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define ALG_SYSID_NOINLINE __attribute__((noinline))
#else
#define ALG_SYSID_NOINLINE
#endif

static int SysidParamDim(SysidGravityMode mode)
{
  return (mode == kSysidGravityCosSin) ? 5 : 4;
}

static bool SysidGravityModeValid(SysidGravityMode mode)
{
  return mode == kSysidGravityNone || mode == kSysidGravityCos || mode == kSysidGravityCosSin;
}

bool SysidInit(SysidObject *sysid, const SysidConfig *config)
{
  if (sysid == NULL || config == NULL || !isfinite(config->sampling_time) ||
      config->sampling_time <= 0.0f || !isfinite(config->window_time) ||
      config->window_time < config->sampling_time || !isfinite(config->current_scale) ||
      config->current_scale <= 0.0f || !isfinite(config->omega_scale) ||
      config->omega_scale <= 0.0f || !isfinite(config->memory_time) || config->memory_time < 0.0f ||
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
  for (int i = 0; i < dim; ++i)
  {
    sysid->covariance[i][i] = 10000.0f;
    sysid->information[i][i] = 0.0001;
  }
  sysid->initialized = true;
  return true;
}

static float SysidDirection(float omega, float scale)
{
  return fminf(fmaxf(omega / (0.01f * scale), -1.0f), 1.0f);
}

static bool SysidInvertInPlace(double mat[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS], int dim)
{
  // 1. 原地 Cholesky 分解：下三角存 L
  for (int i = 0; i < dim; ++i)
  {
    for (int j = 0; j <= i; ++j)
    {
      double value = mat[i][j];
      for (int k = 0; k < j; ++k)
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

  // 2. 原地下三角求逆：下三角存 L^{-1}
  for (int i = 0; i < dim; ++i)
  {
    double inv_diag = 1.0 / mat[i][i];
    for (int j = 0; j < i; ++j)
    {
      double sum = 0.0;
      for (int k = j; k < i; ++k)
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

  // 3. 原地计算 A^{-1} = (L^{-1})^T * L^{-1} 并镜像对称
  for (int i = 0; i < dim; ++i)
  {
    for (int j = 0; j <= i; ++j)
    {
      double sum = 0.0;
      for (int k = i; k < dim; ++k)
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
  for (int i = 0; i < dim; ++i)
  {
    for (int j = 0; j < i; ++j)
    {
      mat[j][i] = mat[i][j];
    }
  }
  return true;
}

static void SysidAccumulate(SysidStatistics *statistics, const float x[SYSID_MAX_PARAMS], int dim,
                            float y, float decay)
{
  double decay_d = (double)decay;
  double y_d = (double)y;
  for (int i = 0; i < dim; ++i)
  {
    double xi = (double)x[i];
    statistics->output[i] = decay_d * statistics->output[i] + xi * y_d;
    for (int j = 0; j < dim; ++j)
    {
      statistics->information[i][j] = decay_d * statistics->information[i][j] + xi * (double)x[j];
    }
  }
  statistics->energy = decay_d * statistics->energy + y_d * y_d;
  statistics->count++;
}

static double SysidResidual(const SysidStatistics *statistics,
                            const double coefficient[SYSID_MAX_PARAMS], int dim)
{
  double residual = statistics->energy;
  for (int i = 0; i < dim; ++i)
  {
    residual -= 2.0 * coefficient[i] * statistics->output[i];
    for (int j = 0; j < dim; ++j)
    {
      residual += coefficient[i] * statistics->information[i][j] * coefficient[j];
    }
  }
  return fmax(residual, 0.0);
}

static bool SysidFit(const SysidStatistics *statistics, int dim,
                     double coefficient[SYSID_MAX_PARAMS], double *variance)
{
  double best = INFINITY;
  double work[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];

  for (unsigned int mask = 0U; mask < 4U; ++mask)
  {
    bool fixed[SYSID_MAX_PARAMS] = {false, (mask & 1U) != 0U, (mask & 2U) != 0U, false, false};
    for (int i = 0; i < dim; ++i)
    {
      for (int j = 0; j < dim; ++j)
      {
        work[i][j] =
            (fixed[i] || fixed[j]) ? ((i == j) ? 1.0 : 0.0) : statistics->information[i][j];
      }
    }
    if (!SysidInvertInPlace(work, dim))
    {
      continue;
    }

    double candidate[SYSID_MAX_PARAMS] = {0};
    bool finite_ok = true;
    for (int i = 0; i < dim; ++i)
    {
      if (fixed[i])
      {
        continue;
      }
      for (int j = 0; j < dim; ++j)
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
        unsigned int parameters = (unsigned int)dim - (fixed[1] ? 1U : 0U) - (fixed[2] ? 1U : 0U);
        double noise = fmax(residual, 1.0e-12 * statistics->energy);
        *variance = noise / fmax((double)statistics->count - (double)parameters, 1.0) * work[0][0];
      }
    }
  }
  return isfinite(best);
}

static ALG_SYSID_NOINLINE void SysidValidate(SysidObject *sysid, int dim)
{
  if (sysid->block.count < SYSID_VALIDATION_WINDOWS)
  {
    return;
  }
  sysid->validation_status = kSysidInsufficientSamples;
  sysid->validation_fitness = 0.0f;

  double current[SYSID_MAX_PARAMS];
  double previous[SYSID_MAX_PARAMS];
  double current_variance = 0.0;
  double previous_variance = 0.0;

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
    double a =
        1.0 - SysidResidual(&sysid->block, previous, dim) / fmax(sysid->block.energy, 1.0e-12);
    double b = 1.0 - SysidResidual(&sysid->previous_block, current, dim) /
                         fmax(sysid->previous_block.energy, 1.0e-12);
    sysid->validation_fitness = (float)fmin(a, b);

    double curr_sigma = sqrt(fmax(current_variance, 0.0));
    double prev_sigma = sqrt(fmax(previous_variance, 0.0));
    double comb_sigma = sqrt(fmax(current_variance + previous_variance, 0.0));
    bool strong_inertia = (current[0] > 3.0 * curr_sigma) && (previous[0] > 3.0 * prev_sigma);
    bool validated = strong_inertia && (fabs(current[0] - previous[0]) <= 3.0 * comb_sigma) &&
                     (sysid->validation_fitness >= 0.75f);

    if (current[0] <= 0.0 || previous[0] <= 0.0)
    {
      sysid->validation_status = kSysidInvalidModel;
    }
    else if (strong_inertia)
    {
      sysid->validation_status = validated ? kSysidModelReady : kSysidInconsistentModel;
    }
  }
  sysid->previous_block = sysid->block;
  memset(&sysid->block, 0, sizeof(sysid->block));
}

static ALG_SYSID_NOINLINE bool SysidSubspaceUpdate(SysidObject *sysid,
                                                   const float x[SYSID_MAX_PARAMS], int dim,
                                                   float error, float decay)
{
  double rx[SYSID_MAX_PARAMS] = {0};
  double norm = 0.0;
  double projection = 0.0;
  for (int i = 0; i < dim; ++i)
  {
    double xi = (double)x[i];
    norm += xi * xi;
    for (int j = 0; j < dim; ++j)
    {
      rx[i] += sysid->information[i][j] * (double)x[j];
    }
    projection += xi * rx[i];
  }
  if (norm < 1.0e-8 || !isfinite(projection) || projection <= 0.0)
  {
    return false;
  }

  double work[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];
  double forget_coeff = (1.0 - (double)decay) / projection;
  for (int i = 0; i < dim; ++i)
  {
    double xi = (double)x[i];
    for (int j = 0; j < dim; ++j)
    {
      double val = sysid->information[i][j] - forget_coeff * rx[i] * rx[j] + xi * (double)x[j];
      work[i][j] = val;
    }
  }
  // 对称化工作矩阵，避免数值舍入破坏 Cholesky 假定
  for (int i = 0; i < dim; ++i)
  {
    for (int j = i + 1; j < dim; ++j)
    {
      double sym = 0.5 * (work[i][j] + work[j][i]);
      work[i][j] = sym;
      work[j][i] = sym;
    }
  }
  if (!SysidInvertInPlace(work, dim))
  {
    return false;
  }

  double err_d = (double)error;
  for (int i = 0; i < dim; ++i)
  {
    double gain = 0.0;
    for (int j = 0; j < dim; ++j)
    {
      gain += work[i][j] * (double)x[j];
    }
    float next_coeff = sysid->coefficient[i] + (float)(gain * err_d);
    if (!isfinite(next_coeff))
    {
      return false;
    }
    sysid->coefficient[i] = next_coeff;
    double xi = (double)x[i];
    for (int j = i; j < dim; ++j)
    {
      sysid->covariance[i][j] = (float)work[i][j];
      sysid->covariance[j][i] = (float)work[i][j];
      double next_inf = sysid->information[i][j] + xi * (double)x[j] - forget_coeff * rx[i] * rx[j];
      sysid->information[i][j] = next_inf;
      sysid->information[j][i] = next_inf;
    }
  }
  return true;
}

bool SysidUpdate(SysidObject *sysid, float current, float omega)
{
  return SysidUpdateWithAngle(sysid, current, omega, 0.0f);
}

bool SysidUpdateWithAngle(SysidObject *sysid, float current, float omega, float angle)
{
  if (sysid == NULL || !sysid->initialized || !isfinite(current) || !isfinite(omega) ||
      !isfinite(angle))
  {
    return false;
  }

  sysid->current_history[sysid->history_index] = current;
  uint8_t delay = sysid->config.current_delay_samples;
  uint8_t index = (uint8_t)((sysid->history_index + SYSID_MAX_CURRENT_DELAY + 1U - delay) %
                            (SYSID_MAX_CURRENT_DELAY + 1U));
  sysid->history_index = (uint8_t)((sysid->history_index + 1U) % (SYSID_MAX_CURRENT_DELAY + 1U));
  if (sysid->history_count < delay)
  {
    sysid->history_count++;
    return false;
  }
  current = sysid->current_history[index];

  const SysidConfig *config = &sysid->config;
  int dim = SysidParamDim(config->gravity_mode);
  float minimum_speed =
      (config->minimum_speed > 0.0f) ? config->minimum_speed : (0.01f * config->omega_scale);

  float cur_cos = 0.0f;
  float cur_sin = 0.0f;
  if (config->gravity_mode != kSysidGravityNone)
  {
    cur_cos = cosf(angle);
    if (config->gravity_mode == kSysidGravityCosSin)
    {
      cur_sin = sinf(angle);
    }
  }

  if (!sysid->has_sample)
  {
    sysid->has_sample = true;
    sysid->start_omega = omega;
    sysid->previous_omega = omega;
    sysid->previous_current = current;
    sysid->previous_cos = cur_cos;
    sysid->previous_sin = cur_sin;
    sysid->sliding_window = fabsf(omega) >= minimum_speed;
    return false;
  }

  float dt = config->sampling_time;
  sysid->sliding_window =
      sysid->sliding_window && fabsf(omega) >= minimum_speed && (omega * sysid->start_omega > 0.0f);
  sysid->integral[0] += 0.5f * (current + sysid->previous_current) * dt;
  sysid->integral[1] += 0.5f * (omega + sysid->previous_omega) * dt;
  sysid->integral[2] += 0.5f *
                        (SysidDirection(omega, config->omega_scale) +
                         SysidDirection(sysid->previous_omega, config->omega_scale)) *
                        dt;
  if (config->gravity_mode != kSysidGravityNone)
  {
    sysid->integral_cos += 0.5f * (cur_cos + sysid->previous_cos) * dt;
    if (config->gravity_mode == kSysidGravityCosSin)
    {
      sysid->integral[3] += 0.5f * (cur_sin + sysid->previous_sin) * dt;
    }
  }

  sysid->previous_omega = omega;
  sysid->previous_current = current;
  sysid->previous_cos = cur_cos;
  sysid->previous_sin = cur_sin;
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
  for (int i = 0; i < dim; ++i)
  {
    prediction += x[i] * sysid->coefficient[i];
    for (int j = 0; j < dim; ++j)
    {
      px[i] += sysid->covariance[i][j] * x[j];
    }
  }

  float decay = (config->memory_time > 0.0f) ? expf(-sysid->elapsed / config->memory_time) : 1.0f;
  decay = fmaxf(decay, 0.5f);

  float denominator = decay;
  for (int i = 0; i < dim; ++i)
  {
    denominator += x[i] * px[i];
  }
  float error = y - prediction;
  bool updated = false;

  if (config->method == kSysidSubspace)
  {
    updated = SysidSubspaceUpdate(sysid, x, dim, error, decay);
  }
  else if (isfinite(denominator) && denominator > 1.0e-9f && isfinite(error))
  {
    bool finite_ok = true;
    for (int i = 0; i < dim; ++i)
    {
      float next_c = sysid->coefficient[i] + px[i] * error / denominator;
      if (!isfinite(next_c))
      {
        finite_ok = false;
        break;
      }
      sysid->coefficient[i] = next_c;
      for (int j = i; j < dim; ++j)
      {
        float value = (sysid->covariance[i][j] - px[i] * px[j] / denominator) / decay;
        if (!isfinite(value))
        {
          value = (i == j) ? 1.0e-9f : 0.0f;
        }
        if (i == j)
        {
          value = fmaxf(value, 1.0e-9f);
        }
        sysid->covariance[i][j] = value;
        sysid->covariance[j][i] = value;
      }
    }
    if (finite_ok)
    {
      float scale[SYSID_MAX_PARAMS];
      for (int i = 0; i < dim; ++i)
      {
        scale[i] = sqrtf(fminf(10000.0f / sysid->covariance[i][i], 1.0f));
      }
      for (int i = 0; i < dim; ++i)
      {
        for (int j = 0; j < dim; ++j)
        {
          sysid->covariance[i][j] *= scale[i] * scale[j];
        }
      }
      updated = true;
    }
  }

  if (updated)
  {
    sysid->excitation = decay * sysid->excitation + x[0] * x[0];
    sysid->count++;
    SysidAccumulate(&sysid->statistics, x, dim, y, decay);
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

bool SysidGetModel(const SysidObject *sysid, SysidModel *model)
{
  if (sysid == NULL || model == NULL || !sysid->initialized)
  {
    return false;
  }

  *model = (SysidModel){
      .count = sysid->count,
      .validation_fitness = sysid->validation_fitness,
      .status = (sysid->count < 2U * SYSID_VALIDATION_WINDOWS) ? kSysidInsufficientSamples
                                                               : kSysidInvalidModel,
  };

  int dim = SysidParamDim(sysid->config.gravity_mode);
  for (int i = 0; i < dim; ++i)
  {
    if (!isfinite(sysid->covariance[i][i]) || sysid->covariance[i][i] <= 0.0f)
    {
      return false;
    }
  }

  double best_cost = INFINITY;
  double coefficient[SYSID_MAX_PARAMS] = {0};
  double c1 = (double)sysid->coefficient[1];
  double c2 = (double)sysid->coefficient[2];
  double p11 = (double)sysid->covariance[1][1];
  double p12 = (double)sysid->covariance[1][2];
  double p21 = (double)sysid->covariance[2][1];
  double p22 = (double)sysid->covariance[2][2];

  for (unsigned int mask = 0U; mask < 4U; ++mask)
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
    for (int i = 0; i < dim; ++i)
    {
      double val = (double)sysid->coefficient[i] - (double)sysid->covariance[i][1] * lam1 -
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

  model->inertia = (float)coefficient[0] * sysid->config.current_scale * sysid->config.window_time /
                   sysid->config.omega_scale;
  model->viscous = (float)coefficient[1] * sysid->config.current_scale / sysid->config.omega_scale;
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
    model->gravity_zero_angle = (model->gravity_cos >= 0.0f) ? 0.0f : ALG_PI_F;
  }
  else
  {
    model->bias = 0.0f;
    model->gravity_cos = (float)coefficient[3] * sysid->config.current_scale;
    model->gravity_sin = (float)coefficient[4] * sysid->config.current_scale;
    model->gravity_amplitude = hypotf(model->gravity_cos, model->gravity_sin);
    model->gravity_zero_angle = atan2f(-model->gravity_sin, model->gravity_cos);
  }

  model->fitness = (float)(1.0 - SysidResidual(&sysid->statistics, coefficient, dim) /
                                     fmax(sysid->statistics.energy, 1.0e-12));
  model->validation_fitness = sysid->validation_fitness;
  model->count = sysid->count;

  bool physical = isfinite(model->inertia) && model->inertia > 0.0f && isfinite(model->viscous) &&
                  model->viscous >= 0.0f && isfinite(model->friction) && isfinite(model->bias) &&
                  isfinite(model->gravity_cos) && isfinite(model->gravity_sin) &&
                  isfinite(model->fitness) && model->fitness >= 0.75f;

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

bool SysidPredictionInit(SysidPrediction *prediction, const SysidConfig *config,
                         const SysidModel *model)
{
  if (prediction == NULL || config == NULL || model == NULL || !isfinite(config->sampling_time) ||
      config->sampling_time <= 0.0f || !isfinite(config->minimum_speed) ||
      config->minimum_speed < 0.0f || !isfinite(config->omega_scale) ||
      config->omega_scale <= 0.0f || config->current_delay_samples > SYSID_MAX_CURRENT_DELAY ||
      !SysidGravityModeValid(config->gravity_mode) || !isfinite(model->inertia) ||
      model->inertia <= 0.0f || !isfinite(model->viscous) || model->viscous < 0.0f ||
      !isfinite(model->friction) || model->friction < 0.0f || !isfinite(model->bias) ||
      !isfinite(model->gravity_cos) || !isfinite(model->gravity_sin))
  {
    return false;
  }
  memset(prediction, 0, sizeof(*prediction));
  prediction->config = *config;
  prediction->model = *model;
  return true;
}

bool SysidPredictionUpdate(SysidPrediction *prediction, float current, float omega)
{
  return SysidPredictionUpdateWithAngle(prediction, current, omega, 0.0f);
}

bool SysidPredictionUpdateWithAngle(SysidPrediction *prediction, float current, float omega,
                                    float angle)
{
  if (prediction == NULL || !isfinite(current) || !isfinite(omega) || !isfinite(angle) ||
      prediction->model.inertia <= 0.0f)
  {
    return false;
  }

  uint8_t delay = prediction->config.current_delay_samples;
  prediction->current_history[prediction->history_index] = current;
  uint8_t index = (uint8_t)((prediction->history_index + SYSID_MAX_CURRENT_DELAY + 1U - delay) %
                            (SYSID_MAX_CURRENT_DELAY + 1U));
  prediction->history_index =
      (uint8_t)((prediction->history_index + 1U) % (SYSID_MAX_CURRENT_DELAY + 1U));
  if (prediction->history_count < delay)
  {
    prediction->history_count++;
    return false;
  }
  current = prediction->current_history[index];

  float minimum = (prediction->config.minimum_speed > 0.0f)
                      ? prediction->config.minimum_speed
                      : (0.01f * prediction->config.omega_scale);
  if (fabsf(omega) < minimum)
  {
    prediction->active = false;
    prediction->previous_current = current;
    return false;
  }
  if (!prediction->active || (omega * prediction->initial <= 0.0f) || prediction->elapsed >= 0.25f)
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
    gravity_load = model->gravity_cos * cosf(angle) + model->gravity_sin * sinf(angle);
  }
  float input = 0.5f * (current + prediction->previous_current) - model->bias - gravity_load;
  float velocity = prediction->predicted;
  float direction = (velocity == 0.0f) ? copysignf(1.0f, input) : copysignf(1.0f, velocity);
  float force = input - model->friction * direction;
  float rate = model->viscous / model->inertia;
  float next = expf(-rate * dt) * velocity +
               force / model->inertia * ((rate > 1.0e-6f) ? (-expm1f(-rate * dt) / rate) : dt);
  if ((velocity == 0.0f || (velocity * next < 0.0f)) && fabsf(input) <= model->friction)
  {
    next = 0.0f;
  }
  prediction->predicted = next;
  prediction->previous_current = current;
  prediction->elapsed += dt;

  double error = (double)next - (double)omega;
  double change = (double)omega - (double)prediction->initial;
  prediction->error += error * error;
  prediction->energy += change * change;
  prediction->samples++;
  return true;
}

bool SysidPredictionGetResult(const SysidPrediction *prediction, SysidModel *model)
{
  if (prediction == NULL || model == NULL || prediction->samples == 0U)
  {
    return false;
  }
  model->velocity_rmse = (float)sqrt(prediction->error / (double)prediction->samples);
  model->velocity_fitness = (float)(1.0 - prediction->error / fmax(prediction->energy, 1.0e-12));
  double omega_scale_d = (double)prediction->config.omega_scale;
  return ((double)prediction->samples * (double)prediction->config.sampling_time >= 0.5) &&
         (prediction->segments >= 4U) &&
         (prediction->energy > 1.0e-4 * omega_scale_d * omega_scale_d) &&
         isfinite(model->velocity_fitness) && (model->velocity_fitness >= 0.75f);
}
