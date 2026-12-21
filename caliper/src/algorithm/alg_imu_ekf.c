#include "alg_imu_ekf.h"

#include <stdbool.h>

#include "alg_conversion.h"
#include "math.h"
#include "string.h"
/**
 * @brief 生成单位阵
 * @param data 目标矩阵数据指针
 * @param size 矩阵阶数
 */
static void EkfSetIdentity(float *data, uint16_t size)
{
  uint16_t i;
  memset(data, 0, (uint32_t)size * size * sizeof(float));
  for (i = 0; i < size; i++)
  {
    data[(uint32_t)i * size + i] = 1.0f;
  }
}
/**
 * @brief 安全的cos函数，避免分母接近0
 * @param x 输入角度
 * @return 保护后的cos值
 */
static float EkfSafeCos(float x)
{
  float c = cosf(x);
  if (c >= 0.0f && c < 1e-4f)
  {
    c = 1e-4f;
  }
  else if (c < 0.0f && c > -1e-4f)
  {
    c = -1e-4f;
  }
  return c;
}

/**
 * @brief 初始化先验协方差对角线（姿态与陀螺零偏采用物理量级初值）
 */
static void EkfInitCovariance(float *p_data)
{
  memset(p_data, 0, kEkfImuStateSize * kEkfImuStateSize * sizeof(float));
  for (uint8_t i = 0U; i < kEkfImuStateSize; ++i)
  {
    p_data[(uint32_t)i * kEkfImuStateSize + i] = (i < 3U) ? 0.1f : 1.0e-3f;
  }
}

/**
 * @brief 保持对称性并按同余变换约束协方差上界，严格维持正定性
 */
static void EkfNormalizeCovariance(float *p_data)
{
  float scale[kEkfImuStateSize];
  for (uint8_t r = 0U; r < kEkfImuStateSize; ++r)
  {
    uint8_t diag_idx = (uint8_t)(r * kEkfImuStateSize + r);
    if (p_data[diag_idx] < 1.0e-9f)
    {
      p_data[diag_idx] = 1.0e-9f;
    }
    for (uint8_t c = (uint8_t)(r + 1U); c < kEkfImuStateSize; ++c)
    {
      float sym = 0.5f * (p_data[r * kEkfImuStateSize + c] +
                          p_data[c * kEkfImuStateSize + r]);
      p_data[r * kEkfImuStateSize + c] = sym;
      p_data[c * kEkfImuStateSize + r] = sym;
    }
    scale[r] = (p_data[diag_idx] > 1.0e3f)
                   ? sqrtf(1.0e3f / p_data[diag_idx])
                   : 1.0f;
  }
  for (uint8_t r = 0U; r < kEkfImuStateSize; ++r)
  {
    for (uint8_t c = 0U; c < kEkfImuStateSize; ++c)
    {
      p_data[r * kEkfImuStateSize + c] *= scale[r] * scale[c];
    }
  }
}
/**
 * @brief 过程模型与状态雅可比
 * @param ekf EKF对象指针
 * @param gyro 陀螺仪角速度输入（rad/s）
 */
static void EkfPredictModelAndJacobian(ImuEkfObject *ekf,
                                       const float gyro[kEkfImuInputSize])
{
  float *x = ekf->x_data;
  float *x_minus = ekf->x_minus_data;
  float *f = ekf->f_data;
  const float dt = ekf->dt;
  const float phi = x[0];
  const float theta = x[1];
  const float sin_phi = sinf(phi);
  const float cos_phi = cosf(phi);
  const float cos_theta = EkfSafeCos(theta);
  const float tan_theta = sinf(theta) / cos_theta;
  const float sec_theta = 1.0f / cos_theta;
  const float sec_theta2 = sec_theta * sec_theta;
  const float p = gyro[0] - x[3];
  const float q = gyro[1] - x[4];
  const float r = gyro[2] - x[5];
  const float phi_dot = p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
  const float theta_dot = q * cos_phi - r * sin_phi;
  const float psi_dot = q * sin_phi * sec_theta + r * cos_phi * sec_theta;
  x_minus[0] = MathWrapPi(phi + dt * phi_dot);
  x_minus[1] = MathWrapPi(theta + dt * theta_dot);
  x_minus[2] = MathWrapPi(x[2] + dt * psi_dot);
  x_minus[3] = x[3];
  x_minus[4] = x[4];
  x_minus[5] = x[5];
  EkfSetIdentity(f, kEkfImuStateSize);
  f[0 * kEkfImuStateSize + 0] =
      1.0f + dt * (q * cos_phi * tan_theta - r * sin_phi * tan_theta);
  f[0 * kEkfImuStateSize + 1] = dt * (q * sin_phi + r * cos_phi) * sec_theta2;
  f[0 * kEkfImuStateSize + 3] = -dt;
  f[0 * kEkfImuStateSize + 4] = -dt * sin_phi * tan_theta;
  f[0 * kEkfImuStateSize + 5] = -dt * cos_phi * tan_theta;
  f[1 * kEkfImuStateSize + 0] = dt * (-q * sin_phi - r * cos_phi);
  f[1 * kEkfImuStateSize + 4] = -dt * cos_phi;
  f[1 * kEkfImuStateSize + 5] = dt * sin_phi;
  f[2 * kEkfImuStateSize + 0] = dt * (q * cos_phi - r * sin_phi) * sec_theta;
  f[2 * kEkfImuStateSize + 1] =
      dt * (q * sin_phi + r * cos_phi) * sec_theta * tan_theta;
  f[2 * kEkfImuStateSize + 4] = -dt * sin_phi * sec_theta;
  f[2 * kEkfImuStateSize + 5] = -dt * cos_phi * sec_theta;
}
/**
 * @brief 观测模型与观测雅可比
 * @param ekf EKF对象指针
 */
static void EkfMeasurementModelAndJacobian(ImuEkfObject *ekf)
{
  float *x_minus = ekf->x_minus_data;
  float *z_pred = ekf->z_pred_data;
  float *h = ekf->h_data;
  const float phi = x_minus[0];
  const float theta = x_minus[1];
  const float g = ekf->gravity;
  const float sin_phi = sinf(phi);
  const float cos_phi = cosf(phi);
  const float sin_theta = sinf(theta);
  const float cos_theta = cosf(theta);
  z_pred[0] = -g * sin_theta;
  z_pred[1] = g * sin_phi * cos_theta;
  z_pred[2] = g * cos_phi * cos_theta;
  memset(h, 0, kEkfImuMeasSize * kEkfImuStateSize * sizeof(float));
  h[0 * kEkfImuStateSize + 1] = -g * cos_theta;
  h[1 * kEkfImuStateSize + 0] = g * cos_phi * cos_theta;
  h[1 * kEkfImuStateSize + 1] = -g * sin_phi * sin_theta;
  h[2 * kEkfImuStateSize + 0] = -g * sin_phi * cos_theta;
  h[2 * kEkfImuStateSize + 1] = -g * cos_phi * sin_theta;
}
/**
 * @brief 初始化IMU EKF
 * @param ekf EKF对象指针
 * @param dt 采样时间（s）
 * @param gravity 重力加速度（m/s²）
 * @return 0表示成功，-1表示失败
 */
int8_t ImuEkfInit(ImuEkfObject *ekf, float dt, float gravity)
{
  uint8_t i;
  if ((ekf == NULL) || !isfinite(dt) || (dt <= 0.0f) ||
      (isfinite(gravity) && gravity <= 0.0f) || !isfinite(gravity))
  {
    return -1;
  }
  memset(ekf, 0, sizeof(*ekf));
  ekf->dt = dt;
  ekf->gravity = (gravity > 0.0f) ? gravity : 9.81f;
  AlgMatrixInit(&ekf->x, kEkfImuStateSize, 1U, ekf->x_data);
  AlgMatrixInit(&ekf->x_minus, kEkfImuStateSize, 1U, ekf->x_minus_data);
  AlgMatrixInit(&ekf->p, kEkfImuStateSize, kEkfImuStateSize, ekf->p_data);
  AlgMatrixInit(&ekf->p_minus, kEkfImuStateSize, kEkfImuStateSize,
                ekf->p_minus_data);
  AlgMatrixInit(&ekf->f, kEkfImuStateSize, kEkfImuStateSize, ekf->f_data);
  AlgMatrixInit(&ekf->f_t, kEkfImuStateSize, kEkfImuStateSize, ekf->f_t_data);
  AlgMatrixInit(&ekf->h, kEkfImuMeasSize, kEkfImuStateSize, ekf->h_data);
  AlgMatrixInit(&ekf->h_t, kEkfImuStateSize, kEkfImuMeasSize, ekf->h_t_data);
  AlgMatrixInit(&ekf->q, kEkfImuStateSize, kEkfImuStateSize, ekf->q_data);
  AlgMatrixInit(&ekf->r, kEkfImuMeasSize, kEkfImuMeasSize, ekf->r_data);
  AlgMatrixInit(&ekf->k, kEkfImuStateSize, kEkfImuMeasSize, ekf->k_data);
  AlgMatrixInit(&ekf->s, kEkfImuMeasSize, kEkfImuMeasSize, ekf->s_data);
  AlgMatrixInit(&ekf->i, kEkfImuStateSize, kEkfImuStateSize, ekf->i_data);
  AlgMatrixInit(&ekf->z, kEkfImuMeasSize, 1U, ekf->z_data);
  AlgMatrixInit(&ekf->z_pred, kEkfImuMeasSize, 1U, ekf->z_pred_data);
  AlgMatrixInit(&ekf->y, kEkfImuMeasSize, 1U, ekf->y_data);
  AlgMatrixInit(&ekf->temp_xx_1, kEkfImuStateSize, kEkfImuStateSize,
                ekf->temp_xx_1_data);
  AlgMatrixInit(&ekf->temp_xx_2, kEkfImuStateSize, kEkfImuStateSize,
                ekf->temp_xx_2_data);
  AlgMatrixInit(&ekf->temp_xz, kEkfImuStateSize, kEkfImuMeasSize,
                ekf->temp_xz_data);
  AlgMatrixInit(&ekf->temp_zx, kEkfImuMeasSize, kEkfImuStateSize,
                ekf->temp_zx_data);
  AlgMatrixInit(&ekf->temp_zz, kEkfImuMeasSize, kEkfImuMeasSize,
                ekf->temp_zz_data);
  AlgMatrixInit(&ekf->temp_x1, kEkfImuStateSize, 1U, ekf->temp_x1_data);
  EkfSetIdentity(ekf->i_data, kEkfImuStateSize);
  EkfInitCovariance(ekf->p_data);
  memset(ekf->q_data, 0, sizeof(ekf->q_data));
  memset(ekf->r_data, 0, sizeof(ekf->r_data));
  for (i = 0; i < kEkfImuStateSize; i++)
  {
    ekf->q_data[(uint32_t)i * kEkfImuStateSize + i] = (i < 3U) ? 1e-4f : 1e-6f;
  }
  for (i = 0; i < kEkfImuMeasSize; i++)
  {
    ekf->r_data[(uint32_t)i * kEkfImuMeasSize + i] = 0.5f;
  }
  memset(ekf->corrected_gyro_data, 0, sizeof(ekf->corrected_gyro_data));
  ekf->is_inited = 1U;
  return 0;
}
/**
 * @brief 重置EKF状态
 * @param ekf EKF对象指针
 */
void ImuEkfReset(ImuEkfObject *ekf)
{
  if ((ekf == NULL) || (ekf->is_inited == 0U))
  {
    return;
  }
  memset(ekf->x_data, 0, sizeof(ekf->x_data));
  memset(ekf->x_minus_data, 0, sizeof(ekf->x_minus_data));
  EkfInitCovariance(ekf->p_data);
  memset(ekf->p_minus_data, 0, sizeof(ekf->p_minus_data));
  memset(ekf->corrected_gyro_data, 0, sizeof(ekf->corrected_gyro_data));
}
/**
 * @brief 设置Q/R对角线
 * @param ekf EKF对象指针
 * @param q_diag Q对角线，传NULL则不更新
 * @param r_diag R对角线，传NULL则不更新
 */
void ImuEkfSetQr(ImuEkfObject *ekf, const float q_diag[kEkfImuStateSize],
                 const float r_diag[kEkfImuMeasSize])
{
  uint8_t i;
  if ((ekf == NULL) || (ekf->is_inited == 0U))
  {
    return;
  }
  if (q_diag != NULL)
  {
    memset(ekf->q_data, 0, sizeof(ekf->q_data));
    for (i = 0; i < kEkfImuStateSize; i++)
    {
      ekf->q_data[(uint32_t)i * kEkfImuStateSize + i] = q_diag[i];
    }
  }
  if (r_diag != NULL)
  {
    memset(ekf->r_data, 0, sizeof(ekf->r_data));
    for (i = 0; i < kEkfImuMeasSize; i++)
    {
      ekf->r_data[(uint32_t)i * kEkfImuMeasSize + i] = r_diag[i];
    }
  }
}

/**
 * @brief 设置EKF初始欧拉角
 * @param ekf EKF对象指针
 * @param roll 横滚角（rad）
 * @param pitch 俯仰角（rad）
 * @param yaw 偏航角（rad）
 */
void ImuEkfSetEuler(ImuEkfObject *ekf, float roll, float pitch, float yaw)
{
  if ((ekf == NULL) || (ekf->is_inited == 0U))
  {
    return;
  }

  ekf->x_data[0] = MathWrapPi(roll);
  ekf->x_data[1] = MathWrapPi(pitch);
  ekf->x_data[2] = MathWrapPi(yaw);
  ekf->x_minus_data[0] = ekf->x_data[0];
  ekf->x_minus_data[1] = ekf->x_data[1];
  ekf->x_minus_data[2] = ekf->x_data[2];
}
static bool EkfInvertSym3(const float s[9], float inv[9])
{
  float c00 = s[4] * s[8] - s[5] * s[7];
  float c01 = s[5] * s[6] - s[3] * s[8];
  float c02 = s[3] * s[7] - s[4] * s[6];
  float det = s[0] * c00 + s[1] * c01 + s[2] * c02;
  if (!isfinite(det) || fabsf(det) <= 1.0e-18f)
  {
    return false;
  }
  float inv_det = 1.0f / det;
  inv[0] = c00 * inv_det;
  inv[1] = c01 * inv_det;
  inv[2] = c02 * inv_det;
  inv[3] = inv[1];
  inv[4] = (s[0] * s[8] - s[2] * s[6]) * inv_det;
  inv[5] = (s[2] * s[3] - s[0] * s[5]) * inv_det;
  inv[6] = inv[2];
  inv[7] = inv[5];
  inv[8] = (s[0] * s[4] - s[1] * s[3]) * inv_det;
  for (uint8_t i = 0U; i < 9U; ++i)
  {
    if (!isfinite(inv[i]))
    {
      return false;
    }
  }
  return true;
}

/**
 * @brief 执行EKF（利用 F=[F_aa, F_ab; 0, I]、H=[H_2col, 0] 与对角 Q/R 分块稀疏更新）
 * @param ekf EKF对象指针
 * @param gyro 陀螺仪角速度输入（rad/s）
 * @param accel 加速度输入（m/s²）
 * @return kAlgMatrixOk表示成功，其他值表示失败
 */
AlgMatrixStatus ImuEkfStep(ImuEkfObject *ekf,
                           const float gyro[kEkfImuInputSize],
                           const float accel[kEkfImuMeasSize])
{
  if ((ekf == NULL) || (gyro == NULL) || (accel == NULL) ||
      (ekf->is_inited == 0U))
  {
    return kAlgMatrixArgError;
  }
  for (uint8_t i = 0U; i < kEkfImuInputSize; i++)
  {
    if (!isfinite(gyro[i]) || !isfinite(accel[i]))
    {
      return kAlgMatrixArgError;
    }
  }

  EkfPredictModelAndJacobian(ekf, gyro);

  // 分块稀疏预测：P^- = F P F^T + Q，利用 F_ba = 0, F_bb = I_3
  const float *f = ekf->f_data;
  const float *p = ekf->p_data;
  float *pm = ekf->p_minus_data;
  float *tmp = ekf->temp_xx_1_data;
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float ab = 0.0f;
      float aa = 0.0f;
      for (uint8_t k = 0U; k < 3U; ++k)
      {
        float f_aa = f[r * 6U + k];
        float f_ab = f[r * 6U + (k + 3U)];
        ab += f_aa * p[k * 6U + (c + 3U)] + f_ab * p[(k + 3U) * 6U + (c + 3U)];
        aa += f_aa * p[k * 6U + c] + f_ab * p[(k + 3U) * 6U + c];
      }
      pm[r * 6U + (c + 3U)] = ab;
      pm[(c + 3U) * 6U + r] = ab;
      tmp[r * 3U + c] = aa;
    }
  }
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float sum = 0.0f;
      for (uint8_t k = 0U; k < 3U; ++k)
      {
        sum += tmp[r * 3U + k] * f[c * 6U + k] +
               pm[r * 6U + (k + 3U)] * f[c * 6U + (k + 3U)];
      }
      if (r == c)
      {
        sum += ekf->q_data[r * 6U + r];
      }
      pm[r * 6U + c] = sum;
      float bb = p[(r + 3U) * 6U + (c + 3U)];
      if (r == c)
      {
        bb += ekf->q_data[(r + 3U) * 6U + (r + 3U)];
      }
      pm[(r + 3U) * 6U + (c + 3U)] = bb;
    }
  }

  // 强机动/碰撞自适应门控：模长偏离重力过多时抑制加计拉偏与零偏污染
  float accel_norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] +
                           accel[2] * accel[2]);
  float norm_err = fabsf(accel_norm - ekf->gravity);
  if (norm_err > 0.5f * ekf->gravity)
  {
    memcpy(ekf->x_data, ekf->x_minus_data, sizeof(ekf->x_data));
    memcpy(ekf->p_data, ekf->p_minus_data, sizeof(ekf->p_data));
    EkfNormalizeCovariance(ekf->p_data);
    ekf->corrected_gyro_data[0] = gyro[0] - ekf->x_data[3];
    ekf->corrected_gyro_data[1] = gyro[1] - ekf->x_data[4];
    ekf->corrected_gyro_data[2] = gyro[2] - ekf->x_data[5];
    return kAlgMatrixOk;
  }
  float norm_ratio = norm_err / (0.15f * ekf->gravity);
  float r_scale = 1.0f + 10.0f * norm_ratio * norm_ratio;

  EkfMeasurementModelAndJacobian(ekf);
  const float *h = ekf->h_data;
  // H 仅前 2 列非零（roll, pitch）
  float h00 = h[0 * 6U + 0U], h01 = h[0 * 6U + 1U];
  float h10 = h[1 * 6U + 0U], h11 = h[1 * 6U + 1U];
  float h20 = h[2 * 6U + 0U], h21 = h[2 * 6U + 1U];

  float *hp = ekf->temp_zx_data;
  for (uint8_t c = 0U; c < 6U; ++c)
  {
    float p0c = pm[0 * 6U + c];
    float p1c = pm[1 * 6U + c];
    hp[0 * 6U + c] = h00 * p0c + h01 * p1c;
    hp[1 * 6U + c] = h10 * p0c + h11 * p1c;
    hp[2 * 6U + c] = h20 * p0c + h21 * p1c;
  }

  float *s = ekf->s_data;
  s[0] = hp[0 * 6U + 0U] * h00 + hp[0 * 6U + 1U] * h01 + r_scale * ekf->r_data[0];
  s[1] = hp[0 * 6U + 0U] * h10 + hp[0 * 6U + 1U] * h11;
  s[2] = hp[0 * 6U + 0U] * h20 + hp[0 * 6U + 1U] * h21;
  s[3] = s[1];
  s[4] = hp[1 * 6U + 0U] * h10 + hp[1 * 6U + 1U] * h11 + r_scale * ekf->r_data[4];
  s[5] = hp[1 * 6U + 0U] * h20 + hp[1 * 6U + 1U] * h21;
  s[6] = s[2];
  s[7] = s[5];
  s[8] = hp[2 * 6U + 0U] * h20 + hp[2 * 6U + 1U] * h21 + r_scale * ekf->r_data[8];

  float *s_inv = ekf->temp_zz_data;
  if (!EkfInvertSym3(s, s_inv))
  {
    return kAlgMatrixSingular;
  }

  float *k = ekf->k_data;
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float p_r0 = pm[r * 6U + 0U];
    float p_r1 = pm[r * 6U + 1U];
    float ph0 = p_r0 * h00 + p_r1 * h01;
    float ph1 = p_r0 * h10 + p_r1 * h11;
    float ph2 = p_r0 * h20 + p_r1 * h21;
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      k[r * 3U + c] = ph0 * s_inv[0 * 3U + c] + ph1 * s_inv[1 * 3U + c] +
                      ph2 * s_inv[2 * 3U + c];
    }
  }

  ekf->z_data[0] = accel[0];
  ekf->z_data[1] = accel[1];
  ekf->z_data[2] = accel[2];
  ekf->y_data[0] = accel[0] - ekf->z_pred_data[0];
  ekf->y_data[1] = accel[1] - ekf->z_pred_data[1];
  ekf->y_data[2] = accel[2] - ekf->z_pred_data[2];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    ekf->x_data[r] = ekf->x_minus_data[r] + k[r * 3U + 0U] * ekf->y_data[0] +
                     k[r * 3U + 1U] * ekf->y_data[1] +
                     k[r * 3U + 2U] * ekf->y_data[2];
  }
  ekf->x_data[0] = MathWrapPi(ekf->x_data[0]);
  ekf->x_data[1] = MathWrapPi(ekf->x_data[1]);
  ekf->x_data[2] = MathWrapPi(ekf->x_data[2]);

  // 稀疏 Joseph 形式协方差更新：M = P^- - K (H P^-), P = M - (M H^T) K^T + K (r_scale R) K^T
  float *m = ekf->temp_xx_1_data;
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      m[r * 6U + c] = pm[r * 6U + c] - (k[r * 3U + 0U] * hp[0 * 6U + c] +
                                        k[r * 3U + 1U] * hp[1 * 6U + c] +
                                        k[r * 3U + 2U] * hp[2 * 6U + c]);
    }
  }
  float r0 = r_scale * ekf->r_data[0];
  float r1 = r_scale * ekf->r_data[4];
  float r2 = r_scale * ekf->r_data[8];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float m_r0 = m[r * 6U + 0U];
    float m_r1 = m[r * 6U + 1U];
    float mh0 = m_r0 * h00 + m_r1 * h01;
    float mh1 = m_r0 * h10 + m_r1 * h11;
    float mh2 = m_r0 * h20 + m_r1 * h21;
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      float mht_kt = mh0 * k[c * 3U + 0U] + mh1 * k[c * 3U + 1U] +
                     mh2 * k[c * 3U + 2U];
      float krkt = k[r * 3U + 0U] * r0 * k[c * 3U + 0U] +
                   k[r * 3U + 1U] * r1 * k[c * 3U + 1U] +
                   k[r * 3U + 2U] * r2 * k[c * 3U + 2U];
      ekf->p_data[r * 6U + c] = m[r * 6U + c] - mht_kt + krkt;
    }
  }
  EkfNormalizeCovariance(ekf->p_data);
  ekf->corrected_gyro_data[0] = gyro[0] - ekf->x_data[3];
  ekf->corrected_gyro_data[1] = gyro[1] - ekf->x_data[4];
  ekf->corrected_gyro_data[2] = gyro[2] - ekf->x_data[5];
  return kAlgMatrixOk;
}

/**
 * @brief 静止零速修正（ZUPT）：直接观测陀螺三轴零偏（使水平静止时 Yaw 零偏 b_z 可观）
 */
AlgMatrixStatus ImuEkfUpdateZupt(ImuEkfObject *ekf,
                                 const float gyro[kEkfImuInputSize],
                                 float r_zupt)
{
  if ((ekf == NULL) || (gyro == NULL) || (ekf->is_inited == 0U) ||
      !isfinite(r_zupt) || (r_zupt <= 0.0f))
  {
    return kAlgMatrixArgError;
  }
  for (uint8_t i = 0U; i < kEkfImuInputSize; ++i)
  {
    if (!isfinite(gyro[i]))
    {
      return kAlgMatrixArgError;
    }
  }

  float *p = ekf->p_data;
  float *s = ekf->s_data;
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      s[r * 3U + c] = p[(r + 3U) * 6U + (c + 3U)] + ((r == c) ? r_zupt : 0.0f);
    }
  }
  float *s_inv = ekf->temp_zz_data;
  if (!EkfInvertSym3(s, s_inv))
  {
    return kAlgMatrixSingular;
  }

  float *k = ekf->k_data;
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float p0 = p[r * 6U + 3U];
    float p1 = p[r * 6U + 4U];
    float p2 = p[r * 6U + 5U];
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      k[r * 3U + c] = p0 * s_inv[0 * 3U + c] + p1 * s_inv[1 * 3U + c] +
                      p2 * s_inv[2 * 3U + c];
    }
  }

  float y[3] = {
      gyro[0] - ekf->x_data[3],
      gyro[1] - ekf->x_data[4],
      gyro[2] - ekf->x_data[5],
  };
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    ekf->x_data[r] += k[r * 3U + 0U] * y[0] + k[r * 3U + 1U] * y[1] +
                      k[r * 3U + 2U] * y[2];
  }
  ekf->x_data[0] = MathWrapPi(ekf->x_data[0]);
  ekf->x_data[1] = MathWrapPi(ekf->x_data[1]);
  ekf->x_data[2] = MathWrapPi(ekf->x_data[2]);

  float *m = ekf->temp_xx_1_data;
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      m[r * 6U + c] = p[r * 6U + c] - (k[r * 3U + 0U] * p[3 * 6U + c] +
                                       k[r * 3U + 1U] * p[4 * 6U + c] +
                                       k[r * 3U + 2U] * p[5 * 6U + c]);
    }
  }
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float m0 = m[r * 6U + 3U];
    float m1 = m[r * 6U + 4U];
    float m2 = m[r * 6U + 5U];
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      float mht_kt =
          m0 * k[c * 3U + 0U] + m1 * k[c * 3U + 1U] + m2 * k[c * 3U + 2U];
      float krkt = r_zupt * (k[r * 3U + 0U] * k[c * 3U + 0U] +
                             k[r * 3U + 1U] * k[c * 3U + 1U] +
                             k[r * 3U + 2U] * k[c * 3U + 2U]);
      p[r * 6U + c] = m[r * 6U + c] - mht_kt + krkt;
    }
  }
  EkfNormalizeCovariance(p);
  ekf->corrected_gyro_data[0] = gyro[0] - ekf->x_data[3];
  ekf->corrected_gyro_data[1] = gyro[1] - ekf->x_data[4];
  ekf->corrected_gyro_data[2] = gyro[2] - ekf->x_data[5];
  return kAlgMatrixOk;
}
/**
 * @brief 获取欧拉角估计
 * @param ekf EKF对象指针
 * @param roll 横滚角输出
 * @param pitch 俯仰角输出
 * @param yaw 偏航角输出
 */
void ImuEkfGetEuler(const ImuEkfObject *ekf, float *roll, float *pitch,
                    float *yaw)
{
  if ((ekf == NULL) || (ekf->is_inited == 0U))
  {
    return;
  }
  if (roll != NULL)
  {
    *roll = ekf->x_data[0];
  }
  if (pitch != NULL)
  {
    *pitch = ekf->x_data[1];
  }
  if (yaw != NULL)
  {
    *yaw = ekf->x_data[2];
  }
}
/**
 * @brief 获取陀螺零偏估计
 * @param ekf EKF对象指针
 * @param bias 陀螺仪零偏输出（rad/s）
 */
void ImuEkfGetGyroBias(const ImuEkfObject *ekf, float bias[kEkfImuInputSize])
{
  if ((ekf == NULL) || (bias == NULL) || (ekf->is_inited == 0U))
  {
    return;
  }
  bias[0] = ekf->x_data[3];
  bias[1] = ekf->x_data[4];
  bias[2] = ekf->x_data[5];
}
/**
 * @brief 获取状态估计
 * @param ekf EKF对象指针
 * @param euler 欧拉角输出
 * @param euler_rate 欧拉角速度输出
 */
void ImuEkfGetState(const ImuEkfObject *ekf, Euler *euler,
                    EulerRate *euler_rate)
{
  if ((ekf == NULL) || (ekf->is_inited == 0U))
  {
    return;
  }
  if (euler != NULL)
  {
    euler->roll = ekf->x_data[0];
    euler->pitch = ekf->x_data[1];
    euler->yaw = ekf->x_data[2];
  }
  if (euler_rate != NULL)
  {
    const float phi = ekf->x_data[0];
    const float theta = ekf->x_data[1];
    const float p = ekf->corrected_gyro_data[0];
    const float q = ekf->corrected_gyro_data[1];
    const float r = ekf->corrected_gyro_data[2];
    const float sin_phi = sinf(phi);
    const float cos_phi = cosf(phi);
    const float cos_theta = EkfSafeCos(theta);
    const float tan_theta = sinf(theta) / cos_theta;
    const float sec_theta = 1.0f / cos_theta;
    euler_rate->roll_rate =
        p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
    euler_rate->pitch_rate = q * cos_phi - r * sin_phi;
    euler_rate->yaw_rate = q * sin_phi * sec_theta + r * cos_phi * sec_theta;
  }
}
