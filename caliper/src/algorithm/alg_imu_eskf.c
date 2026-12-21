#include "alg_imu_eskf.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

static float EskfSafeCos(float x)
{
  float c = cosf(x);
  if (c >= 0.0f && c < 1.0e-4f)
  {
    return 1.0e-4f;
  }
  if (c < 0.0f && c > -1.0e-4f)
  {
    return -1.0e-4f;
  }
  return c;
}

static void EskfInitCovariance(float p[36])
{
  memset(p, 0, 36U * sizeof(float));
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    p[i * 6U + i] = (i < 3U) ? 0.1f : 1.0e-3f;
  }
}

static void EskfNormalizeCovariance(float p[36])
{
  float scale[6];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    uint8_t d = (uint8_t)(r * 6U + r);
    if (!isfinite(p[d]) || p[d] < 1.0e-9f)
    {
      p[d] = 1.0e-9f;
    }
    for (uint8_t c = (uint8_t)(r + 1U); c < 6U; ++c)
    {
      float sym = 0.5f * (p[r * 6U + c] + p[c * 6U + r]);
      p[r * 6U + c] = sym;
      p[c * 6U + r] = sym;
    }
    scale[r] = (p[d] > 1.0e3f) ? sqrtf(1.0e3f / p[d]) : 1.0f;
  }
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      p[r * 6U + c] *= scale[r] * scale[c];
    }
  }
}

static Quaternion EskfExpQuat(const float dtheta[3])
{
  float angle2 =
      dtheta[0] * dtheta[0] + dtheta[1] * dtheta[1] + dtheta[2] * dtheta[2];
  Quaternion dq;
  if (angle2 < 1.0e-8f)
  {
    dq.w = 1.0f;
    dq.x = 0.5f * dtheta[0];
    dq.y = 0.5f * dtheta[1];
    dq.z = 0.5f * dtheta[2];
  }
  else
  {
    float angle = sqrtf(angle2);
    float half = 0.5f * angle;
    float s = sinf(half) / angle;
    dq.w = cosf(half);
    dq.x = dtheta[0] * s;
    dq.y = dtheta[1] * s;
    dq.z = dtheta[2] * s;
  }
  return QuaternionNormalize(dq);
}

static void EskfExpRotation(const float v[3], float r[9])
{
  float angle2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
  float a;
  float b;
  if (angle2 < 1.0e-8f)
  {
    a = 1.0f - angle2 / 6.0f;
    b = 0.5f - angle2 / 24.0f;
  }
  else
  {
    float angle = sqrtf(angle2);
    a = sinf(angle) / angle;
    b = (1.0f - cosf(angle)) / angle2;
  }
  float x = v[0], y = v[1], z = v[2];
  float xx = x * x, yy = y * y, zz = z * z;
  float xy = x * y, xz = x * z, yz = y * z;

  r[0] = 1.0f - b * (yy + zz);
  r[1] = b * xy - a * z;
  r[2] = b * xz + a * y;
  r[3] = b * xy + a * z;
  r[4] = 1.0f - b * (xx + zz);
  r[5] = b * yz - a * x;
  r[6] = b * xz - a * y;
  r[7] = b * yz + a * x;
  r[8] = 1.0f - b * (xx + yy);
}

static bool EskfInvertSym3(const float s[9], float inv[9])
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

static void EskfPredictCovariance(ImuEskfObject *eskf, const float f_aa[9])
{
  const float dt = eskf->dt;
  float *p = eskf->p;
  float p_aa[9], p_ab[9], p_bb[9];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      p_aa[r * 3U + c] = p[r * 6U + c];
      p_ab[r * 3U + c] = p[r * 6U + (c + 3U)];
      p_bb[r * 3U + c] = p[(r + 3U) * 6U + (c + 3U)];
    }
  }

  // P_ab^- = F_aa * P_ab - dt * P_bb
  float new_ab[9];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float sum = f_aa[r * 3U + 0U] * p_ab[0U * 3U + c] +
                  f_aa[r * 3U + 1U] * p_ab[1U * 3U + c] +
                  f_aa[r * 3U + 2U] * p_ab[2U * 3U + c];
      new_ab[r * 3U + c] = sum - dt * p_bb[r * 3U + c];
    }
  }

  // A = F_aa * P_aa - dt * P_ab^T
  float a[9];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float sum = f_aa[r * 3U + 0U] * p_aa[0U * 3U + c] +
                  f_aa[r * 3U + 1U] * p_aa[1U * 3U + c] +
                  f_aa[r * 3U + 2U] * p_aa[2U * 3U + c];
      a[r * 3U + c] = sum - dt * p_ab[c * 3U + r];
    }
  }

  // P_aa^- = A * F_aa^T - dt * (P_ab^-)^T + Q_aa
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float sum = a[r * 3U + 0U] * f_aa[c * 3U + 0U] +
                  a[r * 3U + 1U] * f_aa[c * 3U + 1U] +
                  a[r * 3U + 2U] * f_aa[c * 3U + 2U];
      float val = sum - dt * new_ab[c * 3U + r];
      if (r == c)
      {
        val += eskf->q_diag[r];
      }
      p[r * 6U + c] = val;
    }
  }

  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float v = new_ab[r * 3U + c];
      p[r * 6U + (c + 3U)] = v;
      p[(c + 3U) * 6U + r] = v;
      float bb = p_bb[r * 3U + c];
      if (r == c)
      {
        bb += eskf->q_diag[r + 3U];
      }
      p[(r + 3U) * 6U + (c + 3U)] = bb;
    }
  }
}

/**
 * @brief 初始化无奇点 6 态四元数 ESKF
 */
int8_t ImuEskfInit(ImuEskfObject *eskf, float dt, float gravity)
{
  if (eskf == NULL || !isfinite(dt) || dt <= 0.0f || !isfinite(gravity) ||
      gravity <= 0.0f)
  {
    return -1;
  }
  memset(eskf, 0, sizeof(*eskf));
  eskf->dt = dt;
  eskf->gravity = gravity;
  eskf->q = (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  EskfInitCovariance(eskf->p);
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    eskf->q_diag[i] = (i < 3U) ? 1.0e-4f : 1.0e-6f;
  }
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    eskf->r_diag[i] = 0.5f;
  }
  eskf->is_inited = 1U;
  return 0;
}

/**
 * @brief 重置 ESKF 名义姿态、零偏与协方差（保留 Q/R、dt 与重力参数）
 */
void ImuEskfReset(ImuEskfObject *eskf)
{
  if (eskf == NULL || eskf->is_inited == 0U)
  {
    return;
  }
  eskf->q = (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  memset(eskf->gyro_bias, 0, sizeof(eskf->gyro_bias));
  memset(eskf->corrected_gyro, 0, sizeof(eskf->corrected_gyro));
  EskfInitCovariance(eskf->p);
}

/**
 * @brief 设置 ESKF 过程/观测噪声对角阵参数
 */
void ImuEskfSetQr(ImuEskfObject *eskf, const float q_diag[kEskfImuStateSize],
                  const float r_diag[kEskfImuMeasSize])
{
  if (eskf == NULL || eskf->is_inited == 0U)
  {
    return;
  }
  if (q_diag != NULL)
  {
    for (uint8_t i = 0U; i < 6U; ++i)
    {
      if (isfinite(q_diag[i]) && q_diag[i] >= 0.0f)
      {
        eskf->q_diag[i] = q_diag[i];
      }
    }
  }
  if (r_diag != NULL)
  {
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      if (isfinite(r_diag[i]) && r_diag[i] > 0.0f)
      {
        eskf->r_diag[i] = r_diag[i];
      }
    }
  }
}

/**
 * @brief 直接设置名义四元数初值
 */
void ImuEskfSetQuaternion(ImuEskfObject *eskf, Quaternion q)
{
  if (eskf == NULL || eskf->is_inited == 0U || !isfinite(q.w) ||
      !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z))
  {
    return;
  }
  float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  if (n2 > 1.0e-12f)
  {
    eskf->q = QuaternionNormalize(q);
  }
}

/**
 * @brief 按 ZYX 欧拉角设置名义姿态初值（内部转换为无奇点四元数）
 */
void ImuEskfSetEuler(ImuEskfObject *eskf, float roll, float pitch, float yaw)
{
  if (eskf == NULL || eskf->is_inited == 0U || !isfinite(roll) ||
      !isfinite(pitch) || !isfinite(yaw))
  {
    return;
  }
  Euler e = {.roll = roll, .pitch = pitch, .yaw = yaw};
  eskf->q = QuaternionNormalize(EulerToQuaternion(e));
}

/**
 * @brief 执行一步无奇点四元数 ESKF 预测与加计观测更新（分块稀疏矩阵）
 */
AlgMatrixStatus ImuEskfStep(ImuEskfObject *eskf,
                            const float gyro[kEskfImuInputSize],
                            const float accel[kEskfImuMeasSize])
{
  if (eskf == NULL || gyro == NULL || accel == NULL || eskf->is_inited == 0U)
  {
    return kAlgMatrixArgError;
  }
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    if (!isfinite(gyro[i]) || !isfinite(accel[i]))
    {
      return kAlgMatrixArgError;
    }
  }

  float omega[3] = {
      gyro[0] - eskf->gyro_bias[0],
      gyro[1] - eskf->gyro_bias[1],
      gyro[2] - eskf->gyro_bias[2],
  };
  float dtheta[3] = {omega[0] * eskf->dt, omega[1] * eskf->dt,
                     omega[2] * eskf->dt};
  float neg_dtheta[3] = {-dtheta[0], -dtheta[1], -dtheta[2]};

  eskf->q = QuaternionNormalize(QuaternionMultiply(eskf->q, EskfExpQuat(dtheta)));

  float f_aa[9];
  EskfExpRotation(neg_dtheta, f_aa);
  EskfPredictCovariance(eskf, f_aa);

  // 强机动/碰撞自适应门控
  float accel_norm =
      sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  float norm_err = fabsf(accel_norm - eskf->gravity);
  if (norm_err > 0.5f * eskf->gravity)
  {
    EskfNormalizeCovariance(eskf->p);
    eskf->corrected_gyro[0] = omega[0];
    eskf->corrected_gyro[1] = omega[1];
    eskf->corrected_gyro[2] = omega[2];
    return kAlgMatrixOk;
  }

  float norm_ratio = norm_err / (0.15f * eskf->gravity);
  float r_scale = 1.0f + 10.0f * norm_ratio * norm_ratio;

  // 预测机体系重力矢量 g_b = R(q)^T * [0, 0, g]^T
  const float qw = eskf->q.w;
  const float qx = eskf->q.x;
  const float qy = eskf->q.y;
  const float qz = eskf->q.z;
  const float g = eskf->gravity;
  float gb[3] = {
      2.0f * g * (qx * qz - qw * qy),
      2.0f * g * (qy * qz + qw * qx),
      g * (1.0f - 2.0f * (qx * qx + qy * qy)),
  };

  // H = [[gb]_x, 0_{3x3}]
  float h_aa[9] = {
      0.0f,  -gb[2], gb[1],
      gb[2], 0.0f,   -gb[0],
      -gb[1], gb[0], 0.0f,
  };

  float *p = eskf->p;
  // hp (3x6) = H_aa * P[0:3, 0:6]
  float hp[18];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      hp[r * 6U + c] = h_aa[r * 3U + 0U] * p[0U * 6U + c] +
                       h_aa[r * 3U + 1U] * p[1U * 6U + c] +
                       h_aa[r * 3U + 2U] * p[2U * 6U + c];
    }
  }

  // S (3x3) = hp[0:3, 0:3] * H_aa^T + r_scale * R
  float s[9];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float v = hp[r * 6U + 0U] * h_aa[c * 3U + 0U] +
                hp[r * 6U + 1U] * h_aa[c * 3U + 1U] +
                hp[r * 6U + 2U] * h_aa[c * 3U + 2U];
      if (r == c)
      {
        v += r_scale * eskf->r_diag[r];
      }
      s[r * 3U + c] = v;
    }
  }

  float s_inv[9];
  if (!EskfInvertSym3(s, s_inv))
  {
    return kAlgMatrixSingular;
  }

  // p_ht (6x3) = P[0:6, 0:3] * H_aa^T ; K (6x3) = p_ht * S^{-1}
  float k[18];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float ph0 = p[r * 6U + 0U] * h_aa[0] + p[r * 6U + 1U] * h_aa[1] +
                p[r * 6U + 2U] * h_aa[2];
    float ph1 = p[r * 6U + 0U] * h_aa[3] + p[r * 6U + 1U] * h_aa[4] +
                p[r * 6U + 2U] * h_aa[5];
    float ph2 = p[r * 6U + 0U] * h_aa[6] + p[r * 6U + 1U] * h_aa[7] +
                p[r * 6U + 2U] * h_aa[8];
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      k[r * 3U + c] = ph0 * s_inv[0U * 3U + c] + ph1 * s_inv[1U * 3U + c] +
                      ph2 * s_inv[2U * 3U + c];
    }
  }

  float y[3] = {accel[0] - gb[0], accel[1] - gb[1], accel[2] - gb[2]};
  float dx[6];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    dx[r] = k[r * 3U + 0U] * y[0] + k[r * 3U + 1U] * y[1] +
            k[r * 3U + 2U] * y[2];
  }

  // 误差状态注入名义四元数与陀螺零偏
  eskf->q = QuaternionNormalize(QuaternionMultiply(eskf->q, EskfExpQuat(dx)));
  eskf->gyro_bias[0] += dx[3];
  eskf->gyro_bias[1] += dx[4];
  eskf->gyro_bias[2] += dx[5];

  // 稀疏 Joseph 更新：M = P^- - K * (H P^-)，P = M - (M H^T) K^T + K (r_scale R) K^T
  float m[36];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      m[r * 6U + c] = p[r * 6U + c] - (k[r * 3U + 0U] * hp[0U * 6U + c] +
                                       k[r * 3U + 1U] * hp[1U * 6U + c] +
                                       k[r * 3U + 2U] * hp[2U * 6U + c]);
    }
  }
  float r_eff[3] = {r_scale * eskf->r_diag[0], r_scale * eskf->r_diag[1],
                    r_scale * eskf->r_diag[2]};
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float mh0 = m[r * 6U + 0U] * h_aa[0] + m[r * 6U + 1U] * h_aa[1] +
                m[r * 6U + 2U] * h_aa[2];
    float mh1 = m[r * 6U + 0U] * h_aa[3] + m[r * 6U + 1U] * h_aa[4] +
                m[r * 6U + 2U] * h_aa[5];
    float mh2 = m[r * 6U + 0U] * h_aa[6] + m[r * 6U + 1U] * h_aa[7] +
                m[r * 6U + 2U] * h_aa[8];
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      float mht_kt = mh0 * k[c * 3U + 0U] + mh1 * k[c * 3U + 1U] +
                     mh2 * k[c * 3U + 2U];
      float krkt = k[r * 3U + 0U] * r_eff[0] * k[c * 3U + 0U] +
                   k[r * 3U + 1U] * r_eff[1] * k[c * 3U + 1U] +
                   k[r * 3U + 2U] * r_eff[2] * k[c * 3U + 2U];
      p[r * 6U + c] = m[r * 6U + c] - mht_kt + krkt;
    }
  }
  EskfNormalizeCovariance(p);

  eskf->corrected_gyro[0] = gyro[0] - eskf->gyro_bias[0];
  eskf->corrected_gyro[1] = gyro[1] - eskf->gyro_bias[1];
  eskf->corrected_gyro[2] = gyro[2] - eskf->gyro_bias[2];
  return kAlgMatrixOk;
}

/**
 * @brief 静止零速修正（ZUPT）：直接观测陀螺三轴零偏（尤其可观 Yaw 零偏 b_z）
 * @param eskf ESKF 对象指针
 * @param gyro 静止期间实测角速度（rad/s）
 * @param r_zupt 零速观测方差（(rad/s)^2，必须 > 0）
 */
AlgMatrixStatus ImuEskfUpdateZupt(ImuEskfObject *eskf,
                                  const float gyro[kEskfImuInputSize],
                                  float r_zupt)
{
  if (eskf == NULL || gyro == NULL || eskf->is_inited == 0U ||
      !isfinite(r_zupt) || r_zupt <= 0.0f)
  {
    return kAlgMatrixArgError;
  }
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    if (!isfinite(gyro[i]))
    {
      return kAlgMatrixArgError;
    }
  }

  float *p = eskf->p;
  float s[9];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      s[r * 3U + c] = p[(r + 3U) * 6U + (c + 3U)] + ((r == c) ? r_zupt : 0.0f);
    }
  }
  float s_inv[9];
  if (!EskfInvertSym3(s, s_inv))
  {
    return kAlgMatrixSingular;
  }

  // H = [0_{3x3}, I_3] => K = P[:, 3:6] * S^{-1}
  float k[18];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float p0 = p[r * 6U + 3U];
    float p1 = p[r * 6U + 4U];
    float p2 = p[r * 6U + 5U];
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      k[r * 3U + c] = p0 * s_inv[0U * 3U + c] + p1 * s_inv[1U * 3U + c] +
                      p2 * s_inv[2U * 3U + c];
    }
  }

  float y[3] = {
      gyro[0] - eskf->gyro_bias[0],
      gyro[1] - eskf->gyro_bias[1],
      gyro[2] - eskf->gyro_bias[2],
  };
  float dx[6];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    dx[r] = k[r * 3U + 0U] * y[0] + k[r * 3U + 1U] * y[1] +
            k[r * 3U + 2U] * y[2];
  }

  eskf->q = QuaternionNormalize(QuaternionMultiply(eskf->q, EskfExpQuat(dx)));
  eskf->gyro_bias[0] += dx[3];
  eskf->gyro_bias[1] += dx[4];
  eskf->gyro_bias[2] += dx[5];

  // 稀疏 Joseph 更新：M = P - K * P[3:6, :], P = M - M[:, 3:6] * K^T + r_zupt * K K^T
  float m[36];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      m[r * 6U + c] = p[r * 6U + c] - (k[r * 3U + 0U] * p[3U * 6U + c] +
                                       k[r * 3U + 1U] * p[4U * 6U + c] +
                                       k[r * 3U + 2U] * p[5U * 6U + c]);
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
  EskfNormalizeCovariance(p);

  eskf->corrected_gyro[0] = gyro[0] - eskf->gyro_bias[0];
  eskf->corrected_gyro[1] = gyro[1] - eskf->gyro_bias[1];
  eskf->corrected_gyro[2] = gyro[2] - eskf->gyro_bias[2];
  return kAlgMatrixOk;
}

Quaternion ImuEskfGetQuaternion(const ImuEskfObject *eskf)
{
  if (eskf == NULL || eskf->is_inited == 0U)
  {
    return (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  }
  return eskf->q;
}

void ImuEskfGetEuler(const ImuEskfObject *eskf, float *roll, float *pitch,
                     float *yaw)
{
  if (eskf == NULL || eskf->is_inited == 0U)
  {
    return;
  }
  Euler e = QuaternionToEuler(eskf->q);
  if (roll != NULL)
  {
    *roll = e.roll;
  }
  if (pitch != NULL)
  {
    *pitch = e.pitch;
  }
  if (yaw != NULL)
  {
    *yaw = e.yaw;
  }
}

void ImuEskfGetGyroBias(const ImuEskfObject *eskf,
                        float bias[kEskfImuInputSize])
{
  if (eskf == NULL || bias == NULL || eskf->is_inited == 0U)
  {
    return;
  }
  bias[0] = eskf->gyro_bias[0];
  bias[1] = eskf->gyro_bias[1];
  bias[2] = eskf->gyro_bias[2];
}

void ImuEskfGetBodyGyro(const ImuEskfObject *eskf,
                        float body_gyro[kEskfImuInputSize])
{
  if (eskf == NULL || body_gyro == NULL || eskf->is_inited == 0U)
  {
    return;
  }
  body_gyro[0] = eskf->corrected_gyro[0];
  body_gyro[1] = eskf->corrected_gyro[1];
  body_gyro[2] = eskf->corrected_gyro[2];
}

void ImuEskfGetState(const ImuEskfObject *eskf, Euler *euler,
                     EulerRate *euler_rate)
{
  if (eskf == NULL || eskf->is_inited == 0U)
  {
    return;
  }
  Euler e = QuaternionToEuler(eskf->q);
  if (euler != NULL)
  {
    *euler = e;
  }
  if (euler_rate != NULL)
  {
    const float p = eskf->corrected_gyro[0];
    const float q = eskf->corrected_gyro[1];
    const float r = eskf->corrected_gyro[2];
    const float sin_phi = sinf(e.roll);
    const float cos_phi = cosf(e.roll);
    const float cos_theta = EskfSafeCos(e.pitch);
    const float tan_theta = sinf(e.pitch) / cos_theta;
    const float sec_theta = 1.0f / cos_theta;
    euler_rate->roll_rate =
        p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
    euler_rate->pitch_rate = q * cos_phi - r * sin_phi;
    euler_rate->yaw_rate = q * sin_phi * sec_theta + r * cos_phi * sec_theta;
  }
}
