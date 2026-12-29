#include "alg_imu_eskf.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define ALG_ESKF_NOINLINE __attribute__((noinline))
#else
#define ALG_ESKF_NOINLINE
#endif

static const float kDefaultQDiag[6] = {1.0e-5f, 1.0e-5f, 1.0e-5f, 1.0e-8f, 1.0e-8f, 1.0e-8f};
static const float kDefaultRDiag[3] = {0.25f, 0.25f, 0.25f};
static const float kInitPTheta = 1.0e-2f;
static const float kInitPBias = 1.0e-4f;
static const float kMinCovDiag = 1.0e-9f;
static const float kMaxCovDiag = 1.0e2f;
static const float kDefaultAccelGate = 1.5f;

static bool Vec3Finite(const float v[3])
{
  return v != NULL && isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static void EskfSymmetrizeAndClampP(float p[36])
{
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float diag = p[r * 6U + r];
    if (!isfinite(diag) || diag < kMinCovDiag)
    {
      diag = kMinCovDiag;
    }
    else if (diag > kMaxCovDiag)
    {
      diag = kMaxCovDiag;
    }
    p[r * 6U + r] = diag;

    for (uint8_t c = (uint8_t)(r + 1U); c < 6U; ++c)
    {
      float v = 0.5f * (p[r * 6U + c] + p[c * 6U + r]);
      if (!isfinite(v))
      {
        v = 0.0f;
      }
      p[r * 6U + c] = v;
      p[c * 6U + r] = v;
    }
  }
}

static void EskfGravityInBody(Quaternion q, float g, float out[3])
{
  // R(q)^T * [0, 0, g]^T（机体系静止时比力读数为 +g_b）
  out[0] = 2.0f * (q.x * q.z - q.w * q.y) * g;
  out[1] = 2.0f * (q.y * q.z + q.w * q.x) * g;
  out[2] = (1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * g;
}

// 稀疏分块预测 P^- = F * P * F^T + (dt/dt_nom)*Q，其中 F = [F_aa, -dt*I; 0, I]
static ALG_ESKF_NOINLINE void EskfPredictCovariance(ImuEskfObject *eskf, Quaternion dq, float dt,
                                                    float q_scale)
{
  // 直接由已归一化的增量四元数 dq 导出 F_aa = R(dq)^T，免除重复 sqrtf/sinf/cosf
  float xx = dq.x * dq.x;
  float yy = dq.y * dq.y;
  float zz = dq.z * dq.z;
  float xy = dq.x * dq.y;
  float xz = dq.x * dq.z;
  float yz = dq.y * dq.z;
  float wx = dq.w * dq.x;
  float wy = dq.w * dq.y;
  float wz = dq.w * dq.z;

  float f_aa[9] = {
      1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz),        2.0f * (xz - wy),
      2.0f * (xy - wz),        1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx),
      2.0f * (xz + wy),        2.0f * (yz - wx),        1.0f - 2.0f * (xx + yy),
  };

  float *p = eskf->p;
  float new_ab[9];
  float a_blk[9];

  // 1. P_ab^- = F_aa * P_ab - dt * P_bb
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float sum = f_aa[r * 3U + 0U] * p[0U * 6U + (c + 3U)] +
                  f_aa[r * 3U + 1U] * p[1U * 6U + (c + 3U)] +
                  f_aa[r * 3U + 2U] * p[2U * 6U + (c + 3U)];
      new_ab[r * 3U + c] = sum - dt * p[(r + 3U) * 6U + (c + 3U)];
    }
  }

  // 2. A = F_aa * P_aa - dt * P_ab^T
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float sum = f_aa[r * 3U + 0U] * p[0U * 6U + c] + f_aa[r * 3U + 1U] * p[1U * 6U + c] +
                  f_aa[r * 3U + 2U] * p[2U * 6U + c];
      a_blk[r * 3U + c] = sum - dt * p[c * 6U + (r + 3U)];
    }
  }

  // 3. P_aa^- = A * F_aa^T - dt * P_ab^- + q_scale * Q_aa（仅算上三角，天然对称）
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = r; c < 3U; ++c)
    {
      float sum = a_blk[r * 3U + 0U] * f_aa[c * 3U + 0U] + a_blk[r * 3U + 1U] * f_aa[c * 3U + 1U] +
                  a_blk[r * 3U + 2U] * f_aa[c * 3U + 2U];
      float val = sum - dt * new_ab[r * 3U + c];
      if (r == c)
      {
        val += eskf->q_diag[r] * q_scale;
      }
      p[r * 6U + c] = val;
      p[c * 6U + r] = val;
    }
  }

  // 4. 写回 P_ab^-、P_ba^- 及 P_bb^- = P_bb + q_scale * Q_bb
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float v = new_ab[r * 3U + c];
      p[r * 6U + (c + 3U)] = v;
      p[(c + 3U) * 6U + r] = v;
    }
    p[(r + 3U) * 6U + (r + 3U)] += eskf->q_diag[r + 3U] * q_scale;
  }
}

bool ImuEskfInit(ImuEskfObject *eskf, float dt, float gravity, const float q_diag[6],
                 const float r_diag[3])
{
  if (eskf == NULL || !isfinite(dt) || !(dt > 0.0f) || !isfinite(gravity) || !(gravity > 0.0f))
  {
    return false;
  }

  memset(eskf, 0, sizeof(*eskf));
  eskf->dt = dt;
  eskf->gravity = gravity;
  eskf->accel_norm_gate = kDefaultAccelGate;

  const float *q_src = (q_diag != NULL) ? q_diag : kDefaultQDiag;
  const float *r_src = (r_diag != NULL) ? r_diag : kDefaultRDiag;
  if (!ImuEskfSetQr(eskf, q_src, r_src))
  {
    return false;
  }

  ImuEskfReset(eskf);
  eskf->initialized = true;
  return true;
}

void ImuEskfReset(ImuEskfObject *eskf)
{
  if (eskf == NULL)
  {
    return;
  }
  eskf->q = QuaternionIdentity();
  memset(eskf->gyro_bias, 0, sizeof(eskf->gyro_bias));
  memset(eskf->corrected_gyro, 0, sizeof(eskf->corrected_gyro));
  memset(eskf->p, 0, sizeof(eskf->p));
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    eskf->p[i * 6U + i] = kInitPTheta;
    eskf->p[(i + 3U) * 6U + (i + 3U)] = kInitPBias;
  }
  EskfGravityInBody(eskf->q, eskf->gravity, eskf->predicted_accel);
}

bool ImuEskfSetState(ImuEskfObject *eskf, Quaternion q, const float gyro_bias[3])
{
  if (eskf == NULL)
  {
    return false;
  }
  eskf->q = QuaternionNormalize(q);
  if (gyro_bias != NULL)
  {
    if (!Vec3Finite(gyro_bias))
    {
      return false;
    }
    for (uint8_t i = 0U; i < 3U; ++i)
    {
      eskf->gyro_bias[i] = gyro_bias[i];
    }
  }
  EskfGravityInBody(eskf->q, eskf->gravity, eskf->predicted_accel);
  return true;
}

bool ImuEskfSetEuler(ImuEskfObject *eskf, Euler euler, const float gyro_bias[3])
{
  return ImuEskfSetState(eskf, EulerToQuaternion(euler), gyro_bias);
}

bool ImuEskfSetQr(ImuEskfObject *eskf, const float q_diag[6], const float r_diag[3])
{
  if (eskf == NULL || q_diag == NULL || r_diag == NULL)
  {
    return false;
  }
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    if (!isfinite(q_diag[i]) || q_diag[i] < 0.0f)
    {
      return false;
    }
  }
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    if (!isfinite(r_diag[i]) || !(r_diag[i] > 0.0f))
    {
      return false;
    }
  }
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    eskf->q_diag[i] = q_diag[i];
  }
  for (uint8_t i = 0U; i < 3U; ++i)
  {
    eskf->r_diag[i] = r_diag[i];
  }
  return true;
}

// 计算重力观测增益 K、注入误差状态并输出 r_scale（与 Predict / Joseph 平级隔离栈帧）
static ALG_ESKF_NOINLINE AlgMatrixStatus EskfGravityGainAndInject(ImuEskfObject *eskf,
                                                                  const float accel[3],
                                                                  const float gb[3],
                                                                  float k_gain[18],
                                                                  float *r_scale_out)
{
  // 自适应观测噪声：剧烈线性加速度时自动抬高 R，抑制姿态污染
  float a_norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  float norm_err = fabsf(a_norm - eskf->gravity);
  float r_scale = 1.0f;
  if (norm_err > eskf->accel_norm_gate)
  {
    float ratio = norm_err / eskf->accel_norm_gate;
    r_scale = 1.0f + ratio * ratio * 20.0f;
  }
  *r_scale_out = r_scale;

  // 利用 H_aa = [gb]_x 的反对称稀疏性（对角全 0）直接计算 PH^T (6x3)
  float gx = gb[0];
  float gy = gb[1];
  float gz = gb[2];
  const float *p = eskf->p;
  float ph_t[18];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float p0 = p[r * 6U + 0U];
    float p1 = p[r * 6U + 1U];
    float p2 = p[r * 6U + 2U];
    ph_t[r * 3U + 0U] = -gz * p1 + gy * p2;
    ph_t[r * 3U + 1U] = gz * p0 - gx * p2;
    ph_t[r * 3U + 2U] = -gy * p0 + gx * p1;
  }

  // 新息协方差 S = H * (P H^T) + R（对称，仅算上三角 6 项）
  float s_mat[9];
  s_mat[0] = -gz * ph_t[3] + gy * ph_t[6] + eskf->r_diag[0] * r_scale;
  s_mat[1] = -gz * ph_t[4] + gy * ph_t[7];
  s_mat[2] = -gz * ph_t[5] + gy * ph_t[8];
  s_mat[4] = gz * ph_t[1] - gx * ph_t[7] + eskf->r_diag[1] * r_scale;
  s_mat[5] = gz * ph_t[2] - gx * ph_t[8];
  s_mat[8] = -gy * ph_t[2] + gx * ph_t[5] + eskf->r_diag[2] * r_scale;
  s_mat[3] = s_mat[1];
  s_mat[6] = s_mat[2];
  s_mat[7] = s_mat[5];

  float s_inv[9];
  AlgMatrixStatus inv_st = AlgMatrixCholeskyInverse3x3(s_mat, s_inv);
  if (inv_st != kAlgMatrixOk)
  {
    EskfSymmetrizeAndClampP(eskf->p);
    return inv_st;
  }

  // 卡尔曼增益 K = (P H^T) * S^-1 (6x3)
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float a0 = ph_t[r * 3U + 0U];
    float a1 = ph_t[r * 3U + 1U];
    float a2 = ph_t[r * 3U + 2U];
    k_gain[r * 3U + 0U] = a0 * s_inv[0] + a1 * s_inv[3] + a2 * s_inv[6];
    k_gain[r * 3U + 1U] = a0 * s_inv[1] + a1 * s_inv[4] + a2 * s_inv[7];
    k_gain[r * 3U + 2U] = a0 * s_inv[2] + a1 * s_inv[5] + a2 * s_inv[8];
  }

  // 误差状态注入：dx = K * (z - h)
  float innov[3] = {accel[0] - gb[0], accel[1] - gb[1], accel[2] - gb[2]};
  float dx[6];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    dx[r] = k_gain[r * 3U + 0U] * innov[0] + k_gain[r * 3U + 1U] * innov[1] +
            k_gain[r * 3U + 2U] * innov[2];
  }

  eskf->q = QuaternionNormalize(QuaternionMultiply(eskf->q, So3Exp(dx)));
  eskf->gyro_bias[0] += dx[3];
  eskf->gyro_bias[1] += dx[4];
  eskf->gyro_bias[2] += dx[5];
  return kAlgMatrixOk;
}

// 对称 Joseph 协方差更新：预计算 KH 仅 6 行，再按 21 项上三角原地写回（独立栈帧）
static ALG_ESKF_NOINLINE void EskfJosephUpdateGravity(ImuEskfObject *eskf, const float k_gain[18],
                                                      const float gb[3], float r_scale)
{
  float gx = gb[0];
  float gy = gb[1];
  float gz = gb[2];
  const float *p = eskf->p;

  float kh[6][3];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float k0 = k_gain[r * 3U + 0U];
    float k1 = k_gain[r * 3U + 1U];
    float k2 = k_gain[r * 3U + 2U];
    kh[r][0] = k1 * gz - k2 * gy;
    kh[r][1] = -k0 * gz + k2 * gx;
    kh[r][2] = k0 * gy - k1 * gx;
  }

  float m_mat[36];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float kh0 = kh[r][0];
    float kh1 = kh[r][1];
    float kh2 = kh[r][2];
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      m_mat[r * 6U + c] =
          p[r * 6U + c] - (kh0 * p[0U * 6U + c] + kh1 * p[1U * 6U + c] + kh2 * p[2U * 6U + c]);
    }
  }

  float r0 = eskf->r_diag[0] * r_scale;
  float r1 = eskf->r_diag[1] * r_scale;
  float r2 = eskf->r_diag[2] * r_scale;

  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float m0 = m_mat[r * 6U + 0U];
    float m1 = m_mat[r * 6U + 1U];
    float m2 = m_mat[r * 6U + 2U];
    float kr0 = k_gain[r * 3U + 0U] * r0;
    float kr1 = k_gain[r * 3U + 1U] * r1;
    float kr2 = k_gain[r * 3U + 2U] * r2;
    for (uint8_t c = r; c < 6U; ++c)
    {
      float val = m_mat[r * 6U + c] - (m0 * kh[c][0] + m1 * kh[c][1] + m2 * kh[c][2]) +
                  kr0 * k_gain[c * 3U + 0U] + kr1 * k_gain[c * 3U + 1U] + kr2 * k_gain[c * 3U + 2U];
      eskf->p[r * 6U + c] = val;
      eskf->p[c * 6U + r] = val;
    }
  }

  EskfSymmetrizeAndClampP(eskf->p);
}

AlgMatrixStatus ImuEskfUpdate(ImuEskfObject *eskf, const float accel[3], const float gyro[3],
                              float dt)
{
  if (eskf == NULL || !eskf->initialized || !Vec3Finite(accel) || !Vec3Finite(gyro))
  {
    return kAlgMatrixNullPointer;
  }

  float step_dt = (isfinite(dt) && dt > 0.0f) ? dt : eskf->dt;
  if (!(step_dt > 0.0f))
  {
    return kAlgMatrixSizeMismatch;
  }

  // 1. 名义态四元数预测：q^- = q * exp((omega - b) * dt)
  float omega[3] = {
      gyro[0] - eskf->gyro_bias[0],
      gyro[1] - eskf->gyro_bias[1],
      gyro[2] - eskf->gyro_bias[2],
  };
  float dtheta[3] = {omega[0] * step_dt, omega[1] * step_dt, omega[2] * step_dt};

  eskf->corrected_gyro[0] = omega[0];
  eskf->corrected_gyro[1] = omega[1];
  eskf->corrected_gyro[2] = omega[2];

  Quaternion dq = So3Exp(dtheta);
  eskf->q = QuaternionNormalize(QuaternionMultiply(eskf->q, dq));

  float q_scale = step_dt / eskf->dt;
  EskfPredictCovariance(eskf, dq, step_dt, q_scale);

  // 2. 重力观测预测与平级栈帧隔离的增益/注入 + Joseph 协方差更新
  float gb[3];
  EskfGravityInBody(eskf->q, eskf->gravity, gb);
  eskf->predicted_accel[0] = gb[0];
  eskf->predicted_accel[1] = gb[1];
  eskf->predicted_accel[2] = gb[2];

  float k_gain[18];
  float r_scale = 1.0f;
  AlgMatrixStatus st = EskfGravityGainAndInject(eskf, accel, gb, k_gain, &r_scale);
  if (st != kAlgMatrixOk)
  {
    return st;
  }

  EskfJosephUpdateGravity(eskf, k_gain, gb, r_scale);
  EskfGravityInBody(eskf->q, eskf->gravity, eskf->predicted_accel);
  return kAlgMatrixOk;
}

AlgMatrixStatus ImuEskfUpdateZupt(ImuEskfObject *eskf, const float gyro[3], float zupt_r)
{
  if (eskf == NULL || !eskf->initialized || !Vec3Finite(gyro) || !isfinite(zupt_r) ||
      !(zupt_r > 0.0f))
  {
    return kAlgMatrixNullPointer;
  }

  // 静止观测 z = gyro = bias + noise，H = [0_{3x3}, I_{3x3}]
  const float *p = eskf->p;
  float s_mat[9];
  for (uint8_t r = 0U; r < 3U; ++r)
  {
    for (uint8_t c = 0U; c < 3U; ++c)
    {
      float v = p[(r + 3U) * 6U + (c + 3U)];
      if (r == c)
      {
        v += zupt_r;
      }
      s_mat[r * 3U + c] = v;
    }
  }

  float s_inv[9];
  AlgMatrixStatus inv_st = AlgMatrixCholeskyInverse3x3(s_mat, s_inv);
  if (inv_st != kAlgMatrixOk)
  {
    return inv_st;
  }

  // K = P_{:, 3..5} * S^-1
  float k_gain[18];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float p3 = p[r * 6U + 3U];
    float p4 = p[r * 6U + 4U];
    float p5 = p[r * 6U + 5U];
    k_gain[r * 3U + 0U] = p3 * s_inv[0] + p4 * s_inv[3] + p5 * s_inv[6];
    k_gain[r * 3U + 1U] = p3 * s_inv[1] + p4 * s_inv[4] + p5 * s_inv[7];
    k_gain[r * 3U + 2U] = p3 * s_inv[2] + p4 * s_inv[5] + p5 * s_inv[8];
  }

  float innov[3] = {
      gyro[0] - eskf->gyro_bias[0],
      gyro[1] - eskf->gyro_bias[1],
      gyro[2] - eskf->gyro_bias[2],
  };

  float dx[6];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    dx[r] = k_gain[r * 3U + 0U] * innov[0] + k_gain[r * 3U + 1U] * innov[1] +
            k_gain[r * 3U + 2U] * innov[2];
  }

  eskf->q = QuaternionNormalize(QuaternionMultiply(eskf->q, So3Exp(dx)));
  eskf->gyro_bias[0] += dx[3];
  eskf->gyro_bias[1] += dx[4];
  eskf->gyro_bias[2] += dx[5];

  // Joseph 更新（H = [0, I]）
  float m_mat[36];
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float k0 = k_gain[r * 3U + 0U];
    float k1 = k_gain[r * 3U + 1U];
    float k2 = k_gain[r * 3U + 2U];
    for (uint8_t c = 0U; c < 6U; ++c)
    {
      m_mat[r * 6U + c] =
          p[r * 6U + c] - (k0 * p[3U * 6U + c] + k1 * p[4U * 6U + c] + k2 * p[5U * 6U + c]);
    }
  }

  for (uint8_t r = 0U; r < 6U; ++r)
  {
    for (uint8_t c = r; c < 6U; ++c)
    {
      float kc0 = k_gain[c * 3U + 0U];
      float kc1 = k_gain[c * 3U + 1U];
      float kc2 = k_gain[c * 3U + 2U];
      float val = m_mat[r * 6U + c] -
                  (m_mat[r * 6U + 3U] * kc0 + m_mat[r * 6U + 4U] * kc1 + m_mat[r * 6U + 5U] * kc2);
      val += zupt_r *
             (k_gain[r * 3U + 0U] * kc0 + k_gain[r * 3U + 1U] * kc1 + k_gain[r * 3U + 2U] * kc2);
      eskf->p[r * 6U + c] = val;
      eskf->p[c * 6U + r] = val;
    }
  }

  EskfSymmetrizeAndClampP(eskf->p);
  return kAlgMatrixOk;
}

void ImuEskfGetState(const ImuEskfObject *eskf, Quaternion *q_out, Euler *euler_out,
                     EulerRate *rate_out, float gyro_bias_out[3])
{
  if (eskf == NULL)
  {
    return;
  }
  Euler e = QuaternionToEuler(eskf->q);
  if (q_out != NULL)
  {
    *q_out = eskf->q;
  }
  if (euler_out != NULL)
  {
    *euler_out = e;
  }
  if (rate_out != NULL)
  {
    *rate_out = BodyGyroToEulerRate(e, eskf->corrected_gyro);
  }
  if (gyro_bias_out != NULL)
  {
    gyro_bias_out[0] = eskf->gyro_bias[0];
    gyro_bias_out[1] = eskf->gyro_bias[1];
    gyro_bias_out[2] = eskf->gyro_bias[2];
  }
}
