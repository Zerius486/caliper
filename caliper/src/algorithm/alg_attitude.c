#include "alg_attitude.h"

#include <math.h>
#include <stddef.h>

#include "alg_conversion.h"

static const float kQuatNormEps = 1.0e-6f;
static const float kSo3SmallAngle = 1.0e-4f;

Quaternion QuaternionIdentity(void)
{
  Quaternion q = {1.0f, 0.0f, 0.0f, 0.0f};
  return q;
}

Quaternion QuaternionNormalize(Quaternion q)
{
  if (!isfinite(q.w) || !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z))
  {
    return QuaternionIdentity();
  }
  float norm_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  if (!(norm_sq > (kQuatNormEps * kQuatNormEps)))
  {
    return QuaternionIdentity();
  }
  float inv_norm = 1.0f / sqrtf(norm_sq);
  Quaternion out = {q.w * inv_norm, q.x * inv_norm, q.y * inv_norm, q.z * inv_norm};
  return out;
}

Quaternion QuaternionConjugate(Quaternion q)
{
  Quaternion out = {q.w, -q.x, -q.y, -q.z};
  return out;
}

Quaternion QuaternionMultiply(Quaternion a, Quaternion b)
{
  Quaternion out = {
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
  return out;
}

void QuaternionToRotMat(Quaternion q, float rot_out[9])
{
  if (rot_out == NULL)
  {
    return;
  }
  q = QuaternionNormalize(q);
  float xx = q.x * q.x;
  float yy = q.y * q.y;
  float zz = q.z * q.z;
  float xy = q.x * q.y;
  float xz = q.x * q.z;
  float yz = q.y * q.z;
  float wx = q.w * q.x;
  float wy = q.w * q.y;
  float wz = q.w * q.z;

  rot_out[0] = 1.0f - 2.0f * (yy + zz);
  rot_out[1] = 2.0f * (xy - wz);
  rot_out[2] = 2.0f * (xz + wy);
  rot_out[3] = 2.0f * (xy + wz);
  rot_out[4] = 1.0f - 2.0f * (xx + zz);
  rot_out[5] = 2.0f * (yz - wx);
  rot_out[6] = 2.0f * (xz - wy);
  rot_out[7] = 2.0f * (yz + wx);
  rot_out[8] = 1.0f - 2.0f * (xx + yy);
}

void QuaternionRotateVec(Quaternion q, const float v_in[3], float v_out[3])
{
  if (v_in == NULL || v_out == NULL)
  {
    return;
  }
  float r[9];
  QuaternionToRotMat(q, r);
  float x = v_in[0];
  float y = v_in[1];
  float z = v_in[2];
  v_out[0] = r[0] * x + r[1] * y + r[2] * z;
  v_out[1] = r[3] * x + r[4] * y + r[5] * z;
  v_out[2] = r[6] * x + r[7] * y + r[8] * z;
}

Euler QuaternionToEuler(Quaternion q)
{
  Euler euler = {0.0f, 0.0f, 0.0f};
  q = QuaternionNormalize(q);

  float sin_p = 2.0f * (q.w * q.y - q.z * q.x);
  if (sin_p >= 0.999999f)
  {
    // 北极万向锁：约定 roll = 0，将全部航向归入 yaw 避免 0/0 噪声
    euler.pitch = ALG_HALF_PI_F;
    euler.roll = 0.0f;
    euler.yaw = 2.0f * atan2f(q.x, q.w);
    return euler;
  }
  if (sin_p <= -0.999999f)
  {
    euler.pitch = -ALG_HALF_PI_F;
    euler.roll = 0.0f;
    euler.yaw = -2.0f * atan2f(q.x, q.w);
    return euler;
  }

  euler.pitch = asinf(sin_p);
  float sin_r_cos_p = 2.0f * (q.w * q.x + q.y * q.z);
  float cos_r_cos_p = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
  euler.roll = atan2f(sin_r_cos_p, cos_r_cos_p);

  float sin_y_cos_p = 2.0f * (q.w * q.z + q.x * q.y);
  float cos_y_cos_p = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
  euler.yaw = atan2f(sin_y_cos_p, cos_y_cos_p);
  return euler;
}

Quaternion EulerToQuaternion(Euler euler)
{
  if (!isfinite(euler.roll) || !isfinite(euler.pitch) || !isfinite(euler.yaw))
  {
    return QuaternionIdentity();
  }
  float hr = 0.5f * euler.roll;
  float hp = 0.5f * euler.pitch;
  float hy = 0.5f * euler.yaw;

  float cr = cosf(hr);
  float sr = sinf(hr);
  float cp = cosf(hp);
  float sp = sinf(hp);
  float cy = cosf(hy);
  float sy = sinf(hy);

  Quaternion q = {
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
  };
  return QuaternionNormalize(q);
}

Quaternion So3Exp(const float dtheta[3])
{
  if (dtheta == NULL || !isfinite(dtheta[0]) || !isfinite(dtheta[1]) || !isfinite(dtheta[2]))
  {
    return QuaternionIdentity();
  }
  float theta_sq = dtheta[0] * dtheta[0] + dtheta[1] * dtheta[1] + dtheta[2] * dtheta[2];
  if (theta_sq < (kSo3SmallAngle * kSo3SmallAngle))
  {
    float half = 0.5f - theta_sq * (1.0f / 48.0f);
    float w = 1.0f - theta_sq * 0.125f;
    Quaternion q = {w, dtheta[0] * half, dtheta[1] * half, dtheta[2] * half};
    return QuaternionNormalize(q);
  }
  float theta = sqrtf(theta_sq);
  float half_theta = 0.5f * theta;
  float s = sinf(half_theta) / theta;
  Quaternion q = {cosf(half_theta), dtheta[0] * s, dtheta[1] * s, dtheta[2] * s};
  return QuaternionNormalize(q);
}

void So3ExpMat3(const float dtheta[3], float rot_out[9])
{
  if (rot_out == NULL)
  {
    return;
  }
  if (dtheta == NULL || !isfinite(dtheta[0]) || !isfinite(dtheta[1]) || !isfinite(dtheta[2]))
  {
    rot_out[0] = 1.0f;
    rot_out[1] = 0.0f;
    rot_out[2] = 0.0f;
    rot_out[3] = 0.0f;
    rot_out[4] = 1.0f;
    rot_out[5] = 0.0f;
    rot_out[6] = 0.0f;
    rot_out[7] = 0.0f;
    rot_out[8] = 1.0f;
    return;
  }

  float wx = dtheta[0];
  float wy = dtheta[1];
  float wz = dtheta[2];
  float theta_sq = wx * wx + wy * wy + wz * wz;

  float a;
  float b;
  if (theta_sq < (kSo3SmallAngle * kSo3SmallAngle))
  {
    a = 1.0f - theta_sq * (1.0f / 6.0f);
    b = 0.5f - theta_sq * (1.0f / 24.0f);
  }
  else
  {
    float theta = sqrtf(theta_sq);
    a = sinf(theta) / theta;
    b = (1.0f - cosf(theta)) / theta_sq;
  }

  float wx2 = wx * wx;
  float wy2 = wy * wy;
  float wz2 = wz * wz;
  float wxy = wx * wy;
  float wxz = wx * wz;
  float wyz = wy * wz;

  rot_out[0] = 1.0f - b * (wy2 + wz2);
  rot_out[1] = -a * wz + b * wxy;
  rot_out[2] = a * wy + b * wxz;
  rot_out[3] = a * wz + b * wxy;
  rot_out[4] = 1.0f - b * (wx2 + wz2);
  rot_out[5] = -a * wx + b * wyz;
  rot_out[6] = -a * wy + b * wxz;
  rot_out[7] = a * wx + b * wyz;
  rot_out[8] = 1.0f - b * (wx2 + wy2);
}

EulerRate BodyGyroToEulerRate(Euler euler, const float gyro_body[3])
{
  EulerRate rate = {0.0f, 0.0f, 0.0f};
  if (gyro_body == NULL || !isfinite(euler.roll) || !isfinite(euler.pitch) ||
      !isfinite(gyro_body[0]) || !isfinite(gyro_body[1]) || !isfinite(gyro_body[2]))
  {
    return rate;
  }

  float sr = sinf(euler.roll);
  float cr = cosf(euler.roll);
  float sp = sinf(euler.pitch);
  float cp = cosf(euler.pitch);

  // 接近 ±90° 时保护分母，避免 1/cos(pitch) 发散
  if (fabsf(cp) < 1.0e-3f)
  {
    cp = (cp >= 0.0f) ? 1.0e-3f : -1.0e-3f;
  }
  float inv_cp = 1.0f / cp;
  float tan_p = sp * inv_cp;

  float gx = gyro_body[0];
  float gy = gyro_body[1];
  float gz = gyro_body[2];

  rate.roll_rate = gx + (gy * sr + gz * cr) * tan_p;
  rate.pitch_rate = gy * cr - gz * sr;
  rate.yaw_rate = (gy * sr + gz * cr) * inv_cp;
  return rate;
}
