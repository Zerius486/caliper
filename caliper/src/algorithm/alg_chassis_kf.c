#include "alg_chassis_kf.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static const float kMinCov = 1.0e-7f;
static const float kMaxCov = 1.0e3f;

static bool ChassisKfConfigValid(const ChassisSpeedKfConfig *cfg)
{
  return cfg != NULL && isfinite(cfg->q_vel) && cfg->q_vel >= 0.0f && isfinite(cfg->q_acc) &&
         cfg->q_acc >= 0.0f && isfinite(cfg->q_bias) && cfg->q_bias >= 0.0f &&
         isfinite(cfg->r_vel) && (cfg->r_vel > 0.0f) && isfinite(cfg->r_acc) && (cfg->r_acc > 0.0f);
}

static void ClampSym3(ChassisSpeedKf1D *kf)
{
  kf->p00 = (isfinite(kf->p00) && kf->p00 > kMinCov) ? fminf(kf->p00, kMaxCov) : kMinCov;
  kf->p11 = (isfinite(kf->p11) && kf->p11 > kMinCov) ? fminf(kf->p11, kMaxCov) : kMinCov;
  kf->p22 = (isfinite(kf->p22) && kf->p22 > kMinCov) ? fminf(kf->p22, kMaxCov) : kMinCov;
  if (!isfinite(kf->p01))
  {
    kf->p01 = 0.0f;
  }
  if (!isfinite(kf->p02))
  {
    kf->p02 = 0.0f;
  }
  if (!isfinite(kf->p12))
  {
    kf->p12 = 0.0f;
  }
}

static void ScalarUpdate1D(ChassisSpeedKf1D *kf, float h0, float h1, float h2, float z, float r)
{
  float ph0 = kf->p00 * h0 + kf->p01 * h1 + kf->p02 * h2;
  float ph1 = kf->p01 * h0 + kf->p11 * h1 + kf->p12 * h2;
  float ph2 = kf->p02 * h0 + kf->p12 * h1 + kf->p22 * h2;

  float s = h0 * ph0 + h1 * ph1 + h2 * ph2 + r;
  if (!isfinite(s) || !(s > 1.0e-9f))
  {
    return;
  }
  float inv_s = 1.0f / s;
  float k0 = ph0 * inv_s;
  float k1 = ph1 * inv_s;
  float k2 = ph2 * inv_s;

  float innov = z - (h0 * kf->v + h1 * kf->a + h2 * kf->bias);
  kf->v += k0 * innov;
  kf->a += k1 * innov;
  kf->bias += k2 * innov;

  kf->p00 -= k0 * ph0;
  kf->p01 -= k0 * ph1;
  kf->p02 -= k0 * ph2;
  kf->p11 -= k1 * ph1;
  kf->p12 -= k1 * ph2;
  kf->p22 -= k2 * ph2;
  ClampSym3(kf);
}

static void SymmetrizeAndClamp6(float p[36])
{
  for (uint8_t r = 0U; r < 6U; ++r)
  {
    float d = p[r * 6U + r];
    if (!isfinite(d) || d < kMinCov)
    {
      d = kMinCov;
    }
    else if (d > kMaxCov)
    {
      d = kMaxCov;
    }
    p[r * 6U + r] = d;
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

// 对对称 6x6 协方差矩阵原地施加正交 Givens 相似变换 G * P * G^T（零局部 6x6 栈矩阵）
// 其中 G 在 (i, j) 平面施加 R(-theta) = [[c, s], [-s, c]]
static void GivensRotateSym6(float p[36], uint8_t i, uint8_t j, float c, float s)
{
  for (uint8_t k = 0U; k < 6U; ++k)
  {
    float pi = p[i * 6U + k];
    float pj = p[j * 6U + k];
    p[i * 6U + k] = c * pi + s * pj;
    p[j * 6U + k] = -s * pi + c * pj;
  }
  for (uint8_t k = 0U; k < 6U; ++k)
  {
    float pi = p[k * 6U + i];
    float pj = p[k * 6U + j];
    p[k * 6U + i] = c * pi + s * pj;
    p[k * 6U + j] = -s * pi + c * pj;
  }
}

// 6 态单元素或双元素标量观测更新（z = x[i0] 或 z = x[i0] + x[i1]，零矩阵求逆）
static void ScalarUpdate6D(ChassisSpeedKf2D *kf, uint8_t i0, int8_t i1, float z, float r)
{
  float ph[6];
  if (i1 < 0)
  {
    for (uint8_t k = 0U; k < 6U; ++k)
    {
      ph[k] = kf->p[k * 6U + i0];
    }
  }
  else
  {
    uint8_t j = (uint8_t)i1;
    for (uint8_t k = 0U; k < 6U; ++k)
    {
      ph[k] = kf->p[k * 6U + i0] + kf->p[k * 6U + j];
    }
  }

  float s = ((i1 < 0) ? ph[i0] : (ph[i0] + ph[(uint8_t)i1])) + r;
  if (!isfinite(s) || !(s > 1.0e-9f))
  {
    return;
  }
  float inv_s = 1.0f / s;
  float k_gain[6];
  for (uint8_t k = 0U; k < 6U; ++k)
  {
    k_gain[k] = ph[k] * inv_s;
  }

  float h_x = (i1 < 0) ? kf->x[i0] : (kf->x[i0] + kf->x[(uint8_t)i1]);
  float innov = z - h_x;
  for (uint8_t k = 0U; k < 6U; ++k)
  {
    kf->x[k] += k_gain[k] * innov;
  }

  for (uint8_t row = 0U; row < 6U; ++row)
  {
    float kr = k_gain[row];
    for (uint8_t col = row; col < 6U; ++col)
    {
      float v = kf->p[row * 6U + col] - kr * ph[col];
      kf->p[row * 6U + col] = v;
      kf->p[col * 6U + row] = v;
    }
  }
}

void ChassisSpeedKfConfigInit(ChassisSpeedKfConfig *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  cfg->q_vel = 1.0e-3f;
  cfg->q_acc = 1.0e-1f;
  cfg->q_bias = 1.0e-5f;
  cfg->r_vel = 5.0e-3f;
  cfg->r_acc = 2.0e-1f;
  cfg->slip_r_scale = 50.0f;
}

bool ChassisSpeedKf1DInit(ChassisSpeedKf1D *kf, const ChassisSpeedKfConfig *cfg)
{
  if (kf == NULL || !ChassisKfConfigValid(cfg))
  {
    return false;
  }
  memset(kf, 0, sizeof(*kf));
  kf->cfg = *cfg;
  kf->cfg.slip_r_scale =
      (isfinite(cfg->slip_r_scale) && cfg->slip_r_scale >= 1.0f) ? cfg->slip_r_scale : 50.0f;
  ChassisSpeedKf1DReset(kf, 0.0f);
  kf->initialized = true;
  return true;
}

void ChassisSpeedKf1DReset(ChassisSpeedKf1D *kf, float init_v)
{
  if (kf == NULL)
  {
    return;
  }
  kf->v = isfinite(init_v) ? init_v : 0.0f;
  kf->a = 0.0f;
  kf->bias = 0.0f;
  kf->p00 = 1.0f;
  kf->p01 = 0.0f;
  kf->p02 = 0.0f;
  kf->p11 = 1.0f;
  kf->p12 = 0.0f;
  kf->p22 = 0.1f;
}

bool ChassisSpeedKf1DUpdate(ChassisSpeedKf1D *kf, float wheel_v, float imu_accel, bool wheel_slip,
                            float dt)
{
  if (kf == NULL || !kf->initialized || !isfinite(wheel_v) || !isfinite(imu_accel) ||
      !isfinite(dt) || !(dt > 0.0f))
  {
    return false;
  }

  kf->v += kf->a * dt;
  float p00 = kf->p00 + dt * (2.0f * kf->p01 + dt * kf->p11) + kf->cfg.q_vel * dt;
  float p01 = kf->p01 + dt * kf->p11;
  float p02 = kf->p02 + dt * kf->p12;
  float p11 = kf->p11 + kf->cfg.q_acc * dt;
  float p12 = kf->p12;
  float p22 = kf->p22 + kf->cfg.q_bias * dt;
  kf->p00 = p00;
  kf->p01 = p01;
  kf->p02 = p02;
  kf->p11 = p11;
  kf->p12 = p12;
  kf->p22 = p22;

  float r_v = wheel_slip ? (kf->cfg.r_vel * kf->cfg.slip_r_scale) : kf->cfg.r_vel;
  ScalarUpdate1D(kf, 1.0f, 0.0f, 0.0f, wheel_v, r_v);
  ScalarUpdate1D(kf, 0.0f, 1.0f, 1.0f, imu_accel, kf->cfg.r_acc);
  return true;
}

bool ChassisSpeedKf2DInit(ChassisSpeedKf2D *kf, const ChassisSpeedKfConfig *cfg)
{
  if (kf == NULL || !ChassisKfConfigValid(cfg))
  {
    return false;
  }
  memset(kf, 0, sizeof(*kf));
  kf->cfg = *cfg;
  kf->cfg.slip_r_scale =
      (isfinite(cfg->slip_r_scale) && cfg->slip_r_scale >= 1.0f) ? cfg->slip_r_scale : 50.0f;
  ChassisSpeedKf2DReset(kf, 0.0f, 0.0f, 0.0f, 0.0f);
  kf->initialized = true;
  return true;
}

void ChassisSpeedKf2DReset(ChassisSpeedKf2D *kf, float vx, float vy, float world_px, float world_py)
{
  if (kf == NULL)
  {
    return;
  }
  memset(kf->x, 0, sizeof(kf->x));
  memset(kf->p, 0, sizeof(kf->p));
  kf->x[0] = isfinite(vx) ? vx : 0.0f;
  kf->x[3] = isfinite(vy) ? vy : 0.0f;
  kf->p[0 * 6 + 0] = 1.0f;
  kf->p[1 * 6 + 1] = 1.0f;
  kf->p[2 * 6 + 2] = 0.1f;
  kf->p[3 * 6 + 3] = 1.0f;
  kf->p[4 * 6 + 4] = 1.0f;
  kf->p[5 * 6 + 5] = 0.1f;

  kf->vx = kf->x[0];
  kf->vy = kf->x[3];
  kf->ax = 0.0f;
  kf->ay = 0.0f;
  kf->bx = 0.0f;
  kf->by = 0.0f;
  kf->world_px = isfinite(world_px) ? world_px : 0.0f;
  kf->world_py = isfinite(world_py) ? world_py : 0.0f;
  kf->prev_world_vx = 0.0f;
  kf->prev_world_vy = 0.0f;
  kf->has_prev_world_vel = false;
}

bool ChassisSpeedKf2DUpdate(ChassisSpeedKf2D *kf, float wheel_vx, float wheel_vy, float imu_ax,
                            float imu_ay, float omega_z, float yaw_rad, bool wheel_slip, float dt)
{
  if (kf == NULL || !kf->initialized || !isfinite(wheel_vx) || !isfinite(wheel_vy) ||
      !isfinite(imu_ax) || !isfinite(imu_ay) || !isfinite(omega_z) || !isfinite(yaw_rad) ||
      !isfinite(dt) || !(dt > 0.0f))
  {
    return false;
  }

  // 1. 精确 6 态联合预测：先线性积分 v += a*dt，再将体坐标 (v, a) 旋转 R(-omega_z*dt)
  //    传感器零偏 (bx, by) 固联于车体不参与旋转，彻底隔绝小陀螺科里奥利向零偏泄漏
  float vx_lin = kf->x[0] + kf->x[1] * dt;
  float vy_lin = kf->x[3] + kf->x[4] * dt;
  float ax_lin = kf->x[1];
  float ay_lin = kf->x[4];

  float theta = omega_z * dt;
  float c = cosf(theta);
  float s = sinf(theta);

  kf->x[0] = c * vx_lin + s * vy_lin;
  kf->x[3] = -s * vx_lin + c * vy_lin;
  kf->x[1] = c * ax_lin + s * ay_lin;
  kf->x[4] = -s * ax_lin + c * ay_lin;

  // 2. 协方差预测：Step A 施加 F_lin（零栈矩阵）
  for (uint8_t k = 0U; k < 6U; ++k)
  {
    kf->p[0U * 6U + k] += dt * kf->p[1U * 6U + k];
    kf->p[3U * 6U + k] += dt * kf->p[4U * 6U + k];
  }
  for (uint8_t k = 0U; k < 6U; ++k)
  {
    kf->p[k * 6U + 0U] += dt * kf->p[k * 6U + 1U];
    kf->p[k * 6U + 3U] += dt * kf->p[k * 6U + 4U];
  }

  // Step B 施加正交 Givens 相似变换 R(-omega_z*dt)（保对称正定）
  if (fabsf(theta) > 1.0e-7f)
  {
    GivensRotateSym6(kf->p, 0U, 3U, c, s);
    GivensRotateSym6(kf->p, 1U, 4U, c, s);
  }

  kf->p[0 * 6 + 0] += kf->cfg.q_vel * dt;
  kf->p[1 * 6 + 1] += kf->cfg.q_acc * dt;
  kf->p[2 * 6 + 2] += kf->cfg.q_bias * dt;
  kf->p[3 * 6 + 3] += kf->cfg.q_vel * dt;
  kf->p[4 * 6 + 4] += kf->cfg.q_acc * dt;
  kf->p[5 * 6 + 5] += kf->cfg.q_bias * dt;

  // 3. 顺序标量观测更新（z_vx = vx, z_vy = vy, z_ax = ax + bx, z_ay = ay + by）
  float r_v = wheel_slip ? (kf->cfg.r_vel * kf->cfg.slip_r_scale) : kf->cfg.r_vel;
  ScalarUpdate6D(kf, 0U, -1, wheel_vx, r_v);
  ScalarUpdate6D(kf, 3U, -1, wheel_vy, r_v);
  ScalarUpdate6D(kf, 1U, 2, imu_ax, kf->cfg.r_acc);
  ScalarUpdate6D(kf, 4U, 5, imu_ay, kf->cfg.r_acc);
  SymmetrizeAndClamp6(kf->p);

  kf->vx = kf->x[0];
  kf->ax = kf->x[1];
  kf->bx = kf->x[2];
  kf->vy = kf->x[3];
  kf->ay = kf->x[4];
  kf->by = kf->x[5];

  // 4. 世界系位移梯形积分，抑制高速旋转转向航迹漂移
  float cy = cosf(yaw_rad);
  float sy = sinf(yaw_rad);
  float world_vx = cy * kf->vx - sy * kf->vy;
  float world_vy = sy * kf->vx + cy * kf->vy;
  if (kf->has_prev_world_vel)
  {
    kf->world_px += 0.5f * (kf->prev_world_vx + world_vx) * dt;
    kf->world_py += 0.5f * (kf->prev_world_vy + world_vy) * dt;
  }
  else
  {
    kf->world_px += world_vx * dt;
    kf->world_py += world_vy * dt;
    kf->has_prev_world_vel = true;
  }
  kf->prev_world_vx = world_vx;
  kf->prev_world_vy = world_vy;
  return true;
}
