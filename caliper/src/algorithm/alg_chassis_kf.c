#include "alg_chassis_kf.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const float kMinCov = 1.0e-7f;
static const float kMaxCov = 1.0e3f;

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

// 标量观测顺序更新（H = [h0, h1, h2], 噪声方差 r），采用对称 Joseph 形式保正定且仅需标量除法
static void ScalarUpdate(ChassisSpeedKf1D *kf, float h0, float h1, float h2, float z, float r)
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

  // Joseph 标量简化：P^+ = P - K*(PH^T)^T - (PH^T)*K^T + s*K*K^T = P - (1/s)*(PH^T)(PH^T)^T
  // （对标量观测，P - K*PH^T 与 Joseph 形式解析恒等，且对称半正定！）
  kf->p00 -= k0 * ph0;
  kf->p01 -= k0 * ph1;
  kf->p02 -= k0 * ph2;
  kf->p11 -= k1 * ph1;
  kf->p12 -= k1 * ph2;
  kf->p22 -= k2 * ph2;
  ClampSym3(kf);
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
  if (kf == NULL || cfg == NULL)
  {
    return false;
  }
  if (!isfinite(cfg->q_vel) || cfg->q_vel < 0.0f || !isfinite(cfg->q_acc) || cfg->q_acc < 0.0f ||
      !isfinite(cfg->q_bias) || cfg->q_bias < 0.0f || !isfinite(cfg->r_vel) ||
      !(cfg->r_vel > 0.0f) || !isfinite(cfg->r_acc) || !(cfg->r_acc > 0.0f))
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

  // 1. 预测：v^- = v + a*dt，a^- = a，b^- = b；F = [1, dt, 0; 0, 1, 0; 0, 0, 1]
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

  // 2. 顺序标量观测更新（等价于联合 2x2 更新，零矩阵求逆）
  // 观测 1：z_v = v（打滑时抬高方差）
  float r_v = wheel_slip ? (kf->cfg.r_vel * kf->cfg.slip_r_scale) : kf->cfg.r_vel;
  ScalarUpdate(kf, 1.0f, 0.0f, 0.0f, wheel_v, r_v);

  // 观测 2：z_a = a + bias
  ScalarUpdate(kf, 0.0f, 1.0f, 1.0f, imu_accel, kf->cfg.r_acc);
  return true;
}

bool ChassisSpeedKf2DInit(ChassisSpeedKf2D *kf, const ChassisSpeedKfConfig *cfg)
{
  if (kf == NULL || cfg == NULL)
  {
    return false;
  }
  memset(kf, 0, sizeof(*kf));
  if (!ChassisSpeedKf1DInit(&kf->kf_x, cfg) || !ChassisSpeedKf1DInit(&kf->kf_y, cfg))
  {
    return false;
  }
  kf->initialized = true;
  return true;
}

void ChassisSpeedKf2DReset(ChassisSpeedKf2D *kf, float vx, float vy, float world_px, float world_py)
{
  if (kf == NULL)
  {
    return;
  }
  ChassisSpeedKf1DReset(&kf->kf_x, vx);
  ChassisSpeedKf1DReset(&kf->kf_y, vy);
  kf->vx = kf->kf_x.v;
  kf->vy = kf->kf_y.v;
  kf->ax = 0.0f;
  kf->ay = 0.0f;
  kf->world_px = isfinite(world_px) ? world_px : 0.0f;
  kf->world_py = isfinite(world_py) ? world_py : 0.0f;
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

  // 显式扣除旋转车体系向心/科里奥利项：dvx/dt = a_imu_x + omega_z * vy，dvy/dt = a_imu_y - omega_z * vx
  float corr_ax = imu_ax + omega_z * kf->vy;
  float corr_ay = imu_ay - omega_z * kf->vx;

  if (!ChassisSpeedKf1DUpdate(&kf->kf_x, wheel_vx, corr_ax, wheel_slip, dt) ||
      !ChassisSpeedKf1DUpdate(&kf->kf_y, wheel_vy, corr_ay, wheel_slip, dt))
  {
    return false;
  }

  kf->vx = kf->kf_x.v;
  kf->vy = kf->kf_y.v;
  kf->ax = kf->kf_x.a;
  kf->ay = kf->kf_y.a;

  // 旋转至世界坐标系再积分位移（修复旧版在旋转车体系直接积分 px/py 的物理错误）
  float cy = cosf(yaw_rad);
  float sy = sinf(yaw_rad);
  float world_vx = cy * kf->vx - sy * kf->vy;
  float world_vy = sy * kf->vx + cy * kf->vy;
  kf->world_px += world_vx * dt;
  kf->world_py += world_vy * dt;
  return true;
}
