#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_ladrc.h"
#include "app_config.h"
#include "app_task.h"
#include "dev_dji_motor.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

const AppTaskConfig g_app_task_config = {
    .manager_period_ms = 10U,
    .gimbal_period_ms = 1U,
    .chassis_period_ms = 2U,
    .shoot_period_ms = 5U,
};

static bool NearF(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

static void ResetAll(void)
{
  HostResetEnv();
  PeripheralManagerReset();
  AppTaskResetBindings();
}

static void BuildDjiRxFrame(uint16_t encoder, int16_t rpm, int16_t current_units,
                            uint8_t temp, uint8_t rx[8])
{
  rx[0] = (uint8_t)(encoder >> 8);
  rx[1] = (uint8_t)(encoder & 0xFFU);
  rx[2] = (uint8_t)((uint16_t)rpm >> 8);
  rx[3] = (uint8_t)((uint16_t)rpm & 0xFFU);
  rx[4] = (uint8_t)((uint16_t)current_units >> 8);
  rx[5] = (uint8_t)((uint16_t)current_units & 0xFFU);
  rx[6] = temp;
  rx[7] = 0U;
}

static void TestLadrcZohGainsAndGuards(void)
{
  LadrcObject ladrc;
  LadrcConfig cfg;

  /* Invalid parameter guards */
  assert(!LadrcInit(NULL, NULL));
  assert(!LadrcInit(&ladrc, NULL));
  LadrcConfigInit(&cfg, kLadrcOrder1st, 0.0f, 10.0f, 50.0f, 0.001f, 10.0f);
  assert(!LadrcInit(&ladrc, &cfg));
  LadrcConfigInit(&cfg, kLadrcOrder1st, 40.0f, -1.0f, 50.0f, 0.001f, 10.0f);
  assert(!LadrcInit(&ladrc, &cfg));
  LadrcConfigInit(&cfg, kLadrcOrder1st, 40.0f, 10.0f, 0.0f, 0.001f, 10.0f);
  assert(!LadrcInit(&ladrc, &cfg));
  LadrcConfigInit(&cfg, kLadrcOrder1st, 40.0f, 10.0f, 50.0f, 0.0f, 10.0f);
  assert(!LadrcInit(&ladrc, &cfg));
  LadrcConfigInit(&cfg, kLadrcOrder1st, 40.0f, 10.0f, 50.0f, 0.001f, -2.0f);
  assert(!LadrcInit(&ladrc, &cfg));
  assert(NearF(LadrcCalculate(&ladrc, 1.0f, 0.0f), 0.0f, 1e-6f));

  /* Verify 1st-order ZOH analytical gains */
  float h = 0.002f;
  float w0 = 80.0f;
  float wc = 20.0f;
  LadrcConfigInit(&cfg, kLadrcOrder1st, w0, wc, 50.0f, h, 10.0f);
  assert(LadrcInit(&ladrc, &cfg));
  float beta = expf(-w0 * h);
  float alpha = 1.0f - beta;
  float delta = 1.0f - expf(-wc * h);
  assert(NearF(ladrc.l1, 1.0f - beta * beta, 1e-5f));
  assert(NearF(ladrc.l2, (alpha * alpha) / h, 1e-3f));
  assert(NearF(ladrc.kp, delta / h, 1e-4f));
  assert(NearF(ladrc.kd, 0.0f, 1e-6f));

  /* Verify 2nd-order ZOH analytical gains */
  LadrcConfigInit(&cfg, kLadrcOrder2nd, w0, wc, 40.0f, h, 10.0f);
  assert(LadrcInit(&ladrc, &cfg));
  assert(NearF(ladrc.l1, 1.0f - beta * beta * beta, 1e-5f));
  assert(NearF(ladrc.l2, 3.0f * alpha * alpha * (2.0f - alpha) / (2.0f * h),
               1e-2f));
  assert(NearF(ladrc.l3, (alpha * alpha * alpha) / (h * h), 1.0f));
  assert(NearF(ladrc.kp, (delta * delta) / (h * h), 1e-1f));
  assert(NearF(ladrc.kd, delta * (4.0f - delta) / (2.0f * h), 1e-3f));

  /* Extreme omega*h = 5.0 (where forward Euler explodes, ZOH stays bounded) */
  LadrcConfigInit(&cfg, kLadrcOrder2nd, 500.0f, 500.0f, 100.0f, 0.01f, 20.0f);
  assert(LadrcInit(&ladrc, &cfg));
  float pos = 0.0f;
  float vel = 0.0f;
  for (int i = 0; i < 150; ++i)
  {
    float u = LadrcCalculate(&ladrc, 1.0f, pos);
    assert(isfinite(u));
    /* First-order hold/sub-stepped plant matching b_real = 80 */
    for (int s = 0; s < 10; ++s)
    {
      vel += 80.0f * u * 0.001f;
      pos += vel * 0.001f;
    }
  }
  assert(isfinite(pos) && NearF(pos, 1.0f, 0.05f));
}

static void TestLadrcClosedLoop1stAnd2nd(void)
{
  /* 1st-order speed control with b0 mismatch (b_real=80 vs b0=100) + step load disturbance */
  const float dt = 0.001f;
  LadrcConfig cfg1;
  LadrcConfigInit(&cfg1, kLadrcOrder1st, 120.0f, 30.0f, 100.0f, dt, 20.0f);
  LadrcObject speed_ladrc;
  assert(LadrcInit(&speed_ladrc, &cfg1));

  float omega = 0.0f;
  const float b_real = 80.0f;
  for (int k = 0; k < 800; ++k)
  {
    float dist = (k >= 300) ? -40.0f : 0.0f; /* external load deceleration */
    float u = LadrcCalculate(&speed_ladrc, 12.0f, omega);
    for (int s = 0; s < 5; ++s)
    {
      omega += (b_real * u - 1.5f * omega + dist) * (dt / 5.0f);
    }
  }
  assert(NearF(omega, 12.0f, 0.05f));
  assert(speed_ladrc.z2 < -20.0f); /* LESO estimated negative disturbance */

  /* 2nd-order position control with b0 mismatch (b_real=60 vs b0=80) + constant gravity disturbance */
  LadrcConfig cfg2;
  LadrcConfigInit(&cfg2, kLadrcOrder2nd, 160.0f, 40.0f, 80.0f, dt, 10.0f);
  LadrcObject pos_ladrc;
  assert(LadrcInit(&pos_ladrc, &cfg2));

  float theta = 0.0f;
  float theta_dot = 0.0f;
  for (int k = 0; k < 1000; ++k)
  {
    float u = LadrcCalculate(&pos_ladrc, 1.5f, theta);
    for (int s = 0; s < 5; ++s)
    {
      float accel = 60.0f * u - 2.0f * theta_dot - 30.0f;
      theta_dot += accel * (dt / 5.0f);
      theta += theta_dot * (dt / 5.0f);
    }
  }
  assert(NearF(theta, 1.5f, 0.01f));
  assert(NearF(pos_ladrc.z1, 1.5f, 0.01f));
  assert(NearF(pos_ladrc.z2, 0.0f, 0.05f));
  assert(pos_ladrc.z3 < -10.0f);

  /* Feedforward + external output tracking + runtime tuning */
  float u_ff = LadrcCalculateWithFeedforward(&pos_ladrc, 1.5f, 0.0f, 0.5f, theta);
  assert(isfinite(u_ff));
  LadrcTrackOutput(&pos_ladrc, 0.25f);
  assert(NearF(pos_ladrc.u_prev, 0.25f, 1e-5f));
  assert(LadrcSetBandwidth(&pos_ladrc, 200.0f, 50.0f));
  assert(!LadrcSetBandwidth(&pos_ladrc, -10.0f, 50.0f));
  assert(LadrcSetB0(&pos_ladrc, 90.0f));
  assert(!LadrcSetB0(&pos_ladrc, 0.0f));
  assert(LadrcSetPeriodMs(&pos_ladrc, 2U));
  assert(NearF(pos_ladrc.sampling_time, 0.002f, 1e-6f));

  /* Dual-semantics feedforward: ref_ddot stays inside u_prev (not fought by LESO),
     while ff_disturbance cancels constant load and keeps LESO z3 near 0. */
  LadrcConfig cfg_ff;
  LadrcConfigInit(&cfg_ff, kLadrcOrder2nd, 120.0f, 30.0f, 80.0f, dt, 20.0f);
  LadrcObject ladrc_ff;
  assert(LadrcInit(&ladrc_ff, &cfg_ff));

  float y = 0.0f;
  float y_dot = 0.0f;
  const float b_true = 80.0f;
  const float d_known = -40.0f; /* cancelled by ff_dist = +0.5 A */
  const float ff_dist = -d_known / b_true;
  float max_err = 0.0f;
  for (int k = 0; k < 1500; ++k)
  {
    float t = (float)k * dt;
    float w = 4.0f;
    float r = 1.0f * sinf(w * t);
    float r_dot = 1.0f * w * cosf(w * t);
    float r_ddot = -1.0f * w * w * sinf(w * t);
    float u = LadrcCalculateFull(&ladrc_ff, r, r_dot, r_ddot, ff_dist, y);
    for (int s = 0; s < 5; ++s)
    {
      float acc = b_true * u + d_known;
      y_dot += acc * (dt / 5.0f);
      y += y_dot * (dt / 5.0f);
    }
    if (k >= 500)
    {
      max_err = fmaxf(max_err, fabsf(r - y));
    }
  }
  assert(max_err < 0.02f);
  assert(fabsf(ladrc_ff.z3) < 2.0f);
  assert(NearF(ladrc_ff.ff_dist_prev, ff_dist, 1e-5f));
  LadrcTrackTotalOutput(&ladrc_ff, 1.5f);
  assert(NearF(ladrc_ff.u_prev, 1.5f - ff_dist, 1e-5f));
}

static void TestDjiMotorsWithLadrc(void)
{
  ResetAll();

  DjiMotor gm6020, m2006, m3508;
  DjiMotorLadrcConfig cfg_gm = {.omega_0 = 150.0f, .omega_c = 35.0f, .b0 = 0.0f, .period_ms = 1U};
  DjiMotorLadrcConfig cfg_2006 = {.omega_0 = 120.0f, .omega_c = 30.0f, .b0 = 180.0f, .period_ms = 1U};
  DjiMotorLadrcConfig cfg_3508 = {.omega_0 = 100.0f, .omega_c = 25.0f, .b0 = 0.0f, .period_ms = 1U};

  assert(DjiMotorInitLadrc(&gm6020, kDjiMotorGm6020, kDjiMotorModePosition, &cfg_gm));
  assert(DjiMotorInitLadrc(&m2006, kDjiMotorM2006, kDjiMotorModePosition, &cfg_2006));
  assert(DjiMotorInitLadrc(&m3508, kDjiMotorM3508, kDjiMotorModeSpeed, &cfg_3508));

  assert(gm6020.ctrl_type == kDjiMotorCtrlLadrc);
  assert(gm6020.state.ladrc_loop.order == kLadrcOrder2nd);
  assert(NearF(gm6020.state.ladrc_loop.b0, kDjiGm6020DefaultB0, 1e-4f));
  assert(NearF(gm6020.state.ladrc_loop.output_max, kDjiGm6020MotorCurrentLimitA, 1e-4f));

  assert(m2006.ctrl_type == kDjiMotorCtrlLadrc);
  assert(m2006.state.ladrc_loop.order == kLadrcOrder2nd);
  assert(NearF(m2006.state.ladrc_loop.b0, 180.0f, 1e-4f));
  assert(NearF(m2006.state.ladrc_loop.output_max, kDjiM2006MotorCurrentLimitA, 1e-4f));

  assert(m3508.ctrl_type == kDjiMotorCtrlLadrc);
  assert(m3508.state.ladrc_loop.order == kLadrcOrder1st);
  assert(NearF(m3508.state.ladrc_loop.b0, kDjiM3508DefaultB0, 1e-4f));
  assert(NearF(m3508.state.ladrc_loop.output_max, kDjiM3508MotorCurrentLimitA, 1e-4f));

  /* Disabled guard outputs zero */
  uint8_t rx[8];
  BuildDjiRxFrame(0U, 0, 0, 35U, rx);
  DjiMotorUpdate(&gm6020, rx);
  DjiMotorUpdate(&m2006, rx);
  DjiMotorUpdate(&m3508, rx);
  m3508.state.given_omega = 20.0f;
  DjiMotorCurrentCalculate(&m3508);
  assert(NearF(m3508.state.given_current, 0.0f, 1e-6f));

  assert(DjiMotorEnable(&gm6020));
  assert(DjiMotorEnable(&m2006));
  assert(DjiMotorEnable(&m3508));

  /* M3508 1st-order speed closed-loop convergence */
  float m3508_omega = 0.0f;
  for (int k = 0; k < 500; ++k)
  {
    HostAdvanceTick(1U);
    int16_t rpm = (int16_t)RadSToRpm(m3508_omega);
    BuildDjiRxFrame(0U, rpm, 0, 35U, rx);
    DjiMotorUpdate(&m3508, rx);
    DjiMotorCurrentCalculate(&m3508);
    assert(fabsf(m3508.state.given_current) <= kDjiM3508MotorCurrentLimitA + 1e-5f);
    m3508_omega += (90.0f * m3508.state.given_current - 2.0f * m3508_omega) * 0.001f;
  }
  assert(NearF(m3508_omega, 20.0f, 0.5f));

  /* M2006 2nd-order multi-turn continuous position control (> 2*pi, no folding!) */
  float m2006_angle = 0.0f;
  float m2006_omega = 0.0f;
  m2006.state.given_angle = 4.0f * (float)M_PI + 0.5f;
  for (int k = 0; k < 1200; ++k)
  {
    HostAdvanceTick(1U);
    uint16_t enc = RadianToEncoder(MathWrap2Pi(m2006_angle));
    int16_t rpm = (int16_t)RadSToRpm(m2006_omega);
    BuildDjiRxFrame(enc, rpm, 0, 30U, rx);
    DjiMotorUpdate(&m2006, rx);
    DjiMotorCurrentCalculate(&m2006);
    for (int s = 0; s < 5; ++s)
    {
      m2006_omega += (160.0f * m2006.state.given_current - 3.0f * m2006_omega) * 0.0002f;
      m2006_angle += m2006_omega * 0.0002f;
    }
  }
  assert(m2006.state.total_round >= 2);
  assert(NearF(m2006_angle, 4.0f * (float)M_PI + 0.5f, 0.05f));

  /* GM6020 shortest 2*pi branch selection (current near 0.1 rad, target near 6.1 rad -> moves -0.28 rad) */
  BuildDjiRxFrame(RadianToEncoder(0.1f), 0, 0, 38U, rx);
  DjiMotorUpdate(&gm6020, rx);
  gm6020.state.given_angle = 2.0f * (float)M_PI - 0.18f;
  DjiMotorSetFeedforward(&gm6020, 0.0f, 0.2f);
  DjiMotorCurrentCalculate(&gm6020);
  /* Shortest target branch is -0.18 rad (< current 0.1 rad), so feedback command < feedforward 0.2 A */
  assert(gm6020.state.given_current < 0.2f);

  /* Runtime tuning, dual-semantics feedforward & external power-limit tracking */
  assert(DjiMotorSetLadrcBandwidth(&m3508, 130.0f, 35.0f));
  assert(DjiMotorSetLadrcB0(&m3508, 110.0f));
  DjiMotorSetLadrcFeedforward(&gm6020, 1.5f, 10.0f, 0.3f);
  assert(NearF(gm6020.state.ff_omega, 1.5f, 1e-5f));
  assert(NearF(gm6020.state.ff_accel, 10.0f, 1e-5f));
  assert(NearF(gm6020.state.ff_current, 0.3f, 1e-5f));
  DjiMotorCurrentCalculate(&gm6020);
  DjiMotorTrackOutput(&gm6020, 1.2f);
  assert(NearF(gm6020.state.ladrc_loop.u_prev, 0.9f, 1e-5f));
  DjiMotorTrackOutput(&m3508, 2.5f);
  assert(NearF(m3508.state.ladrc_loop.u_prev, 2.5f, 1e-5f));

  /* Offline resets LESO state and clears output */
  HostAdvanceTick(100U);
  PeripheralGuardUpdate(&m3508.guard, HAL_GetTick());
  assert(m3508.guard.state == kPeripheralStateOffline);
  assert(!m3508.state.ladrc_loop.has_sample);
  DjiMotorCurrentCalculate(&m3508);
  assert(NearF(m3508.state.given_current, 0.0f, 1e-6f));
}

static void TestTaskPeriodAutoBinding(void)
{
  ResetAll();

  /* Verify DjiMotorState shares storage via union instead of stacking PID + LADRC */
  assert(sizeof(DjiMotorState) <
         offsetof(DjiMotorState, speed_loop) + 2U * sizeof(PidObject) +
             sizeof(LadrcObject));

  assert(AppTaskGetPeriodMs(kAppTaskGimbal) == 1U);
  assert(AppTaskGetPeriodMs(kAppTaskChassis) == 2U);
  assert(AppTaskGetPeriodMs(kAppTaskShoot) == 5U);
  assert(NearF(AppTaskGetPeriodSec(kAppTaskChassis), 0.002f, 1e-6f));

  DjiMotor yaw, wheel, loader;
  DjiMotorLadrcConfig cfg_gimbal = {
      .omega_0 = 150.0f,
      .omega_c = 35.0f,
      .b0 = 0.0f,
      .period_ms = AppTaskGetPeriodMs(kAppTaskGimbal),
  };
  DjiMotorLadrcConfig cfg_chassis = {
      .omega_0 = 100.0f,
      .omega_c = 25.0f,
      .b0 = 0.0f,
      .period_ms = AppTaskGetPeriodMs(kAppTaskChassis),
  };
  DjiMotorLadrcConfig cfg_shoot = {
      .omega_0 = 120.0f,
      .omega_c = 30.0f,
      .b0 = 0.0f,
      .period_ms = AppTaskGetPeriodMs(kAppTaskShoot),
  };

  assert(DjiMotorInitLadrc(&yaw, kDjiMotorGm6020, kDjiMotorModePosition,
                           &cfg_gimbal));
  assert(DjiMotorInitLadrc(&wheel, kDjiMotorM3508, kDjiMotorModeSpeed,
                           &cfg_chassis));
  assert(DjiMotorInitLadrc(&loader, kDjiMotorM2006, kDjiMotorModePosition,
                           &cfg_shoot));

  assert(AppTaskBindPeriod(kAppTaskGimbal, DjiMotorLadrcPeriodCallback, &yaw));
  assert(
      AppTaskBindPeriod(kAppTaskChassis, DjiMotorLadrcPeriodCallback, &wheel));
  assert(
      AppTaskBindPeriod(kAppTaskShoot, DjiMotorLadrcPeriodCallback, &loader));

  LadrcObject aux_ladrc;
  LadrcConfig aux_cfg;
  LadrcConfigInit(&aux_cfg, kLadrcOrder1st, 80.0f, 20.0f, 50.0f, 0.01f, 10.0f);
  assert(LadrcInit(&aux_ladrc, &aux_cfg));
  assert(AppTaskBindPeriod(kAppTaskGimbal, LadrcPeriodCallback, &aux_ladrc));

  /* Step h automatically synchronized to task period */
  assert(NearF(yaw.state.ladrc_loop.sampling_time, 0.001f, 1e-6f));
  assert(NearF(wheel.state.ladrc_loop.sampling_time, 0.002f, 1e-6f));
  assert(NearF(loader.state.ladrc_loop.sampling_time, 0.005f, 1e-6f));
  assert(NearF(aux_ladrc.sampling_time, 0.001f, 1e-6f));

  float old_yaw_kp = yaw.state.ladrc_loop.kp;
  float old_aux_kp = aux_ladrc.kp;

  /* Changing Gimbal period automatically updates bound motors & LadrcObject and recomputes ZOH gains */
  AppTaskSetPeriodMs(kAppTaskGimbal, 4U);
  assert(NearF(yaw.state.ladrc_loop.sampling_time, 0.004f, 1e-6f));
  assert(NearF(aux_ladrc.sampling_time, 0.004f, 1e-6f));
  assert(yaw.state.ladrc_loop.kp != old_yaw_kp);
  assert(aux_ladrc.kp != old_aux_kp);

  /* Unrelated tasks stay unchanged */
  assert(NearF(wheel.state.ladrc_loop.sampling_time, 0.002f, 1e-6f));
  assert(NearF(loader.state.ladrc_loop.sampling_time, 0.005f, 1e-6f));
}

int main(void)
{
  TestLadrcZohGainsAndGuards();
  TestLadrcClosedLoop1stAnd2nd();
  TestDjiMotorsWithLadrc();
  TestTaskPeriodAutoBinding();
  return 0;
}
