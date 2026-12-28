#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"
#include "dev_lk_motor.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

static bool NearF(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

static void ResetAll(void)
{
  HostResetEnv();
  PeripheralManagerReset();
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

static void TestDjiMotors(void)
{
  ResetAll();

  /* Current unit conversions and clamping */
  assert(NearF(DjiMotorCurrentUnitsToAmperes(kDjiMotorM2006, 10000), 10.0f, 1e-4f));
  assert(NearF(DjiMotorCurrentUnitsToAmperes(kDjiMotorM3508, -16384), -20.0f, 1e-4f));
  assert(NearF(DjiMotorCurrentUnitsToAmperes(kDjiMotorGm6020, 16384), 3.0f, 1e-4f));
  assert(DjiMotorCurrentAmperesToUnits(kDjiMotorM2006, 99.0f) == 10000);
  assert(DjiMotorCurrentAmperesToUnits(kDjiMotorM3508, -99.0f) == -16384);
  assert(DjiMotorCurrentAmperesToUnits(kDjiMotorGm6020, NAN) == 0);

  PidConfig speed_cfg = {
      .kp = 0.5f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = 0.001f,
      .output_max = 10.0f,
      .integral_max = 2.0f,
  };
  PidConfig pos_cfg = {
      .kp = 2.0f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = 0.001f,
      .output_max = 20.0f,
      .integral_max = 2.0f,
  };

  /* GM6020 multi-turn unwrap across 0 / 8191 boundary and position cascade */
  DjiMotor gm;
  DjiMotorInit(&gm, kDjiMotorGm6020, kDjiMotorModePosition, &speed_cfg, &pos_cfg);
  gm.state.id = 0x205U;

  uint8_t rx[8];
  BuildDjiRxFrame(8000U, 60, 8192, 42U, rx);
  DjiMotorUpdate(&gm, rx);
  assert(gm.guard.state == kPeripheralStateDisabled);
  assert(NearF(gm.state.temperature, 42.0f, 1e-4f));
  assert(NearF(gm.state.current, 1.5f, 1e-2f));
  float angle_init = gm.state.continuous_angle;

  /* Disabled motor must always produce zero current */
  gm.state.given_angle = angle_init + 1.0f;
  DjiMotorCurrentCalculate(&gm);
  assert(gm.state.given_current == 0.0f);

  uint8_t tx[8];
  DjiMotor *group[1] = {&gm};
  DjiMotorPackCurrentGroup(group, 1U, 0x1FEU, tx);
  for (int i = 0; i < 8; ++i)
  {
    assert(tx[i] == 0U);
  }

  /* Cross forward over 8191 -> 100 */
  HostAdvanceTick(5U);
  BuildDjiRxFrame(100U, 60, 0, 43U, rx);
  DjiMotorUpdate(&gm, rx);
  assert(gm.state.total_round == 1);
  assert(gm.state.continuous_angle > 2.0f * (float)M_PI);

  /* Cross backward over 100 -> 8000 */
  HostAdvanceTick(5U);
  BuildDjiRxFrame(8000U, -60, 0, 43U, rx);
  DjiMotorUpdate(&gm, rx);
  assert(gm.state.total_round == 0);
  assert(NearF(gm.state.continuous_angle, angle_init, 1e-4f));

  /* Enable and verify calculation + big-endian packing + feedforward */
  DjiMotorSnapshot dji_snap;
  assert(!DjiMotorGetSnapshot(NULL, &dji_snap));
  assert(!DjiMotorGetSnapshot(&gm, NULL));
  assert(DjiMotorGetSnapshot(&gm, &dji_snap));
  assert(dji_snap.total_round == 0);
  assert(NearF(dji_snap.continuous_angle, angle_init, 1e-4f));
  assert(NearF(dji_snap.temperature, 43.0f, 1e-4f));
  assert(dji_snap.guard_state == kPeripheralStateDisabled);

  assert(DjiMotorEnable(&gm));
  DjiMotorSetFeedforward(&gm, 1.0f, 0.25f);
  gm.state.given_angle = gm.state.continuous_angle + 0.5f;
  DjiMotorCurrentCalculate(&gm);
  assert(gm.state.given_current > 0.25f);

  DjiMotorPackCurrentGroup(group, 1U, 0x1FEU, tx);
  int16_t packed_u = (int16_t)(((uint16_t)tx[0] << 8) | tx[1]);
  assert(packed_u > 0);

  /* Direction inversion reverses packed current and omega */
  DjiMotorSetDirection(&gm, -1);
  DjiMotorPackCurrentGroup(group, 1U, 0x1FEU, tx);
  int16_t packed_neg = (int16_t)(((uint16_t)tx[0] << 8) | tx[1]);
  assert(packed_neg == -packed_u);

  /* Offline timeout forces zero and resync resets continuous unwrap */
  HostAdvanceTick(100U);
  PeripheralGuardUpdate(&gm.guard, HAL_GetTick());
  assert(gm.guard.state == kPeripheralStateOffline);
  assert(!gm.state.is_enabled);
  DjiMotorCurrentCalculate(&gm);
  assert(gm.state.given_current == 0.0f);

  HostAdvanceTick(5U);
  BuildDjiRxFrame(4096U, 0, 0, 40U, rx);
  DjiMotorUpdate(&gm, rx);
  assert(gm.guard.state == kPeripheralStateDisabled);
  assert(gm.state.total_round == 0);
  assert(gm.state.is_angle_initialized);

  /* M3508 speed mode group packing */
  DjiMotor m3508;
  DjiMotorInit(&m3508, kDjiMotorM3508, kDjiMotorModeSpeed, &speed_cfg, NULL);
  m3508.state.id = 0x203U;
  BuildDjiRxFrame(0U, 0, 0, 30U, rx);
  DjiMotorUpdate(&m3508, rx);
  assert(DjiMotorEnable(&m3508));
  m3508.state.given_omega = 10.0f;
  DjiMotorCurrentCalculate(&m3508);
  assert(NearF(m3508.state.given_current, 5.0f, 1e-4f));
  DjiMotor *chassis_grp[1] = {&m3508};
  DjiMotorPackCurrentGroup(chassis_grp, 1U, 0x200U, tx);
  int16_t m3508_u = (int16_t)(((uint16_t)tx[4] << 8) | tx[5]);
  assert(m3508_u == DjiMotorCurrentAmperesToUnits(kDjiMotorM3508, 5.0f));
}

static void BuildDmRxFrame(uint8_t id, uint8_t err, float pos, float vel,
                           float torque, float pmax, float vmax, float tmax,
                           uint8_t rx[8])
{
  uint16_t p_u = (uint16_t)((pos + pmax) * 65535.0f / (2.0f * pmax) + 0.5f);
  uint16_t v_u = (uint16_t)((vel + vmax) * 4095.0f / (2.0f * vmax) + 0.5f);
  uint16_t t_u = (uint16_t)((torque + tmax) * 4095.0f / (2.0f * tmax) + 0.5f);
  rx[0] = (uint8_t)((err << 4) | (id & 0x0FU));
  rx[1] = (uint8_t)(p_u >> 8);
  rx[2] = (uint8_t)(p_u & 0xFFU);
  rx[3] = (uint8_t)(v_u >> 4);
  rx[4] = (uint8_t)(((v_u & 0x0FU) << 4) | (t_u >> 8));
  rx[5] = (uint8_t)(t_u & 0xFFU);
  rx[6] = 35U;
  rx[7] = 48U;
}

static void TestDmMotors(void)
{
  ResetAll();

  assert(NearF(DmMotorTorqueToCurrentUnits(10.0f), 10000.0f, 1e-3f));
  assert(NearF(DmMotorCurrentUnitsToTorque(-5000.0f), -5.0f, 1e-4f));

  DmMotor dm;
  DmMotorInit(&dm, kDmMotorTypeJ8009P, kDmMotorModeMit, 1U, 0x11U);
  assert(DmMotorTxId(&dm) == 0x001U);
  assert(NearF(dm.limits.torque_max, 54.0f, 1e-4f));
  assert(NearF(dm.limits.velocity_max, 45.0f, 1e-4f));

  dm.mode = kDmMotorModePositionVelocity;
  assert(DmMotorTxId(&dm) == 0x101U);
  dm.mode = kDmMotorModeVelocity;
  assert(DmMotorTxId(&dm) == 0x201U);
  dm.mode = kDmMotorModeForcePosition;
  assert(DmMotorTxId(&dm) == 0x301U);
  dm.mode = kDmMotorModeMit;

  uint8_t tx[8];
  /* Cannot pack Enable before first feedback (guard is in Probing) */
  DmMotorPackEnable(&dm, tx);
  assert(tx[7] == (uint8_t)kDmMotorCommandDisable);

  uint8_t rx[8];
  BuildDmRxFrame(1U, 0x00U, 10.0f, 2.0f, -3.0f, 12.5f, 45.0f, 54.0f, rx);
  DmMotorUpdate(&dm, rx);
  assert(dm.guard.state == kPeripheralStateDisabled);
  assert(NearF(dm.state.angle, 10.0f, 0.01f));
  assert(NearF(dm.state.omega, 2.0f, 0.05f));
  assert(NearF(dm.state.torque, -3.0f, 0.05f));

  /* Disabled safety check: MIT torque/kp/kd/omega must be zeroed */
  dm.state.given_omega = 5.0f;
  dm.state.given_torque = 12.0f;
  dm.state.kp = 100.0f;
  dm.state.kd = 2.0f;
  DmMotorPackMit(&dm, tx);
  uint16_t zero_kp = (uint16_t)(((uint16_t)(tx[3] & 0x0FU) << 8) | tx[4]);
  uint16_t zero_kd = (uint16_t)(((uint16_t)tx[5] << 4) | (tx[6] >> 4));
  assert(zero_kp == 0U);
  assert(zero_kd == 0U);

  /* Enable and verify MIT pack values */
  DmMotorPackEnable(&dm, tx);
  assert(tx[7] == (uint8_t)kDmMotorCommandEnable);
  assert(PeripheralIsEnabled(&dm.guard));

  /* Cross +12.5 -> -10.0 wraps forward (+1 wrap => +15.0 rad) */
  HostAdvanceTick(2U);
  BuildDmRxFrame(1U, 0x01U, -10.0f, 0.0f, 0.0f, 12.5f, 45.0f, 54.0f, rx);
  DmMotorUpdate(&dm, rx);
  assert(dm.state.wraps == 1);
  assert(NearF(dm.state.angle, 15.0f, 0.01f));

  DmMotorSetMitTarget(&dm, 16.0f, 3.0f, 5.0f);
  dm.state.kp = 50.0f;
  dm.state.kd = 1.0f;
  DmMotorPackMit(&dm, tx);
  uint16_t pos_u = (uint16_t)(((uint16_t)tx[0] << 8) | tx[1]);
  /* 16.0 - 1*25.0 = -9.0 rad */
  float decoded_pos = (float)pos_u * 25.0f / 65535.0f - 12.5f;
  assert(NearF(decoded_pos, -9.0f, 0.01f));

  /* Fault error_code > 0x01 (e.g. 0x0A) triggers Fault, blocks Enable, and does not corrupt valid omega/torque */
  DmMotorSnapshot dm_before;
  assert(DmMotorGetSnapshot(&dm, &dm_before));
  HostAdvanceTick(2U);
  BuildDmRxFrame(1U, 0x0AU, -10.0f, 40.0f, 30.0f, 12.5f, 45.0f, 54.0f, rx);
  DmMotorUpdate(&dm, rx);
  assert(PeripheralIsFault(&dm.guard));
  DmMotorSnapshot dm_fault;
  assert(DmMotorGetSnapshot(&dm, &dm_fault));
  assert(dm_fault.error_code == 0x0AU);
  assert(dm_fault.guard_state == kPeripheralStateFault);
  assert(NearF(dm_fault.omega, dm_before.omega, 1e-6f));
  assert(NearF(dm_fault.torque, dm_before.torque, 1e-6f));
  assert(dm_fault.wraps == dm_before.wraps);
  DmMotorPackEnable(&dm, tx);
  assert(tx[7] == (uint8_t)kDmMotorCommandDisable);

  /* Clear error via normal feedback transitions Fault -> Disabled */
  HostAdvanceTick(2U);
  BuildDmRxFrame(1U, 0x00U, 0.0f, 0.0f, 0.0f, 12.5f, 45.0f, 54.0f, rx);
  DmMotorUpdate(&dm, rx);
  assert(dm.guard.state == kPeripheralStateDisabled);
  assert(!PeripheralIsEnabled(&dm.guard));

  /* Error codes 0x02, 0x03, 0x05, 0x07 (identification & encoder errors) must trigger Fault */
  const uint8_t enc_errs[] = {0x02U, 0x03U, 0x05U, 0x07U};
  assert(!DmMotorErrorIsFault(0x00U));
  assert(!DmMotorErrorIsFault(0x01U));
  for (size_t i = 0U; i < sizeof(enc_errs) / sizeof(enc_errs[0]); ++i)
  {
    assert(DmMotorErrorIsFault(enc_errs[i]));
    HostAdvanceTick(2U);
    BuildDmRxFrame(1U, enc_errs[i], 3.0f, 10.0f, 8.0f, 12.5f, 45.0f, 54.0f, rx);
    DmMotorUpdate(&dm, rx);
    assert(PeripheralIsFault(&dm.guard));
    DmMotorSnapshot snap_err;
    assert(DmMotorGetSnapshot(&dm, &snap_err));
    assert(snap_err.error_code == enc_errs[i]);
    DmMotorPackEnable(&dm, tx);
    assert(tx[7] == (uint8_t)kDmMotorCommandDisable);
    HostAdvanceTick(2U);
    BuildDmRxFrame(1U, 0x00U, 0.0f, 0.0f, 0.0f, 12.5f, 45.0f, 54.0f, rx);
    DmMotorUpdate(&dm, rx);
    assert(dm.guard.state == kPeripheralStateDisabled);
  }

  /* Rounding at 0.0f must yield exact midpoints 0x8000 (16-bit) and 0x800 (12-bit) */
  DmMotor dm_zero;
  DmMotorInit(&dm_zero, kDmMotorTypeJ4310, kDmMotorModeMit, 2U, 0x12U);
  BuildDmRxFrame(2U, 0x00U, 0.0f, 0.0f, 0.0f, 12.5f, 30.0f, 10.0f, rx);
  DmMotorUpdate(&dm_zero, rx);
  DmMotorPackEnable(&dm_zero, tx);
  dm_zero.state.kp = 0.0f;
  dm_zero.state.kd = 0.0f;
  DmMotorSetMitTarget(&dm_zero, 0.0f, 0.0f, 0.0f);
  DmMotorPackMit(&dm_zero, tx);
  uint16_t z_pos = (uint16_t)(((uint16_t)tx[0] << 8) | tx[1]);
  uint16_t z_vel = (uint16_t)(((uint16_t)tx[2] << 4) | (tx[3] >> 4));
  uint16_t z_trq = (uint16_t)(((uint16_t)(tx[6] & 0x0FU) << 8) | tx[7]);
  assert(z_pos == 0x8000U);
  assert(z_vel == 0x800U);
  assert(z_trq == 0x800U);

  /* DmMotorServiceStep clears has_enable_tx on Fault / Offline / Disable for immediate re-enable */
  DmMotorServiceConfig svc_cfg;
  DmMotorServiceTracker tracker;
  DmMotorServiceConfigInit(&svc_cfg);
  DmMotorServiceReset(&tracker);
  uint32_t tx_id = 0U;
  bool should_tx = false;

  DmMotorPackDisable(&dm_zero, tx);
  HostAdvanceTick(1U);
  assert(!DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, true, false, 0.0f,
                             0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                             &should_tx));
  assert(should_tx && tx_id == 0x002U && tx[7] == (uint8_t)kDmMotorCommandEnable);
  assert(tracker.has_enable_tx);

  /* Within retry window while still Disabled, second call is throttled */
  DmMotorPackDisable(&dm_zero, tx);
  HostAdvanceTick(1U);
  (void)DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, true, false, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                           &should_tx);
  assert(!should_tx);

  /* Fault clears has_enable_tx so immediate re-enable fires on next Disabled tick */
  BuildDmRxFrame(2U, 0x05U, 0.0f, 0.0f, 0.0f, 12.5f, 30.0f, 10.0f, rx);
  DmMotorUpdate(&dm_zero, rx);
  HostAdvanceTick(1U);
  (void)DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, true, true, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                           &should_tx);
  assert(should_tx && tx[7] == (uint8_t)kDmMotorCommandClearError);
  assert(!tracker.has_enable_tx);

  BuildDmRxFrame(2U, 0x00U, 0.0f, 0.0f, 0.0f, 12.5f, 30.0f, 10.0f, rx);
  DmMotorUpdate(&dm_zero, rx);
  HostAdvanceTick(1U);
  (void)DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, true, false, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                           &should_tx);
  assert(should_tx && tx[7] == (uint8_t)kDmMotorCommandEnable);

  /* Disable clears has_enable_tx immediately */
  DmMotorPackDisable(&dm_zero, tx);
  HostAdvanceTick(1U);
  (void)DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, false, false, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                           &should_tx);
  assert(should_tx && tx[7] == (uint8_t)kDmMotorCommandDisable);
  assert(!tracker.has_enable_tx);

  /* Offline clears has_enable_tx immediately */
  HostAdvanceTick(1U);
  (void)DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, true, false, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                           &should_tx);
  assert(tracker.has_enable_tx);
  HostAdvanceTick(100U);
  PeripheralGuardUpdate(&dm_zero.guard, HAL_GetTick());
  assert(dm_zero.guard.state == kPeripheralStateOffline);
  (void)DmMotorServiceStep(&dm_zero, &tracker, &svc_cfg, true, false, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f, HAL_GetTick(), &tx_id, tx,
                           &should_tx);
  assert(should_tx && tx[7] == (uint8_t)kDmMotorCommandDisable);
  assert(!tracker.has_enable_tx);

  /* Other special commands */
  DmMotorPackClearError(&dm, tx);
  assert(tx[7] == (uint8_t)kDmMotorCommandClearError);
  DmMotorPackZeroOffset(&dm, tx);
  assert(tx[7] == (uint8_t)kDmMotorCommandZeroOffset);
  assert(!dm.state.angle_initialized);

  /* Default limits lookup & invalid guards */
  DmMotorLimits lim = {0};
  assert(!DmMotorGetDefaultLimits(kDmMotorTypeJ4310, NULL));
  assert(!DmMotorGetDefaultLimits(kDmMotorTypeNone, &lim));
  assert(!DmMotorGetDefaultLimits((DmMotorType)99, &lim));
  assert(DmMotorGetDefaultLimits(kDmMotorTypeJ4310, &lim) &&
         NearF(lim.position_max, 12.5f, 1e-4f) &&
         NearF(lim.velocity_max, 30.0f, 1e-4f) &&
         NearF(lim.torque_max, 10.0f, 1e-4f));
  assert(DmMotorGetDefaultLimits(kDmMotorTypeJ4340, &lim) &&
         NearF(lim.position_max, 12.5f, 1e-4f) &&
         NearF(lim.velocity_max, 8.0f, 1e-4f) &&
         NearF(lim.torque_max, 28.0f, 1e-4f));
  assert(DmMotorGetDefaultLimits(kDmMotorTypeJ6248P, &lim) &&
         NearF(lim.position_max, 12.5f, 1e-4f) &&
         NearF(lim.velocity_max, 20.0f, 1e-4f) &&
         NearF(lim.torque_max, 120.0f, 1e-4f));
  assert(DmMotorGetDefaultLimits(kDmMotorTypeJ8009P, &lim) &&
         NearF(lim.position_max, 12.5f, 1e-4f) &&
         NearF(lim.velocity_max, 45.0f, 1e-4f) &&
         NearF(lim.torque_max, 54.0f, 1e-4f));
  assert(DmMotorGetDefaultLimits(kDmMotorTypeJ10010L, &lim) &&
         NearF(lim.position_max, 12.5f, 1e-4f) &&
         NearF(lim.velocity_max, 25.0f, 1e-4f) &&
         NearF(lim.torque_max, 200.0f, 1e-4f));

  /* Round-trip check for J4340, J6248P, J10010L (midpoint + high velocity/torque) */
  const struct
  {
    DmMotorType type;
    float pmax;
    float vmax;
    float tmax;
    float test_v;
    float test_t;
  } dm_models[] = {
      {kDmMotorTypeJ4340, 12.5f, 8.0f, 28.0f, -6.5f, 22.0f},
      {kDmMotorTypeJ6248P, 12.5f, 20.0f, 120.0f, 15.0f, -95.0f},
      {kDmMotorTypeJ10010L, 12.5f, 25.0f, 200.0f, -18.5f, 160.0f},
  };
  for (size_t i = 0U; i < sizeof(dm_models) / sizeof(dm_models[0]); ++i)
  {
    DmMotor m;
    DmMotorInit(&m, dm_models[i].type, kDmMotorModeMit, 3U, 0x13U);
    assert(NearF(m.limits.position_max, dm_models[i].pmax, 1e-4f));
    assert(NearF(m.limits.velocity_max, dm_models[i].vmax, 1e-4f));
    assert(NearF(m.limits.torque_max, dm_models[i].tmax, 1e-4f));

    BuildDmRxFrame(3U, 0x00U, 2.5f, dm_models[i].test_v, dm_models[i].test_t,
                   dm_models[i].pmax, dm_models[i].vmax, dm_models[i].tmax, rx);
    DmMotorUpdate(&m, rx);
    assert(NearF(m.state.angle, 2.5f, 0.01f));
    assert(NearF(m.state.omega, dm_models[i].test_v,
                 2.0f * dm_models[i].vmax / 4095.0f + 1e-3f));
    assert(NearF(m.state.torque, dm_models[i].test_t,
                 2.0f * dm_models[i].tmax / 4095.0f + 1e-3f));

    DmMotorPackEnable(&m, tx);
    m.state.kp = 0.0f;
    m.state.kd = 0.0f;
    DmMotorSetMitTarget(&m, 0.0f, 0.0f, 0.0f);
    DmMotorPackMit(&m, tx);
    assert((uint16_t)(((uint16_t)tx[0] << 8) | tx[1]) == 0x8000U);
    assert((uint16_t)(((uint16_t)tx[2] << 4) | (tx[3] >> 4)) == 0x800U);
    assert((uint16_t)(((uint16_t)(tx[6] & 0x0FU) << 8) | tx[7]) == 0x800U);

    DmMotorSetMitTarget(&m, -3.5f, dm_models[i].test_v, dm_models[i].test_t);
    DmMotorPackMit(&m, tx);
    uint16_t pv = (uint16_t)(((uint16_t)tx[0] << 8) | tx[1]);
    uint16_t vv = (uint16_t)(((uint16_t)tx[2] << 4) | (tx[3] >> 4));
    uint16_t tv = (uint16_t)(((uint16_t)(tx[6] & 0x0FU) << 8) | tx[7]);
    assert(NearF((float)pv * 2.0f * dm_models[i].pmax / 65535.0f -
                     dm_models[i].pmax,
                 -3.5f, 0.01f));
    assert(NearF((float)vv * 2.0f * dm_models[i].vmax / 4095.0f -
                     dm_models[i].vmax,
                 dm_models[i].test_v,
                 2.0f * dm_models[i].vmax / 4095.0f + 1e-3f));
    assert(NearF((float)tv * 2.0f * dm_models[i].tmax / 4095.0f -
                     dm_models[i].tmax,
                 dm_models[i].test_t,
                 2.0f * dm_models[i].tmax / 4095.0f + 1e-3f));
  }

  /* DmMotorSetLimits guards, preserves unwrap on vel/torque change, resets unwrap on pos change */
  DmMotor m4340;
  DmMotorInit(&m4340, kDmMotorTypeJ4340, kDmMotorModeMit, 4U, 0x14U);
  BuildDmRxFrame(4U, 0x00U, 1.0f, 0.0f, 0.0f, 12.5f, 8.0f, 28.0f, rx);
  DmMotorUpdate(&m4340, rx);
  assert(m4340.state.angle_initialized);
  DmMotorLimits bad_lim = {0.0f, 10.0f, 28.0f};
  assert(!DmMotorSetLimits(NULL, &bad_lim));
  assert(!DmMotorSetLimits(&m4340, NULL));
  assert(!DmMotorSetLimits(&m4340, &bad_lim));
  bad_lim.position_max = NAN;
  assert(!DmMotorSetLimits(&m4340, &bad_lim));
  DmMotorLimits lim_48v = {12.5f, 10.0f, 28.0f};
  assert(DmMotorSetLimits(&m4340, &lim_48v));
  assert(NearF(m4340.limits.velocity_max, 10.0f, 1e-4f));
  assert(m4340.state.angle_initialized);
  DmMotorLimits lim_new_pos = {6.283185f, 10.0f, 28.0f};
  assert(DmMotorSetLimits(&m4340, &lim_new_pos));
  assert(!m4340.state.angle_initialized);
  assert(m4340.state.wraps == 0);

  /* Instance-aware torque <-> current-units conversion across models */
  assert(NearF(DmMotorTorqueToCurrentUnits(NAN), 0.0f, 1e-6f));
  assert(NearF(DmMotorCurrentUnitsToTorque(INFINITY), 0.0f, 1e-6f));
  assert(NearF(DmMotorTorqueToCurrentUnitsFor(NULL, 10.0f), 0.0f, 1e-6f));
  assert(NearF(DmMotorCurrentUnitsToTorqueFor(NULL, 5000.0f), 0.0f, 1e-6f));
  for (size_t i = 0U; i < sizeof(dm_models) / sizeof(dm_models[0]); ++i)
  {
    DmMotor m;
    DmMotorInit(&m, dm_models[i].type, kDmMotorModeMit, 5U, 0x15U);
    float half_t = 0.5f * dm_models[i].tmax;
    assert(NearF(DmMotorTorqueToCurrentUnitsFor(&m, half_t), 5000.0f, 1e-2f));
    assert(NearF(DmMotorTorqueToCurrentUnitsFor(&m, -dm_models[i].tmax * 2.0f),
                 -10000.0f, 1e-2f));
    assert(NearF(DmMotorCurrentUnitsToTorqueFor(&m, 5000.0f), half_t, 1e-3f));
    assert(NearF(DmMotorCurrentUnitsToTorqueFor(&m, -20000.0f),
                 -dm_models[i].tmax, 1e-3f));
    assert(NearF(DmMotorTorqueToCurrentUnitsFor(&m, NAN), 0.0f, 1e-6f));
    assert(NearF(DmMotorCurrentUnitsToTorqueFor(&m, NAN), 0.0f, 1e-6f));
  }
  DmMotorLimits lim_scaled = {12.5f, 8.0f, 40.0f};
  assert(DmMotorSetLimits(&m4340, &lim_scaled));
  assert(NearF(DmMotorTorqueToCurrentUnitsFor(&m4340, 20.0f), 5000.0f, 1e-2f));
  assert(NearF(DmMotorCurrentUnitsToTorqueFor(&m4340, -5000.0f), -20.0f, 1e-3f));
}

static void BuildLkRxFrame(uint8_t temp, int16_t iq, int16_t speed_dps,
                           uint16_t encoder, uint8_t rx[8])
{
  rx[0] = 0x9CU;
  rx[1] = temp;
  rx[2] = (uint8_t)(iq & 0xFF);
  rx[3] = (uint8_t)((uint16_t)iq >> 8);
  rx[4] = (uint8_t)(speed_dps & 0xFF);
  rx[5] = (uint8_t)((uint16_t)speed_dps >> 8);
  rx[6] = (uint8_t)(encoder & 0xFFU);
  rx[7] = (uint8_t)(encoder >> 8);
}

static void TestLkMotors(void)
{
  ResetAll();

  LkMotor m1;
  LkMotor m2;
  LkMotorInit(&m1, 1U);
  LkMotorInit(&m2, 2U);
  assert(LkMotorFeedbackId(&m1) == 0x141U);
  assert(LkMotorFeedbackId(&m2) == 0x142U);

  uint8_t rx[8];
  BuildLkRxFrame(40U, 500, 180, 60000U, rx);
  LkMotorUpdate(&m1, rx);
  assert(m1.guard.state == kPeripheralStateDisabled);
  assert(m1.state.temperature == 40U);
  assert(m1.state.current_units == 500);
  LkMotorSnapshot lk_snap;
  assert(!LkMotorGetSnapshot(NULL, &lk_snap));
  assert(LkMotorGetSnapshot(&m1, &lk_snap));
  assert(lk_snap.temperature == 40U);
  assert(lk_snap.current_units == 500);
  assert(lk_snap.guard_state == kPeripheralStateDisabled);

  /* Cross 60000 -> 1000 => +1 round */
  HostAdvanceTick(2U);
  BuildLkRxFrame(40U, 500, 180, 1000U, rx);
  LkMotorUpdate(&m1, rx);
  assert(m1.state.total_round == 1);

  /* Disabled packs zero, enabled packs clamped little-endian */
  LkMotorSetCurrentUnits(&m1, 3000); /* clamped to 2000 */
  assert(m1.state.given_current_units == 2000);

  uint8_t tx[8];
  LkMotor *grp[2] = {&m1, &m2};
  LkMotorPackCurrentGroup(grp, 2U, tx);
  for (int i = 0; i < 8; ++i)
  {
    assert(tx[i] == 0U);
  }

  LkMotorEnable(&m1);
  LkMotorPackCurrentGroup(grp, 2U, tx);
  int16_t c1 = (int16_t)((uint16_t)tx[0] | ((uint16_t)tx[1] << 8));
  int16_t c2 = (int16_t)((uint16_t)tx[2] | ((uint16_t)tx[3] << 8));
  assert(c1 == 2000);
  assert(c2 == 0);

  int16_t raw4[4] = {-2500, 100, 0, 2500};
  LkMotorPackCurrentUnits4(raw4, tx);
  assert((int16_t)((uint16_t)tx[0] | ((uint16_t)tx[1] << 8)) == -2000);
  assert((int16_t)((uint16_t)tx[6] | ((uint16_t)tx[7] << 8)) == 2000);
}

static void BuildDt7Frame(uint16_t ch0, uint16_t ch1, uint16_t ch2,
                          uint16_t ch3, uint8_t sw1, uint8_t sw2,
                          int16_t mx, int16_t my, int16_t mz,
                          uint8_t ml, uint8_t mr, uint16_t key,
                          uint16_t wheel, uint8_t out[18])
{
  memset(out, 0, 18U);
  out[0] = (uint8_t)(ch0 & 0xFFU);
  out[1] = (uint8_t)(((ch0 >> 8) & 0x07U) | ((ch1 & 0x1FU) << 3));
  out[2] = (uint8_t)(((ch1 >> 5) & 0x3FU) | ((ch2 & 0x03U) << 6));
  out[3] = (uint8_t)((ch2 >> 2) & 0xFFU);
  out[4] = (uint8_t)(((ch2 >> 10) & 0x01U) | ((ch3 & 0x7FU) << 1));
  out[5] = (uint8_t)(((ch3 >> 7) & 0x0FU) | ((sw2 & 0x03U) << 4) |
                     ((sw1 & 0x03U) << 6));
  out[6] = (uint8_t)((uint16_t)mx & 0xFFU);
  out[7] = (uint8_t)((uint16_t)mx >> 8);
  out[8] = (uint8_t)((uint16_t)my & 0xFFU);
  out[9] = (uint8_t)((uint16_t)my >> 8);
  out[10] = (uint8_t)((uint16_t)mz & 0xFFU);
  out[11] = (uint8_t)((uint16_t)mz >> 8);
  out[12] = ml;
  out[13] = mr;
  out[14] = (uint8_t)(key & 0xFFU);
  out[15] = (uint8_t)(key >> 8);
  out[16] = (uint8_t)(wheel & 0xFFU);
  out[17] = (uint8_t)((wheel >> 8) & 0x07U);
}

static void TestDt7Remote(void)
{
  ResetAll();
  Dt7Init();

  uint8_t frame[18];
  BuildDt7Frame(1684U, 364U, 1024U, 1324U, kRcSwUp, kRcSwMid,
                -120, 340, -5, 1U, 0U,
                (uint16_t)(kKeyPressedOffsetW | kKeyPressedOffsetShift),
                1224U, frame);
  HostSetTick(25U);
  Dt7RxCallback(frame, 18U);

  assert(Dt7FrameCount() == 1U);
  assert(Dt7LastUpdateTick() == 25U);
  Dt7Snapshot dt7_snap;
  assert(!Dt7GetSnapshot(NULL));
  assert(Dt7GetSnapshot(&dt7_snap));
  assert(dt7_snap.frame_count == 1U);
  assert(dt7_snap.last_update_tick == 25U);
  assert(dt7_snap.rocker.ch0 == 660);
  assert(dt7_snap.rocker.wheel == 200);
  assert(dt7_snap.mouse.x == -120);
  assert(dt7_snap.key.w == 1U);
  assert(dt7_snap.guard_state == kPeripheralStateDisabled);
  assert(g_dt7_object.rocker.ch0 == 660);
  assert(g_dt7_object.rocker.ch1 == -660);
  assert(g_dt7_object.rocker.ch2 == 0);
  assert(g_dt7_object.rocker.ch3 == 300);
  assert(SwitchIsUp(g_dt7_object.rocker.sw1));
  assert(SwitchIsMid(g_dt7_object.rocker.sw2));
  assert(g_dt7_object.rocker.wheel == 200);
  assert(g_dt7_object.mouse.x == -120);
  assert(g_dt7_object.mouse.y == 340);
  assert(g_dt7_object.mouse.z == -5);
  assert(g_dt7_object.mouse.l == 1U);
  assert(g_dt7_object.mouse.r == 0U);
  assert(g_dt7_object.key.w == 1U);
  assert(g_dt7_object.key.shift == 1U);
  assert(g_dt7_object.key.s == 0U);

  /* Invalid frame length or invalid channel/switch value must be rejected */
  Dt7RxCallback(frame, 17U);
  assert(Dt7FrameCount() == 1U);

  uint8_t bad_frame[18];
  BuildDt7Frame(100U, 1024U, 1024U, 1024U, kRcSwUp, kRcSwMid,
                0, 0, 0, 0U, 0U, 0U, 1024U, bad_frame);
  Dt7RxCallback(bad_frame, 18U);
  assert(Dt7FrameCount() == 1U);
  assert(g_dt7_object.rocker.ch0 == 660);

  /* Timeout > 100ms resets all controls to safe defaults */
  HostSetTick(150U);
  PeripheralGuardUpdate(&g_dt7_object.guard, HAL_GetTick());
  assert(g_dt7_object.guard.state == kPeripheralStateOffline);
  assert(g_dt7_object.rocker.ch0 == 0);
  assert(g_dt7_object.rocker.ch1 == 0);
  assert(g_dt7_object.rocker.wheel == 0);
  assert(SwitchIsDown(g_dt7_object.rocker.sw1));
  assert(SwitchIsDown(g_dt7_object.rocker.sw2));
  assert(g_dt7_object.key.w == 0U);
  assert(g_dt7_object.mouse.l == 0U);
}

static GPIO_TypeDef s_mock_gpio_c = {.Instance = 3U};
static bool s_mock_accel_cs_low = false;
static bool s_mock_gyro_cs_low = false;
static bool s_mock_spi_fail = false;
static uint8_t s_mock_accel_regs[128] = {0};
static uint8_t s_mock_gyro_regs[128] = {0};
static uint32_t s_mock_temp_read_count = 0U;
static int16_t s_mock_gyro_raw[3] = {0};
static bool s_mock_heater_pwm_inited = false;
static bool s_mock_heater_inited_before_cal = false;
static uint32_t s_mock_accel_read_count = 0U;

void PwmInit(TIM_HandleTypeDef *htim, uint32_t channel)
{
  (void)htim;
  (void)channel;
  s_mock_heater_pwm_inited = true;
  if (s_mock_accel_read_count == 0U)
  {
    s_mock_heater_inited_before_cal = true;
  }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin,
                       GPIO_PinState PinState)
{
  if (GPIOx == &s_mock_gpio_c)
  {
    if (GPIO_Pin == 1U)
    {
      s_mock_accel_cs_low = (PinState == GPIO_PIN_RESET);
    }
    else if (GPIO_Pin == 8U)
    {
      s_mock_gyro_cs_low = (PinState == GPIO_PIN_RESET);
    }
  }
}

HAL_StatusTypeDef SpiTransmitReceiveBlocking(SPI_HandleTypeDef *hspi,
                                             uint8_t *tx_data, uint8_t *rx_data,
                                             uint16_t length, uint32_t timeout)
{
  (void)hspi;
  (void)timeout;
  if (s_mock_spi_fail || tx_data == NULL || rx_data == NULL || length == 0U)
  {
    return HAL_ERROR;
  }

  memset(rx_data, 0, length);
  bool is_read = (tx_data[0] & 0x80U) != 0U;
  uint8_t reg = (uint8_t)(tx_data[0] & 0x7FU);

  if (s_mock_accel_cs_low)
  {
    if (!is_read && length >= 2U)
    {
      s_mock_accel_regs[reg] = tx_data[1];
    }
    else if (is_read && length >= 3U)
    {
      if (reg == 0x12U && length >= 8U)
      {
        s_mock_accel_read_count++;
        /* az = +5467 -> ~9.81 m/s^2 at 6g range */
        rx_data[6] = 0x5BU;
        rx_data[7] = 0x15U;
      }
      else if (reg == 0x22U && length >= 4U)
      {
        s_mock_temp_read_count++;
        /* temp = 25 degC */
        rx_data[2] = 0x02U;
        rx_data[3] = 0x00U;
      }
      else
      {
        rx_data[2] = s_mock_accel_regs[reg];
      }
    }
  }
  else if (s_mock_gyro_cs_low)
  {
    if (!is_read && length >= 2U)
    {
      s_mock_gyro_regs[reg] = tx_data[1];
    }
    else if (is_read && length >= 2U)
    {
      rx_data[1] = s_mock_gyro_regs[reg];
      if (reg == 0x00U && length >= 9U)
      {
        rx_data[3] = (uint8_t)((uint16_t)s_mock_gyro_raw[0] & 0xFFU);
        rx_data[4] = (uint8_t)((uint16_t)s_mock_gyro_raw[0] >> 8);
        rx_data[5] = (uint8_t)((uint16_t)s_mock_gyro_raw[1] & 0xFFU);
        rx_data[6] = (uint8_t)((uint16_t)s_mock_gyro_raw[1] >> 8);
        rx_data[7] = (uint8_t)((uint16_t)s_mock_gyro_raw[2] & 0xFFU);
        rx_data[8] = (uint8_t)((uint16_t)s_mock_gyro_raw[2] >> 8);
      }
    }
  }
  return HAL_OK;
}

static void TestBmi088Driver(void)
{
  ResetAll();
  s_mock_accel_cs_low = false;
  s_mock_gyro_cs_low = false;
  s_mock_spi_fail = false;
  s_mock_temp_read_count = 0U;
  s_mock_accel_read_count = 0U;
  s_mock_heater_pwm_inited = false;
  s_mock_heater_inited_before_cal = false;
  memset(s_mock_gyro_raw, 0, sizeof(s_mock_gyro_raw));
  memset(s_mock_accel_regs, 0, sizeof(s_mock_accel_regs));
  memset(s_mock_gyro_regs, 0, sizeof(s_mock_gyro_regs));
  s_mock_accel_regs[0x00U] = 0x1EU;
  s_mock_gyro_regs[0x00U] = 0x0FU;

  SPI_HandleTypeDef hspi2_mock = {.Instance = 2U};
  TIM_HandleTypeDef htim3_mock = {.Instance = 3U};
  Bmi088SpiPins pins = {
      .accel_cs_port = &s_mock_gpio_c,
      .accel_cs_pin = 1U,
      .gyro_cs_port = &s_mock_gpio_c,
      .gyro_cs_pin = 8U,
  };

  /* NULL / missing pin guards */
  Bmi088Object bmi;
  assert(Bmi088Init(NULL, &hspi2_mock, &pins) == kBmi088NoSensor);
  assert(Bmi088Init(&bmi, &hspi2_mock, NULL) == kBmi088NoSensor);

  Bmi088ImuConfig imu_cfg;
  Bmi088ImuConfigInit(&imu_cfg, 0.001f);
  imu_cfg.cs_pins = pins;
  imu_cfg.is_auto_calibrate_enabled = true;
  imu_cfg.calibration_sample_count = 10U;
  imu_cfg.calibration_sample_delay_ms = 0U;
  imu_cfg.init_euler_sample_count = 5U;
  imu_cfg.init_euler_sample_delay_ms = 0U;

  PidConfig heater_cfg = {
      .kp = 0.2f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = 0.01f,
      .output_max = 1.0f,
      .integral_max = 1.0f,
  };
  imu_cfg.is_heater_enabled = true;
  imu_cfg.heater_pid_config = &heater_cfg;
  imu_cfg.heater_htim = &htim3_mock;
  imu_cfg.heater_channel = 4U;
  imu_cfg.heater_target_temperature = 40.0f;
  imu_cfg.temp_read_divider = 10U;
  imu_cfg.zupt_window_ms = 50U;

  assert(Bmi088ImuInit(&bmi, &hspi2_mock, &imu_cfg) == kBmi088NoError);
  assert(s_mock_heater_pwm_inited);
  assert(s_mock_heater_inited_before_cal);
  assert(bmi.is_inited);
  assert(bmi.calibration.is_valid);
  assert(NearF(bmi.g_norm, 9.81f, 0.05f));
  assert(bmi.guard.state == kPeripheralStateEnabled);

  Quaternion q = Bmi088ImuGetQuaternion(&bmi);
  assert(NearF(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z, 1.0f, 1e-4f));

  /* Verify temperature read decimation (divider=10 over 100 updates => 10 reads) */
  uint32_t temp_reads_before = s_mock_temp_read_count;
  bmi.temp_read_counter = 0U;
  for (int i = 0; i < 100; ++i)
  {
    HostAdvanceTick(1U);
    assert(Bmi088ImuUpdate(&bmi) == kBmi088NoError);
  }
  assert((s_mock_temp_read_count - temp_reads_before) == 10U);
  assert(bmi.is_data_ready);
  assert(NearF(bmi.temperature, 25.0f, 0.5f));
  assert(NearF(bmi.accel[2], 9.81f, 0.05f));
  assert(Bmi088HeaterControl(&bmi) > 0.0f);

  /* Stationary ZUPT converges small yaw gyro bias */
  s_mock_gyro_raw[2] = 15; /* ~0.016 rad/s < 0.03 rad/s threshold */
  bmi.zupt_stationary_ms = 0.0f;
  for (int i = 0; i < 150; ++i)
  {
    HostAdvanceTick(1U);
    assert(Bmi088ImuUpdate(&bmi) == kBmi088NoError);
  }
  assert(bmi.zupt_active);
  assert(NearF(bmi.gyro_bias[2], 15.0f * bmi.gyro_sensitivity, 0.005f));

  /* SPI failure triggers PeripheralGuard fault */
  s_mock_spi_fail = true;
  assert(Bmi088ImuUpdate(&bmi) == kBmi088NoSensor);
  assert(PeripheralIsFault(&bmi.guard));
  assert(!bmi.is_heater_enabled);
}

int main(void)
{
  TestDjiMotors();
  TestDmMotors();
  TestLkMotors();
  TestDt7Remote();
  TestBmi088Driver();
  return 0;
}
