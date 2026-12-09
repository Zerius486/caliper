#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

typedef struct
{
  bool allow_enable;
  bool allow_clear_fault;
  uint32_t enable_calls;
  uint32_t disable_calls;
  uint32_t offline_calls;
  uint32_t resync_calls;
  uint32_t clear_fault_calls;
  uint32_t probe_calls;
} MockDevice;

static bool MockOnEnable(void *ptr)
{
  MockDevice *dev = (MockDevice *)ptr;
  dev->enable_calls++;
  return dev->allow_enable;
}

static void MockOnDisable(void *ptr)
{
  MockDevice *dev = (MockDevice *)ptr;
  dev->disable_calls++;
}

static void MockOnOffline(void *ptr)
{
  MockDevice *dev = (MockDevice *)ptr;
  dev->offline_calls++;
}

static void MockOnResync(void *ptr)
{
  MockDevice *dev = (MockDevice *)ptr;
  dev->resync_calls++;
}

static bool MockOnClearFault(void *ptr)
{
  MockDevice *dev = (MockDevice *)ptr;
  dev->clear_fault_calls++;
  return dev->allow_clear_fault;
}

static void MockOnReconnectProbe(void *ptr)
{
  MockDevice *dev = (MockDevice *)ptr;
  dev->probe_calls++;
}

static void ResetTestEnv(void)
{
  HostResetEnv();
  PeripheralManagerReset();
}

static void TestGuardLifecycleAndStateNames(void)
{
  ResetTestEnv();

  MockDevice dev = {.allow_enable = true, .allow_clear_fault = true};
  PeripheralOps ops = {
      .on_enable = MockOnEnable,
      .on_disable = MockOnDisable,
      .on_offline = MockOnOffline,
      .on_resync = MockOnResync,
      .on_clear_fault = MockOnClearFault,
      .on_reconnect_probe = MockOnReconnectProbe,
  };
  PeripheralGuard guard;
  memset(&guard, 0, sizeof(guard));

  assert(strcmp(PeripheralGetStateName(kPeripheralStateUninit), "Uninitialized") == 0);
  assert(strcmp(PeripheralGetStateName(kPeripheralStateProbing), "Probing") == 0);
  assert(strcmp(PeripheralGetStateName(kPeripheralStateCalibrating), "Calibrating") == 0);
  assert(strcmp(PeripheralGetStateName(kPeripheralStateDisabled), "Disabled") == 0);
  assert(strcmp(PeripheralGetStateName(kPeripheralStateEnabled), "Enabled") == 0);
  assert(strcmp(PeripheralGetStateName(kPeripheralStateOffline), "Offline") == 0);
  assert(strcmp(PeripheralGetStateName(kPeripheralStateFault), "Fault") == 0);

  PeripheralGuardInit(&guard, "imu_test", kPeripheralTypeImu, 0U, &dev, &ops);
  assert(guard.state == kPeripheralStateProbing);
  assert(guard.timeout_ms == kPeripheralDefaultTimeoutImuMs);
  assert(PeripheralIsOnline(&guard));
  assert(!PeripheralIsReady(&guard));
  assert(!PeripheralIsEnabled(&guard));
  assert(!PeripheralGuardEnable(&guard));

  PeripheralGuardNotifyProbingPassed(&guard);
  assert(guard.state == kPeripheralStateCalibrating);
  assert(!PeripheralGuardEnable(&guard));

  PeripheralGuardNotifyCalibrated(&guard);
  assert(guard.state == kPeripheralStateDisabled);
  assert(PeripheralIsReady(&guard));
  assert(!PeripheralIsEnabled(&guard));

  assert(PeripheralGuardEnable(&guard));
  assert(guard.state == kPeripheralStateEnabled);
  assert(PeripheralIsEnabled(&guard));
  assert(dev.enable_calls == 1U);

  assert(PeripheralGuardDisable(&guard));
  assert(guard.state == kPeripheralStateDisabled);
  assert(!PeripheralIsEnabled(&guard));
  assert(dev.disable_calls == 1U);

  /* Test hardware enable rejection stays in Disabled */
  dev.allow_enable = false;
  assert(!PeripheralGuardEnable(&guard));
  assert(guard.state == kPeripheralStateDisabled);
  assert(dev.enable_calls == 2U);
}

static void TestGuardTimeoutProbeAndResync(void)
{
  ResetTestEnv();

  MockDevice dev = {.allow_enable = true, .allow_clear_fault = true};
  PeripheralOps ops = {
      .on_enable = MockOnEnable,
      .on_disable = MockOnDisable,
      .on_offline = MockOnOffline,
      .on_resync = MockOnResync,
      .on_clear_fault = MockOnClearFault,
      .on_reconnect_probe = MockOnReconnectProbe,
  };
  PeripheralGuard guard;
  PeripheralGuardInit(&guard, "motor_test", kPeripheralTypeMotorDji, 50U, &dev, &ops);

  /* First feed moves Probing -> Disabled */
  HostSetTick(10U);
  PeripheralGuardFeed(&guard, HAL_GetTick());
  assert(guard.state == kPeripheralStateDisabled);
  assert(dev.resync_calls == 0U);
  assert(PeripheralGuardEnable(&guard));
  assert(guard.state == kPeripheralStateEnabled);

  /* Advance within timeout -> stays Enabled */
  HostAdvanceTick(40U);
  PeripheralGuardUpdate(&guard, HAL_GetTick());
  assert(guard.state == kPeripheralStateEnabled);
  assert(dev.offline_calls == 0U);

  /* Advance past timeout -> transitions to Offline, fires on_offline and probe */
  HostAdvanceTick(15U); /* total elapsed since feed = 55ms > 50ms */
  PeripheralGuardUpdate(&guard, HAL_GetTick());
  assert(guard.state == kPeripheralStateOffline);
  assert(!PeripheralIsOnline(&guard));
  assert(!PeripheralIsEnabled(&guard));
  assert(dev.offline_calls == 1U);
  assert(dev.probe_calls == 1U);
  assert(!PeripheralGuardEnable(&guard));

  /* Probe interval throttling (100ms) */
  HostAdvanceTick(50U);
  PeripheralGuardUpdate(&guard, HAL_GetTick());
  assert(dev.probe_calls == 1U);

  HostAdvanceTick(50U);
  PeripheralGuardUpdate(&guard, HAL_GetTick());
  assert(dev.probe_calls == 2U);

  /* Feed during Offline triggers on_resync and transitions to Disabled (never Enabled) */
  HostAdvanceTick(5U);
  PeripheralGuardFeed(&guard, HAL_GetTick());
  assert(guard.state == kPeripheralStateDisabled);
  assert(dev.resync_calls == 1U);
  assert(!PeripheralIsEnabled(&guard));
}

static void TestGuardFaultAndClear(void)
{
  ResetTestEnv();

  MockDevice dev = {.allow_enable = true, .allow_clear_fault = false};
  PeripheralOps ops = {
      .on_enable = MockOnEnable,
      .on_disable = MockOnDisable,
      .on_offline = MockOnOffline,
      .on_resync = MockOnResync,
      .on_clear_fault = MockOnClearFault,
      .on_reconnect_probe = MockOnReconnectProbe,
  };
  PeripheralGuard guard;
  PeripheralGuardInit(&guard, "dm_fault", kPeripheralTypeMotorDm, 0U, &dev, &ops);
  PeripheralGuardFeed(&guard, HAL_GetTick());
  assert(PeripheralGuardEnable(&guard));

  PeripheralGuardTriggerFault(&guard, 0x0AU);
  assert(guard.state == kPeripheralStateFault);
  assert(PeripheralIsFault(&guard));
  assert(guard.error_code == 0x0AU);
  assert(dev.disable_calls == 1U);
  assert(!PeripheralGuardEnable(&guard));

  /* Fault remains unaffected by timeout update */
  HostAdvanceTick(500U);
  PeripheralGuardUpdate(&guard, HAL_GetTick());
  assert(guard.state == kPeripheralStateFault);

  /* Clear fault rejected by hardware callback */
  assert(!PeripheralGuardClearFault(&guard));
  assert(guard.state == kPeripheralStateFault);
  assert(dev.clear_fault_calls == 1U);

  /* Clear fault succeeds -> returns to Disabled (not Enabled) */
  dev.allow_clear_fault = true;
  assert(PeripheralGuardClearFault(&guard));
  assert(guard.state == kPeripheralStateDisabled);
  assert(guard.error_code == 0U);
  assert(!PeripheralIsEnabled(&guard));
  assert(PeripheralGuardEnable(&guard));
  assert(guard.state == kPeripheralStateEnabled);
}

static void TestManagerInterlockAndNullSafety(void)
{
  ResetTestEnv();

  /* NULL safety checks */
  PeripheralGuardInit(NULL, NULL, kPeripheralTypeCustom, 0U, NULL, NULL);
  PeripheralGuardFeed(NULL, 0U);
  PeripheralGuardUpdate(NULL, 0U);
  PeripheralGuardNotifyProbingPassed(NULL);
  PeripheralGuardNotifyCalibrated(NULL);
  assert(!PeripheralGuardEnable(NULL));
  assert(!PeripheralGuardDisable(NULL));
  PeripheralGuardTriggerFault(NULL, 1U);
  assert(!PeripheralGuardClearFault(NULL));
  assert(!PeripheralIsOnline(NULL));
  assert(!PeripheralIsReady(NULL));
  assert(!PeripheralIsEnabled(NULL));
  assert(!PeripheralIsFault(NULL));
  assert(!PeripheralManagerRegister(NULL, true));

  MockDevice crit_dev = {.allow_enable = true, .allow_clear_fault = true};
  MockDevice opt_dev = {.allow_enable = true, .allow_clear_fault = true};
  PeripheralOps ops = {
      .on_enable = MockOnEnable,
      .on_disable = MockOnDisable,
      .on_offline = MockOnOffline,
  };
  PeripheralGuard crit_guard;
  PeripheralGuard opt_guard;

  PeripheralGuardInit(&crit_guard, "crit", kPeripheralTypeMotorDji, 50U, &crit_dev, &ops);
  PeripheralGuardInit(&opt_guard, "opt", kPeripheralTypeVision, 200U, &opt_dev, &ops);

  assert(PeripheralManagerRegister(&crit_guard, true));
  assert(PeripheralManagerRegister(&opt_guard, false));
  /* Duplicate registration updates criticality cleanly */
  assert(PeripheralManagerRegister(&opt_guard, false));

  PeripheralGuardFeed(&crit_guard, 0U);
  PeripheralGuardFeed(&opt_guard, 0U);
  assert(PeripheralGuardEnable(&crit_guard));
  assert(PeripheralGuardEnable(&opt_guard));
  assert(PeripheralManagerIsAllCriticalOnline());
  assert(!PeripheralManagerHasCriticalFault());
  assert(PeripheralManagerGetAbnormalCount() == 0U);

  /* Emergency stop latches and disables all enabled guards */
  PeripheralManagerEmergencyStopAll();
  assert(PeripheralManagerIsEmergencyStopped());
  assert(crit_guard.state == kPeripheralStateDisabled);
  assert(opt_guard.state == kPeripheralStateDisabled);
  assert(!PeripheralGuardEnable(&crit_guard));

  PeripheralManagerClearEmergencyStop();
  assert(!PeripheralManagerIsEmergencyStopped());
  assert(PeripheralGuardEnable(&crit_guard));
  assert(PeripheralGuardEnable(&opt_guard));

  /* Critical device times out at 60ms while optional (200ms) stays online */
  HostSetTick(60U);
  PeripheralManagerUpdateAll(60U);
  assert(crit_guard.state == kPeripheralStateOffline);
  assert(opt_guard.state == kPeripheralStateEnabled);
  assert(!PeripheralManagerIsAllCriticalOnline());
  assert(PeripheralManagerGetAbnormalCount() == 1U);

  /* Critical fault detection */
  PeripheralGuardFeed(&crit_guard, 60U);
  assert(PeripheralManagerIsAllCriticalOnline());
  PeripheralGuardTriggerFault(&crit_guard, 0x03U);
  assert(PeripheralManagerHasCriticalFault());
  assert(PeripheralManagerGetAbnormalCount() == 1U);
}

int main(void)
{
  TestGuardLifecycleAndStateNames();
  TestGuardTimeoutProbeAndResync();
  TestGuardFaultAndClear();
  TestManagerInterlockAndNullSafety();
  return 0;
}
