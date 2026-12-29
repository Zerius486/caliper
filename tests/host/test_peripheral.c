#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"
#include "test_common.h"

#include <string.h>

typedef struct
{
  uint32_t disable_calls;
  uint32_t offline_calls;
  uint32_t resync_calls;
  uint32_t probe_calls;
  uint32_t disable_basepri_seen;
} HookCounter;

static void OnDisable(void *ptr)
{
  HookCounter *c = (HookCounter *)ptr;
  c->disable_calls++;
  c->disable_basepri_seen = HostGetBasepri();
}

static void OnOffline(void *ptr)
{
  HookCounter *c = (HookCounter *)ptr;
  c->offline_calls++;
}

static void OnResync(void *ptr)
{
  HookCounter *c = (HookCounter *)ptr;
  c->resync_calls++;
}

static void OnProbe(void *ptr)
{
  HookCounter *c = (HookCounter *)ptr;
  c->probe_calls++;
}

static const PeripheralOps kTestOps = {
    .on_disable = OnDisable,
    .on_offline = OnOffline,
    .on_resync = OnResync,
    .on_reconnect_probe = OnProbe,
};

static void TestOnlineAndAtomicHooks(void)
{
  HostResetEnv();
  PeripheralManagerReset();

  HookCounter cnt = {0};
  PeripheralGuard g = {0};
  PeripheralGuardInit(&g, "test_motor", kPeripheralTypeMotorDm, 50U, &cnt, &kTestOps);

  // 刚初始化未收到首帧：绝不能判定为在线！
  TEST_CHECK(PeripheralGetState(&g) == kPeripheralStateProbing);
  TEST_CHECK(!PeripheralIsOnline(&g));
  TEST_CHECK(!PeripheralIsReady(&g));

  // 收到首帧后进入 Disabled 且在线
  PeripheralGuardFeed(&g, 100U);
  TEST_CHECK(PeripheralGetState(&g) == kPeripheralStateDisabled);
  TEST_CHECK(PeripheralIsOnline(&g));
  TEST_CHECK(PeripheralIsReady(&g));

  // 同步使能与原子失能（校验 on_disable 在 BASEPRI 临界区内执行）
  TEST_CHECK(PeripheralGuardEnable(&g));
  TEST_CHECK(PeripheralIsEnabled(&g));
  TEST_CHECK(PeripheralGuardDisable(&g));
  TEST_CHECK(!PeripheralIsEnabled(&g));
  TEST_CHECK(cnt.disable_calls == 1U);
  TEST_CHECK(cnt.disable_basepri_seen != 0U);

  // ConfirmEnabled 路径
  TEST_CHECK(PeripheralGuardConfirmEnabled(&g));
  TEST_CHECK(PeripheralIsEnabled(&g));

  // 超时掉线触发 on_offline 与 on_disable，满重连退避间隔后触发周期探测
  PeripheralGuardUpdate(&g, 160U);
  TEST_CHECK(PeripheralGetState(&g) == kPeripheralStateOffline);
  TEST_CHECK(!PeripheralIsOnline(&g));
  TEST_CHECK(cnt.offline_calls == 1U);
  TEST_CHECK(cnt.probe_calls == 0U);

  // 未满重连间隔（100 ms）不触发探测，满 100 ms 后触发一次
  PeripheralGuardUpdate(&g, 200U);
  TEST_CHECK(cnt.probe_calls == 0U);
  PeripheralGuardUpdate(&g, 260U);
  TEST_CHECK(cnt.probe_calls == 1U);

  // 收到重连帧触发 on_resync 并进入 Disabled（绝不直跳 Enabled）
  PeripheralGuardFeed(&g, 270U);
  TEST_CHECK(PeripheralGetState(&g) == kPeripheralStateDisabled);
  TEST_CHECK(cnt.resync_calls == 1U);
  TEST_CHECK(PeripheralIsOnline(&g));

  // Fault 与新鲜度感知 ClearFault：
  PeripheralGuardTriggerFault(&g, 0x0AU);
  TEST_CHECK(PeripheralIsFault(&g));
  TEST_CHECK(!PeripheralIsOnline(&g));
  TEST_CHECK(!PeripheralGuardEnable(&g));

  // 在通信仍新鲜时清错 -> Disabled
  TEST_CHECK(PeripheralGuardClearFault(&g, 300U));
  TEST_CHECK(PeripheralGetState(&g) == kPeripheralStateDisabled);

  // 故障持续超时后清错 -> Offline（避免伪在线）
  PeripheralGuardTriggerFault(&g, 0x0BU);
  TEST_CHECK(PeripheralGuardClearFault(&g, 500U));
  TEST_CHECK(PeripheralGetState(&g) == kPeripheralStateOffline);
  TEST_CHECK(HostGetBasepri() == 0U);
}

static void TestManagerInterlockAndUnregister(void)
{
  HostResetEnv();
  PeripheralManagerReset();

  HookCounter c1 = {0};
  HookCounter c2 = {0};
  PeripheralGuard g1 = {0};
  PeripheralGuard g2 = {0};
  PeripheralGuardInit(&g1, "crit_yaw", kPeripheralTypeMotorDm, 50U, &c1, &kTestOps);
  PeripheralGuardInit(&g2, "opt_vision", kPeripheralTypeVision, 200U, &c2, &kTestOps);

  TEST_CHECK(PeripheralManagerRegister(&g1, true));
  TEST_CHECK(PeripheralManagerRegister(&g2, false));
  TEST_CHECK(!PeripheralManagerIsAllCriticalOnline());

  PeripheralGuardFeed(&g1, 10U);
  TEST_CHECK(PeripheralManagerIsAllCriticalOnline());
  TEST_CHECK(PeripheralGuardEnable(&g1));

  // 急停锁存：拉低所有外设且拒绝重新使能，直至显式 ClearEmergencyStop
  PeripheralManagerEmergencyStopAll();
  TEST_CHECK(PeripheralManagerIsEmergencyStopped());
  TEST_CHECK(!PeripheralIsEnabled(&g1));
  TEST_CHECK(!PeripheralGuardEnable(&g1));
  TEST_CHECK(!PeripheralGuardConfirmEnabled(&g1));

  PeripheralManagerClearEmergencyStop();
  TEST_CHECK(!PeripheralManagerIsEmergencyStopped());
  TEST_CHECK(PeripheralGuardEnable(&g1));

  // 注销外设后不再影响关键在线计数
  TEST_CHECK(PeripheralManagerUnregister(&g1));
  TEST_CHECK(PeripheralManagerIsAllCriticalOnline());
  TEST_CHECK(!PeripheralManagerUnregister(&g1));
  TEST_CHECK(HostGetBasepri() == 0U);
}

int main(void)
{
  TestOnlineAndAtomicHooks();
  TestManagerInterlockAndUnregister();
  printf("test_peripheral passed.\n");
  return 0;
}
