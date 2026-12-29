#include "app_config.h"
#include "app_robot.h"
#include "app_task.h"
#include "board_config.h"
#include "bsp_time.h"
#include "dev_peripheral.h"
#include "test_common.h"

static void TestSupervisorLatchedEstopAndHeartbeatIwdg(void)
{
  HostResetEnv();
  PeripheralManagerReset();
  AppTaskResetStats();
  AppSupervisorResetState();
  BspTimeInit();

  // 注册一个关键外设并初始化 Supervisor
  PeripheralGuard crit = {0};
  PeripheralGuardInit(&crit, "gimbal_yaw", kPeripheralTypeMotorDm, 50U, NULL, NULL);
  TEST_CHECK(PeripheralManagerRegister(&crit, true));

  uint32_t sup_period = SupervisorTaskInit();
  TEST_CHECK(sup_period == g_app_task_config.supervisor_period_ms);

  // 标记 Gimbal 活跃并在 t=10 ms 喂关键外设在线
  HostSetTick(10U);
  AppTaskMarkActive(kAppTaskGimbal, 10U);
  PeripheralGuardFeed(&crit, 10U);
  SupervisorTaskLoop();
  TEST_CHECK(!AppSupervisorIsEstopLatched());
  TEST_CHECK(HostIwdgGetFeedCount() == 1U);

  // t=80 ms: 关键外设超时离线 -> 触发真锁存急停
  HostSetTick(80U);
  AppTaskRecordStep(kAppTaskGimbal, 0U, 4800U, 80U, false);
  SupervisorTaskLoop();
  TEST_CHECK(AppSupervisorIsEstopLatched());
  TEST_CHECK(HostIwdgGetFeedCount() == 2U);

  // t=90 ms: 关键外设恢复在线，但未显式请求解除 -> 必须保持急停锁存！
  HostSetTick(90U);
  PeripheralGuardFeed(&crit, 90U);
  AppTaskRecordStep(kAppTaskGimbal, 0U, 4800U, 90U, false);
  SupervisorTaskLoop();
  TEST_CHECK(AppSupervisorIsEstopLatched());

  // 显式请求解除急停后，Supervisor 在线校验通过才放行
  AppSupervisorRequestClearEstop();
  HostSetTick(95U);
  SupervisorTaskLoop();
  TEST_CHECK(!AppSupervisorIsEstopLatched());

  // t=250 ms: Gimbal 超过 heartbeat_timeout_ms (100 ms) 未打心跳 -> 停止喂 IWDG！
  uint32_t feeds_before_hang = HostIwdgGetFeedCount();
  HostSetTick(250U);
  PeripheralGuardFeed(&crit, 250U);
  SupervisorTaskLoop();
  TEST_CHECK(HostIwdgGetFeedCount() == feeds_before_hang);

  // 恢复 Gimbal 心跳并校验任务执行统计与 overrun 计数
  AppTaskRecordStep(kAppTaskGimbal, 1000U, 1000U + 9600U, 255U, true);
  HostSetTick(255U);
  SupervisorTaskLoop();
  TEST_CHECK(HostIwdgGetFeedCount() == feeds_before_hang + 1U);

  AppTaskStats st = {0};
  TEST_CHECK(AppTaskGetStats(kAppTaskGimbal, &st));
  TEST_CHECK(st.overrun_count == 1U);
  TEST_CHECK_NEAR(st.last_exec_us, 20.0f, 0.1);
  TEST_CHECK(HostGetBasepri() == 0U);
}

int main(void)
{
  TestSupervisorLatchedEstopAndHeartbeatIwdg();
  printf("test_app passed.\n");
  return 0;
}
