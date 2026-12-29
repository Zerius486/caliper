#include "app_robot.h"

#include "app_config.h"
#include "app_referee.h"
#include "app_task.h"
#include "board_config.h"
#include "bsp_critical.h"
#include "bsp_fdcan.h"
#include "bsp_iwdg.h"
#include "bsp_spi.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "dev_peripheral.h"

static volatile bool s_clear_estop_requested = false;

void AppSupervisorRequestClearEstop(void)
{
  uint32_t saved = BspEnterCritical();
  s_clear_estop_requested = true;
  BspExitCritical(saved);
}

bool AppSupervisorIsEstopLatched(void)
{
  return PeripheralManagerIsEmergencyStopped();
}

void AppSupervisorResetState(void)
{
  uint32_t saved = BspEnterCritical();
  s_clear_estop_requested = false;
  BspExitCritical(saved);
}

uint32_t SupervisorTaskInit(void)
{
  PeripheralManagerInit();
  (void)BspIwdgInit(g_app_task_config.iwdg_timeout_ms);
  return g_app_task_config.supervisor_period_ms;
}

void SupervisorTaskLoop(void)
{
  uint32_t now_ms = BspGetTickMs();

  // 1. 总线非阻塞错误恢复（FDCAN Bus-Off 100 ms 退避、UART/SPI DMA 重启）
  BspFdcanServiceAll(now_ms);
  BspUartServiceAll();
  BspSpiServiceRecovery(&hspi2);

  // 2. 统一驱动全部已登记外设超时看门狗与低频重连探测
  PeripheralManagerUpdateAll(now_ms);

  // 3. 真锁存关键外设安全联锁：触发后必须显式请求 AppSupervisorRequestClearEstop() 才可解除
  bool critical_ok = !PeripheralManagerHasCriticalFault() && PeripheralManagerIsAllCriticalOnline();
  if (!critical_ok)
  {
    uint32_t saved = BspEnterCritical();
    s_clear_estop_requested = false;
    BspExitCritical(saved);
    PeripheralManagerEmergencyStopAll();
  }
  else
  {
    uint32_t saved = BspEnterCritical();
    bool want_clear = s_clear_estop_requested;
    s_clear_estop_requested = false;
    BspExitCritical(saved);
    if (want_clear)
    {
      PeripheralManagerClearEmergencyStop();
    }
  }

  // 4. 心跳门控 IWDG 喂狗：任一活跃控制/通信任务死锁超时即停止喂狗，触发硬件复位
  uint32_t hb_max = g_app_task_config.heartbeat_timeout_ms;
  bool all_tasks_healthy = AppTaskIsHeartbeatHealthy(kAppTaskGimbal, now_ms, hb_max) &&
                           AppTaskIsHeartbeatHealthy(kAppTaskChassis, now_ms, hb_max) &&
                           AppTaskIsHeartbeatHealthy(kAppTaskShoot, now_ms, hb_max) &&
                           AppTaskIsHeartbeatHealthy(kAppTaskComm, now_ms, hb_max);
  if (all_tasks_healthy)
  {
    BspIwdgFeed();
  }
}

uint32_t GimbalTaskInit(void)
{
  return g_app_task_config.gimbal_period_ms;
}

void GimbalTaskLoop(void)
{
}

uint32_t ChassisTaskInit(void)
{
  return g_app_task_config.chassis_period_ms;
}

void ChassisTaskLoop(void)
{
}

uint32_t ShootTaskInit(void)
{
  return g_app_task_config.shoot_period_ms;
}

void ShootTaskLoop(void)
{
}

uint32_t CommTaskInit(void)
{
  return g_app_task_config.comm_max_wait_ms;
}

void CommTaskLoop(void)
{
  uint32_t now_ms = BspGetTickMs();
  RefereeUpdate(&g_referee);
  (void)RefereeServiceTx(&g_referee, now_ms);
}
