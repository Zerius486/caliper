#include "app_task.h"

#include <stddef.h>
#include <string.h>

#include "app_config.h"
#include "bsp_critical.h"
#include "bsp_time.h"

static AppTaskStats s_task_stats[kAppTaskCount] = {0};

static bool AppTaskIdValid(AppTaskId id)
{
  return (uint32_t)id < (uint32_t)kAppTaskCount;
}

static uint32_t AppTaskNormalizePeriod(uint32_t period_ms)
{
  return (period_ms == 0U) ? 1U : period_ms;
}

static uint32_t AppTaskDefaultPeriodMs(AppTaskId id)
{
  switch (id)
  {
  case kAppTaskSupervisor:
    return AppTaskNormalizePeriod(g_app_task_config.supervisor_period_ms);
  case kAppTaskGimbal:
    return AppTaskNormalizePeriod(g_app_task_config.gimbal_period_ms);
  case kAppTaskChassis:
    return AppTaskNormalizePeriod(g_app_task_config.chassis_period_ms);
  case kAppTaskShoot:
    return AppTaskNormalizePeriod(g_app_task_config.shoot_period_ms);
  case kAppTaskComm:
    return AppTaskNormalizePeriod(g_app_task_config.comm_max_wait_ms);
  default:
    return 1U;
  }
}

__attribute__((weak)) TaskHandle_t BoardGetTaskHandle(AppTaskId id)
{
  (void)id;
  return NULL;
}

__attribute__((weak)) EventGroupHandle_t BoardGetStartupEvent(void)
{
  return NULL;
}

__attribute__((weak)) uint32_t SupervisorTaskInit(void)
{
  return g_app_task_config.supervisor_period_ms;
}

__attribute__((weak)) void SupervisorTaskLoop(void)
{
}

__attribute__((weak)) uint32_t GimbalTaskInit(void)
{
  return g_app_task_config.gimbal_period_ms;
}

__attribute__((weak)) void GimbalTaskLoop(void)
{
}

__attribute__((weak)) uint32_t ChassisTaskInit(void)
{
  return g_app_task_config.chassis_period_ms;
}

__attribute__((weak)) void ChassisTaskLoop(void)
{
}

__attribute__((weak)) uint32_t ShootTaskInit(void)
{
  return g_app_task_config.shoot_period_ms;
}

__attribute__((weak)) void ShootTaskLoop(void)
{
}

__attribute__((weak)) uint32_t CommTaskInit(void)
{
  return g_app_task_config.comm_max_wait_ms;
}

__attribute__((weak)) void CommTaskLoop(void)
{
}

uint32_t AppTaskGetPeriodMs(AppTaskId id)
{
  if (!AppTaskIdValid(id))
  {
    return 1U;
  }
  uint32_t saved = BspEnterCritical();
  uint32_t period = s_task_stats[id].period_ms;
  BspExitCritical(saved);
  return (period > 0U) ? period : AppTaskDefaultPeriodMs(id);
}

float AppTaskGetPeriodSec(AppTaskId id)
{
  return (float)AppTaskGetPeriodMs(id) * 0.001f;
}

void AppTaskSetPeriodMs(AppTaskId id, uint32_t period_ms)
{
  if (!AppTaskIdValid(id))
  {
    return;
  }
  uint32_t normalized = AppTaskNormalizePeriod(period_ms);
  uint32_t saved = BspEnterCritical();
  s_task_stats[id].period_ms = normalized;
  BspExitCritical(saved);
}

void AppTaskMarkActive(AppTaskId id, uint32_t now_ms)
{
  if (!AppTaskIdValid(id))
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  s_task_stats[id].active = true;
  s_task_stats[id].last_heartbeat_ms = now_ms;
  BspExitCritical(saved);
}

void AppTaskRecordStep(AppTaskId id, uint32_t start_cycles, uint32_t end_cycles, uint32_t now_ms,
                       bool overrun)
{
  if (!AppTaskIdValid(id))
  {
    return;
  }
  uint32_t delta_cycles = end_cycles - start_cycles;
  float exec_us = BspCyclesToUs(delta_cycles);

  uint32_t saved = BspEnterCritical();
  AppTaskStats *st = &s_task_stats[id];
  st->active = true;
  st->heartbeat_count++;
  st->last_heartbeat_ms = now_ms;
  st->last_exec_us = exec_us;
  if (exec_us > st->max_exec_us)
  {
    st->max_exec_us = exec_us;
  }
  if (overrun)
  {
    st->overrun_count++;
  }
  BspExitCritical(saved);
}

bool AppTaskGetStats(AppTaskId id, AppTaskStats *out)
{
  if (!AppTaskIdValid(id) || out == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  *out = s_task_stats[id];
  BspExitCritical(saved);
  if (out->period_ms == 0U)
  {
    out->period_ms = AppTaskDefaultPeriodMs(id);
  }
  return true;
}

bool AppTaskIsHeartbeatHealthy(AppTaskId id, uint32_t now_ms, uint32_t max_stale_ms)
{
  if (!AppTaskIdValid(id))
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  bool active = s_task_stats[id].active;
  uint32_t last_ms = s_task_stats[id].last_heartbeat_ms;
  BspExitCritical(saved);

  if (!active)
  {
    return true;
  }
  return (uint32_t)(now_ms - last_ms) <= max_stale_ms;
}

void AppTaskResetStats(void)
{
  uint32_t saved = BspEnterCritical();
  memset(s_task_stats, 0, sizeof(s_task_stats));
  BspExitCritical(saved);
}

void AppTaskNotifyCommFromISR(void)
{
  TaskHandle_t comm = BoardGetTaskHandle(kAppTaskComm);
  if (comm == NULL)
  {
    return;
  }
  BaseType_t higher_woken = pdFALSE;
  vTaskNotifyGiveFromISR(comm, &higher_woken);
  portYIELD_FROM_ISR(higher_woken);
}

static void AppTaskWaitForSupervisor(void)
{
  EventGroupHandle_t ev = BoardGetStartupEvent();
  if (ev != NULL)
  {
    (void)xEventGroupWaitBits(ev, (EventBits_t)kAppStartupBitSupervisorReady, pdFALSE, pdTRUE,
                              portMAX_DELAY);
  }
}

static void AppTaskSampleStackWaterMark(AppTaskId id)
{
#if defined(INCLUDE_uxTaskGetStackHighWaterMark) && (INCLUDE_uxTaskGetStackHighWaterMark == 1)
  UBaseType_t watermark = uxTaskGetStackHighWaterMark(NULL);
  uint32_t saved = BspEnterCritical();
  s_task_stats[id].stack_high_water_words = (uint32_t)watermark;
  BspExitCritical(saved);
#else
  (void)id;
#endif
}

static void AppRunPeriodicTask(AppTaskId id, uint32_t (*init_fn)(void), void (*loop_fn)(void),
                               bool is_supervisor)
{
  if (!is_supervisor)
  {
    AppTaskWaitForSupervisor();
  }

  uint32_t period_ms = AppTaskNormalizePeriod(init_fn());
  AppTaskSetPeriodMs(id, period_ms);
  AppTaskMarkActive(id, BspGetTickMs());

  if (is_supervisor)
  {
    EventGroupHandle_t ev = BoardGetStartupEvent();
    if (ev != NULL)
    {
      (void)xEventGroupSetBits(ev, (EventBits_t)kAppStartupBitSupervisorReady);
    }
  }

  TickType_t last_wake = xTaskGetTickCount();
  TickType_t period_ticks = pdMS_TO_TICKS(period_ms);
  if (period_ticks == 0U)
  {
    period_ticks = 1U;
  }

  for (;;)
  {
    uint32_t c0 = BspGetCycles();
    loop_fn();
    uint32_t c1 = BspGetCycles();

    BaseType_t delayed = xTaskDelayUntil(&last_wake, period_ticks);
    AppTaskRecordStep(id, c0, c1, BspGetTickMs(), delayed == pdFALSE);
    if ((s_task_stats[id].heartbeat_count & 0x3FU) == 0U)
    {
      AppTaskSampleStackWaterMark(id);
    }
  }
}

void StartSupervisorTask(void *argument)
{
  (void)argument;
  AppRunPeriodicTask(kAppTaskSupervisor, SupervisorTaskInit, SupervisorTaskLoop, true);
}

void StartGimbalTask(void *argument)
{
  (void)argument;
  AppRunPeriodicTask(kAppTaskGimbal, GimbalTaskInit, GimbalTaskLoop, false);
}

void StartChassisTask(void *argument)
{
  (void)argument;
  AppRunPeriodicTask(kAppTaskChassis, ChassisTaskInit, ChassisTaskLoop, false);
}

void StartShootTask(void *argument)
{
  (void)argument;
  AppRunPeriodicTask(kAppTaskShoot, ShootTaskInit, ShootTaskLoop, false);
}

void StartCommTask(void *argument)
{
  (void)argument;
  AppTaskWaitForSupervisor();

  uint32_t wait_ms = AppTaskNormalizePeriod(CommTaskInit());
  AppTaskSetPeriodMs(kAppTaskComm, wait_ms);
  AppTaskMarkActive(kAppTaskComm, BspGetTickMs());

  TickType_t wait_ticks = pdMS_TO_TICKS(wait_ms);
  if (wait_ticks == 0U)
  {
    wait_ticks = 1U;
  }

  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, wait_ticks);
    uint32_t c0 = BspGetCycles();
    CommTaskLoop();
    uint32_t c1 = BspGetCycles();
    AppTaskRecordStep(kAppTaskComm, c0, c1, BspGetTickMs(), false);
    if ((s_task_stats[kAppTaskComm].heartbeat_count & 0x3FU) == 0U)
    {
      AppTaskSampleStackWaterMark(kAppTaskComm);
    }
  }
}
