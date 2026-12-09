#include "app_task.h"

#include <stddef.h>
#include <string.h>

#include "app_config.h"
#include "bsp_critical.h"
#include "cmsis_os2.h"
#include "stm32h7xx_hal.h"

enum
{
  kAppTaskMaxBindings = 24U,
};

typedef struct
{
  AppTaskId task_id;
  AppTaskPeriodCallback callback;
  void *context;
} AppTaskBinding;

static uint32_t s_task_period_ms[kAppTaskCount] = {0};
static osThreadId_t s_task_thread_id[kAppTaskCount] = {NULL};
static AppTaskBinding s_task_bindings[kAppTaskMaxBindings] = {0};
static uint32_t s_task_binding_count = 0U;

static uint32_t AppTaskNormalizePeriod(uint32_t period_ms)
{
  return period_ms == 0U ? 1U : period_ms;
}

static bool AppTaskIdValid(AppTaskId task_id)
{
  return (uint32_t)task_id < (uint32_t)kAppTaskCount;
}

static uint32_t AppTaskConfigDefaultPeriodMs(AppTaskId task_id)
{
  switch (task_id)
  {
  case kAppTaskManager:
    return AppTaskNormalizePeriod(g_app_task_config.manager_period_ms);
  case kAppTaskGimbal:
    return AppTaskNormalizePeriod(g_app_task_config.gimbal_period_ms);
  case kAppTaskChassis:
    return AppTaskNormalizePeriod(g_app_task_config.chassis_period_ms);
  case kAppTaskShoot:
    return AppTaskNormalizePeriod(g_app_task_config.shoot_period_ms);
  default:
    return 1U;
  }
}

static void AppTaskDelayUntil(uint32_t *next_wake_time, uint32_t period_ms)
{
  *next_wake_time += period_ms;
  if (osDelayUntil(*next_wake_time) != osOK)
  {
    (void)osDelay(1U);
    *next_wake_time = osKernelGetTickCount();
  }
}

/**
 * @brief 获取指定任务的归一化周期（ms）
 */
uint32_t AppTaskGetPeriodMs(AppTaskId task_id)
{
  if (!AppTaskIdValid(task_id))
  {
    return 1U;
  }
  uint32_t primask = BspEnterCritical();
  uint32_t period_ms = s_task_period_ms[task_id];
  BspExitCritical(primask);
  return period_ms > 0U ? period_ms : AppTaskConfigDefaultPeriodMs(task_id);
}

/**
 * @brief 获取指定任务的归一化周期（s）
 */
float AppTaskGetPeriodSec(AppTaskId task_id)
{
  return (float)AppTaskGetPeriodMs(task_id) * 0.001f;
}

/**
 * @brief 获取当前调用线程所属任务的周期（ms），未知线程返回 1ms
 */
uint32_t AppTaskGetCurrentPeriodMs(void)
{
  osThreadId_t self = osThreadGetId();
  if (self != NULL)
  {
    uint32_t primask = BspEnterCritical();
    for (uint32_t i = 0U; i < (uint32_t)kAppTaskCount; ++i)
    {
      if (s_task_thread_id[i] == self)
      {
        uint32_t period_ms = s_task_period_ms[i];
        BspExitCritical(primask);
        return period_ms > 0U ? period_ms
                              : AppTaskConfigDefaultPeriodMs((AppTaskId)i);
      }
    }
    BspExitCritical(primask);
  }
  return 1U;
}

/**
 * @brief 获取当前调用线程所属任务的周期（s）
 */
float AppTaskGetCurrentPeriodSec(void)
{
  return (float)AppTaskGetCurrentPeriodMs() * 0.001f;
}

/**
 * @brief 设置指定任务周期并自动触发该任务上所有已注册的周期回调
 */
void AppTaskSetPeriodMs(AppTaskId task_id, uint32_t period_ms)
{
  if (!AppTaskIdValid(task_id))
  {
    return;
  }

  uint32_t normalized = AppTaskNormalizePeriod(period_ms);

  uint32_t primask = BspEnterCritical();
  s_task_period_ms[task_id] = normalized;
  uint32_t count = s_task_binding_count;
  BspExitCritical(primask);

  for (uint32_t i = 0U; i < count; ++i)
  {
    AppTaskPeriodCallback cb = NULL;
    void *ctx = NULL;
    primask = BspEnterCritical();
    if (i < s_task_binding_count && s_task_bindings[i].task_id == task_id)
    {
      cb = s_task_bindings[i].callback;
      ctx = s_task_bindings[i].context;
    }
    BspExitCritical(primask);
    if (cb != NULL)
    {
      cb(ctx, normalized);
    }
  }
}

/**
 * @brief 订阅指定任务周期，登记后立即同步调用一次，后续任务周期变更时自动回调
 */
bool AppTaskBindPeriod(AppTaskId task_id, AppTaskPeriodCallback callback,
                       void *context)
{
  if (!AppTaskIdValid(task_id) || callback == NULL)
  {
    return false;
  }

  uint32_t primask = BspEnterCritical();
  for (uint32_t i = 0U; i < s_task_binding_count; ++i)
  {
    if (s_task_bindings[i].callback == callback &&
        s_task_bindings[i].context == context)
    {
      s_task_bindings[i].task_id = task_id;
      BspExitCritical(primask);
      callback(context, AppTaskGetPeriodMs(task_id));
      return true;
    }
  }
  if (s_task_binding_count >= kAppTaskMaxBindings)
  {
    BspExitCritical(primask);
    return false;
  }
  s_task_bindings[s_task_binding_count++] = (AppTaskBinding){
      .task_id = task_id,
      .callback = callback,
      .context = context,
  };
  BspExitCritical(primask);

  callback(context, AppTaskGetPeriodMs(task_id));
  return true;
}

/**
 * @brief 清空任务周期与订阅绑定表（主要用于主机单元测试隔离）
 */
void AppTaskResetBindings(void)
{
  uint32_t primask = BspEnterCritical();
  memset(s_task_period_ms, 0, sizeof(s_task_period_ms));
  memset(s_task_thread_id, 0, sizeof(s_task_thread_id));
  memset(s_task_bindings, 0, sizeof(s_task_bindings));
  s_task_binding_count = 0U;
  BspExitCritical(primask);
}

// 默认为空实现，Application层可覆盖。
__attribute__((weak)) uint32_t ManagerTaskInit(void)
{
  return 1U;
}
__attribute__((weak)) void ManagerTaskLoop(void)
{
}
__attribute__((weak)) uint32_t GimbalTaskInit(void)
{
  return 1U;
}
__attribute__((weak)) void GimbalTaskLoop(void)
{
}
__attribute__((weak)) uint32_t ChassisTaskInit(void)
{
  return 1U;
}
__attribute__((weak)) void ChassisTaskLoop(void)
{
}
__attribute__((weak)) uint32_t ShootTaskInit(void)
{
  return 1U;
}
__attribute__((weak)) void ShootTaskLoop(void)
{
}

/**
 * @brief Manager线程入口，覆盖 board_rtos.c 中的 weak 函数
 * @param argument 线程参数
 */
void StartManager(void *argument)
{
  (void)argument;
  s_task_thread_id[kAppTaskManager] = osThreadGetId();
  uint32_t period_ms = AppTaskNormalizePeriod(ManagerTaskInit());
  AppTaskSetPeriodMs(kAppTaskManager, period_ms);
  uint32_t next_wake_time = osKernelGetTickCount();
  for (;;)
  {
    ManagerTaskLoop();
    AppTaskDelayUntil(&next_wake_time, period_ms);
  }
}

/**
 * @brief Gimbal线程入口，覆盖 board_rtos.c 中的 weak 函数
 * @param argument 线程参数
 */
void StartGimbal(void *argument)
{
  (void)argument;
  s_task_thread_id[kAppTaskGimbal] = osThreadGetId();
  uint32_t period_ms = AppTaskNormalizePeriod(GimbalTaskInit());
  AppTaskSetPeriodMs(kAppTaskGimbal, period_ms);
  uint32_t next_wake_time = osKernelGetTickCount();
  for (;;)
  {
    GimbalTaskLoop();
    AppTaskDelayUntil(&next_wake_time, period_ms);
  }
}

/**
 * @brief Chassis线程入口，覆盖 board_rtos.c 中的 weak 函数
 * @param argument 线程参数
 */
void StartChassis(void *argument)
{
  (void)argument;
  s_task_thread_id[kAppTaskChassis] = osThreadGetId();
  uint32_t period_ms = AppTaskNormalizePeriod(ChassisTaskInit());
  AppTaskSetPeriodMs(kAppTaskChassis, period_ms);
  uint32_t next_wake_time = osKernelGetTickCount();
  for (;;)
  {
    ChassisTaskLoop();
    AppTaskDelayUntil(&next_wake_time, period_ms);
  }
}

/**
 * @brief Shoot线程入口，覆盖 board_rtos.c 中的 weak 函数
 * @param argument 线程参数
 */
void StartShoot(void *argument)
{
  (void)argument;
  s_task_thread_id[kAppTaskShoot] = osThreadGetId();
  uint32_t period_ms = AppTaskNormalizePeriod(ShootTaskInit());
  AppTaskSetPeriodMs(kAppTaskShoot, period_ms);
  // 须在Init完成后再采样起始时间，避免初始化耗时导致启动时osDelayUntil发生追赶
  uint32_t next_wake_time = osKernelGetTickCount();
  for (;;)
  {
    ShootTaskLoop();
    AppTaskDelayUntil(&next_wake_time, period_ms);
  }
}
