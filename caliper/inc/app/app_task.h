/**
 * @file app_task.h
 * @brief 原生 FreeRTOS 五任务调度框架、启动屏障同步、执行统计与心跳看门狗接口
 */

#ifndef APP_TASK_H
#define APP_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "event_groups.h"
#include "task.h"

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kAppTaskSupervisor = 0U,
    kAppTaskGimbal = 1U,
    kAppTaskChassis = 2U,
    kAppTaskShoot = 3U,
    kAppTaskComm = 4U,
    kAppTaskCount = 5U,
  } AppTaskId;

  enum
  {
    kAppStartupBitSupervisorReady = (1U << 0),
  };

  typedef struct
  {
    uint32_t period_ms;
    uint32_t heartbeat_count;
    uint32_t last_heartbeat_ms;
    uint32_t overrun_count;
    float last_exec_us;
    float max_exec_us;
    uint32_t stack_high_water_words;
    bool active;
  } AppTaskStats;

  /* ======================== 应用层可覆写弱钩子 ======================== */

  uint32_t SupervisorTaskInit(void);
  void SupervisorTaskLoop(void);
  uint32_t GimbalTaskInit(void);
  void GimbalTaskLoop(void);
  uint32_t ChassisTaskInit(void);
  void ChassisTaskLoop(void);
  uint32_t ShootTaskInit(void);
  void ShootTaskLoop(void);
  uint32_t CommTaskInit(void);
  void CommTaskLoop(void);

  /* ======================== 板级 RTOS 句柄访问 ======================== */

  TaskHandle_t BoardGetTaskHandle(AppTaskId id);
  EventGroupHandle_t BoardGetStartupEvent(void);

  /* ======================== FreeRTOS 任务入口 ======================== */

  void StartSupervisorTask(void *argument);
  void StartGimbalTask(void *argument);
  void StartChassisTask(void *argument);
  void StartShootTask(void *argument);
  void StartCommTask(void *argument);

  /* ======================== 周期、统计与事件通知接口 ======================== */

  uint32_t AppTaskGetPeriodMs(AppTaskId id);
  float AppTaskGetPeriodSec(AppTaskId id);
  void AppTaskSetPeriodMs(AppTaskId id, uint32_t period_ms);
  void AppTaskMarkActive(AppTaskId id, uint32_t now_ms);
  void AppTaskRecordStep(AppTaskId id, uint32_t start_cycles, uint32_t end_cycles, uint32_t now_ms,
                         bool overrun);
  bool AppTaskGetStats(AppTaskId id, AppTaskStats *out);
  bool AppTaskIsHeartbeatHealthy(AppTaskId id, uint32_t now_ms, uint32_t max_stale_ms);
  void AppTaskResetStats(void);

  /**
 * @brief 在 ISR 中唤醒低优先级通信解析任务（如裁判系统 UART RX DMA）
 */
  void AppTaskNotifyCommFromISR(void);

#ifdef __cplusplus
}
#endif

#endif // APP_TASK_H
