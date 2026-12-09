#ifndef APP_TASK_H
#define APP_TASK_H

#include <stdbool.h>
#include <stdint.h>

// FreeRTOS 周期任务标识枚举
typedef enum
{
  kAppTaskManager = 0,
  kAppTaskGimbal,
  kAppTaskChassis,
  kAppTaskShoot,
  kAppTaskCount,
} AppTaskId;

// 任务周期变更通用回调（context 为绑定对象指针，period_ms 为归一化周期）
typedef void (*AppTaskPeriodCallback)(void *context, uint32_t period_ms);

// FreeRTOS任务空入口，可在同名非weak函数中重写。
uint32_t ManagerTaskInit(void);
void ManagerTaskLoop(void);
uint32_t GimbalTaskInit(void);
void GimbalTaskLoop(void);
uint32_t ChassisTaskInit(void);
void ChassisTaskLoop(void);
uint32_t ShootTaskInit(void);
void ShootTaskLoop(void);

// 任务周期查询与通用周期订阅接口
uint32_t AppTaskGetPeriodMs(AppTaskId task_id);
float AppTaskGetPeriodSec(AppTaskId task_id);
uint32_t AppTaskGetCurrentPeriodMs(void);
float AppTaskGetCurrentPeriodSec(void);
void AppTaskSetPeriodMs(AppTaskId task_id, uint32_t period_ms);
bool AppTaskBindPeriod(AppTaskId task_id, AppTaskPeriodCallback callback,
                       void *context);
void AppTaskResetBindings(void);

#endif // APP_TASK_H
