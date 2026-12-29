#include "FreeRTOS.h"
#include "event_groups.h"
#include "task.h"

#include "app_config.h"
#include "app_task.h"

enum
{
  kSupervisorStackWords = 512U,
  kGimbalStackWords = 1024U,
  kChassisStackWords = 768U,
  kShootStackWords = 512U,
  kCommStackWords = 512U,
};

enum
{
  kTaskPriorityComm = tskIDLE_PRIORITY + 2U,
  kTaskPriorityChassis = tskIDLE_PRIORITY + 4U,
  kTaskPriorityShoot = tskIDLE_PRIORITY + 4U,
  kTaskPriorityGimbal = tskIDLE_PRIORITY + 6U,
  kTaskPrioritySupervisor = tskIDLE_PRIORITY + 8U,
};

static StackType_t s_supervisor_stack[kSupervisorStackWords]
    __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_supervisor_tcb __attribute__((section(".dtcmram"), aligned(8)));

static StackType_t s_gimbal_stack[kGimbalStackWords]
    __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_gimbal_tcb __attribute__((section(".dtcmram"), aligned(8)));

static StackType_t s_chassis_stack[kChassisStackWords]
    __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_chassis_tcb __attribute__((section(".dtcmram"), aligned(8)));

static StackType_t s_shoot_stack[kShootStackWords] __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_shoot_tcb __attribute__((section(".dtcmram"), aligned(8)));

static StackType_t s_comm_stack[kCommStackWords] __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_comm_tcb __attribute__((section(".dtcmram"), aligned(8)));

static StaticEventGroup_t s_startup_event_buf __attribute__((section(".dtcmram"), aligned(8)));

static TaskHandle_t s_task_handles[kAppTaskCount] = {NULL};
static EventGroupHandle_t s_startup_event = NULL;

void StartSupervisorTask(void *argument);
void StartGimbalTask(void *argument);
void StartChassisTask(void *argument);
void StartShootTask(void *argument);
void StartCommTask(void *argument);

TaskHandle_t BoardGetTaskHandle(AppTaskId id)
{
  if ((uint32_t)id >= (uint32_t)kAppTaskCount)
  {
    return NULL;
  }
  return s_task_handles[id];
}

EventGroupHandle_t BoardGetStartupEvent(void)
{
  return s_startup_event;
}

void BoardRtosInit(void)
{
  s_startup_event = xEventGroupCreateStatic(&s_startup_event_buf);
  configASSERT(s_startup_event != NULL);

  AppConfigInit();

  s_task_handles[kAppTaskSupervisor] =
      xTaskCreateStatic(StartSupervisorTask, "Supervisor", kSupervisorStackWords, NULL,
                        kTaskPrioritySupervisor, s_supervisor_stack, &s_supervisor_tcb);
  s_task_handles[kAppTaskGimbal] =
      xTaskCreateStatic(StartGimbalTask, "Gimbal", kGimbalStackWords, NULL, kTaskPriorityGimbal,
                        s_gimbal_stack, &s_gimbal_tcb);
  s_task_handles[kAppTaskChassis] =
      xTaskCreateStatic(StartChassisTask, "Chassis", kChassisStackWords, NULL, kTaskPriorityChassis,
                        s_chassis_stack, &s_chassis_tcb);
  s_task_handles[kAppTaskShoot] =
      xTaskCreateStatic(StartShootTask, "Shoot", kShootStackWords, NULL, kTaskPriorityShoot,
                        s_shoot_stack, &s_shoot_tcb);
  s_task_handles[kAppTaskComm] = xTaskCreateStatic(StartCommTask, "Comm", kCommStackWords, NULL,
                                                   kTaskPriorityComm, s_comm_stack, &s_comm_tcb);

  for (uint32_t i = 0U; i < (uint32_t)kAppTaskCount; ++i)
  {
    configASSERT(s_task_handles[i] != NULL);
  }
}
