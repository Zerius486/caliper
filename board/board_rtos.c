#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "app_config.h"

osThreadId_t ManagerHandle;
const osThreadAttr_t Manager_attributes = {
  .name = "Manager",
  .stack_size = 512 * 4,
  .priority = (osPriority_t)osPriorityBelowNormal,
};

osThreadId_t GimbalHandle;
const osThreadAttr_t Gimbal_attributes = {
  .name = "Gimbal",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t)osPriorityAboveNormal,
};

osThreadId_t ChassisHandle;
const osThreadAttr_t Chassis_attributes = {
  .name = "Chassis",
  .stack_size = 512 * 4,
  .priority = (osPriority_t)osPriorityNormal,
};

osThreadId_t ShootHandle;
const osThreadAttr_t Shoot_attributes = {
  .name = "Shoot",
  .stack_size = 512 * 4,
  .priority = (osPriority_t)osPriorityNormal,
};

void StartManager(void *argument);
void StartGimbal(void *argument);
void StartChassis(void *argument);
void StartShoot(void *argument);

void BoardRtosInit(void)
{
  AppConfigInit();

  ManagerHandle = osThreadNew(StartManager, NULL, &Manager_attributes);
  GimbalHandle = osThreadNew(StartGimbal, NULL, &Gimbal_attributes);
  ChassisHandle = osThreadNew(StartChassis, NULL, &Chassis_attributes);
  ShootHandle = osThreadNew(StartShoot, NULL, &Shoot_attributes);
}

__attribute__((weak)) void StartManager(void *argument)
{
  (void)argument;
  for (;;)
  {
    osDelay(1);
  }
}

__attribute__((weak)) void StartGimbal(void *argument)
{
  (void)argument;
  for (;;)
  {
    osDelay(1);
  }
}

__attribute__((weak)) void StartChassis(void *argument)
{
  (void)argument;
  for (;;)
  {
    osDelay(1);
  }
}

__attribute__((weak)) void StartShoot(void *argument)
{
  (void)argument;
  for (;;)
  {
    osDelay(1);
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
