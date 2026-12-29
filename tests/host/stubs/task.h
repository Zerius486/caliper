#ifndef INC_TASK_H
#define INC_TASK_H

#include "FreeRTOS.h"

typedef void *TaskHandle_t;

TickType_t xTaskGetTickCount(void);
BaseType_t xTaskDelayUntil(TickType_t *pxPreviousWakeTime, TickType_t xTimeIncrement);
uint32_t ulTaskNotifyTake(BaseType_t xClearCountOnExit, TickType_t xTicksToWait);
void vTaskNotifyGiveFromISR(TaskHandle_t xTaskToNotify, BaseType_t *pxHigherPriorityTaskWoken);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t xTask);

uint32_t HostGetTaskNotifyCount(void);

#endif // INC_TASK_H
