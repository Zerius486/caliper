#ifndef CMSIS_OS2_H
#define CMSIS_OS2_H

#include <stddef.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

typedef void *osThreadId_t;

enum
{
  osOK = 0,
};

typedef enum
{
  osKernelInactive = 0,
  osKernelReady = 1,
  osKernelRunning = 2,
} osKernelState_t;

static inline osKernelState_t osKernelGetState(void)
{
  return osKernelRunning;
}

static inline uint32_t osKernelGetTickCount(void)
{
  return HAL_GetTick();
}

static inline int32_t osDelay(uint32_t ticks)
{
  HAL_Delay(ticks);
  return osOK;
}

static inline int32_t osDelayUntil(uint32_t ticks)
{
  uint32_t now = HAL_GetTick();
  if ((int32_t)(ticks - now) > 0)
  {
    HAL_Delay(ticks - now);
  }
  return osOK;
}

static inline osThreadId_t osThreadGetId(void)
{
  return NULL;
}

#endif // CMSIS_OS2_H
