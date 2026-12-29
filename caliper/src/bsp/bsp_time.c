#include "bsp_time.h"

#include <stddef.h>

#include "stm32h7xx_hal.h"

void BspTimeInit(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  __DSB();
  __ISB();
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();
}

uint32_t BspGetTickMs(void)
{
  return HAL_GetTick();
}

uint32_t BspGetCycles(void)
{
  return DWT->CYCCNT;
}

float BspCyclesToUs(uint32_t cycles)
{
  uint32_t core_hz = SystemCoreClock;
  if (core_hz == 0U)
  {
    return 0.0f;
  }
  return (float)cycles * (1.0e6f / (float)core_hz);
}

void BspProfileReset(BspProfile *profile)
{
  if (profile == NULL)
  {
    return;
  }
  profile->start_cycles = 0U;
  profile->last_cycles = 0U;
  profile->min_cycles = 0U;
  profile->max_cycles = 0U;
  profile->total_cycles = 0U;
  profile->count = 0U;
}

void BspProfileBegin(BspProfile *profile)
{
  if (profile == NULL)
  {
    return;
  }
  profile->start_cycles = DWT->CYCCNT;
}

uint32_t BspProfileEnd(BspProfile *profile)
{
  if (profile == NULL)
  {
    return 0U;
  }
  uint32_t elapsed = DWT->CYCCNT - profile->start_cycles;
  profile->last_cycles = elapsed;
  if (profile->count == 0U || elapsed < profile->min_cycles)
  {
    profile->min_cycles = elapsed;
  }
  if (elapsed > profile->max_cycles)
  {
    profile->max_cycles = elapsed;
  }
  profile->total_cycles += elapsed;
  if (profile->count < UINT32_MAX)
  {
    profile->count++;
  }
  return elapsed;
}
