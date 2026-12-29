#include "bsp_iwdg.h"

#include <stddef.h>

#include "bsp_board.h"
#include "stm32h7xx_hal.h"

static IWDG_HandleTypeDef s_hiwdg1 = {0};

bool BspIwdgInit(uint32_t timeout_ms)
{
  if (timeout_ms == 0U || timeout_ms > 16384U)
  {
    return false;
  }

  // LSI 约 32 kHz：按超时区间选择分频，避免静默截断
  uint32_t prescaler = IWDG_PRESCALER_32;
  uint32_t ticks_per_ms_div = 1U;
  if (timeout_ms <= 4096U)
  {
    prescaler = IWDG_PRESCALER_32;
    ticks_per_ms_div = 1U;
  }
  else if (timeout_ms <= 8192U)
  {
    prescaler = IWDG_PRESCALER_64;
    ticks_per_ms_div = 2U;
  }
  else
  {
    prescaler = IWDG_PRESCALER_128;
    ticks_per_ms_div = 4U;
  }

  uint32_t reload = (timeout_ms + ticks_per_ms_div - 1U) / ticks_per_ms_div;
  if (reload > 0U)
  {
    reload -= 1U;
  }
  if (reload > 0x0FFFU)
  {
    reload = 0x0FFFU;
  }

#if defined(DEBUG)
  // Debug 构建下由 CMake 显式定义 DEBUG=1，SWD 断点暂停内核时冻结 IWDG1
  __HAL_DBGMCU_FREEZE_IWDG1();
#endif

  s_hiwdg1.Instance = IWDG1;
  s_hiwdg1.Init.Prescaler = prescaler;
  s_hiwdg1.Init.Window = IWDG_WINDOW_DISABLE;
  s_hiwdg1.Init.Reload = reload;

  if (HAL_IWDG_Init(&s_hiwdg1) != HAL_OK)
  {
    s_hiwdg1.Instance = NULL;
    return false;
  }
  return true;
}

void BspIwdgFeed(void)
{
  if (s_hiwdg1.Instance == IWDG1)
  {
    (void)HAL_IWDG_Refresh(&s_hiwdg1);
  }
}

bool BspIwdgWasReset(void)
{
  return (BspBoardGetBootResetFlags() & RCC_RSR_IWDG1RSTF) != 0U;
}
