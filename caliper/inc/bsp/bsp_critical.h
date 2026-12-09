#ifndef BSP_CRITICAL_H
#define BSP_CRITICAL_H

#include <stdint.h>

#include "stm32h7xx_hal.h"

/**
 * @brief 进入临界区（保存当前 PRIMASK 并屏蔽可屏蔽中断）
 */
static inline uint32_t BspEnterCritical(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

/**
 * @brief 退出临界区（按保存的 PRIMASK 决定是否恢复中断）
 */
static inline void BspExitCritical(uint32_t primask)
{
  if (primask == 0U)
  {
    __enable_irq();
  }
}

#endif // BSP_CRITICAL_H
