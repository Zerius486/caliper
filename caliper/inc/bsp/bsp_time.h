/**
 * @file bsp_time.h
 * @brief DWT 硬件周期计时、毫秒/微秒时间源与代码块耗时统计
 */

#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief 代码块执行耗时统计对象（单位：CPU 周期）
 */
  typedef struct
  {
    uint32_t start_cycles;
    uint32_t last_cycles;
    uint32_t min_cycles;
    uint32_t max_cycles;
    uint64_t total_cycles;
    uint32_t count;
  } BspProfile;

  /**
 * @brief 初始化 DWT CYCCNT 周期计数器（带 DSB/ISB 屏障）
 */
  void BspTimeInit(void);

  /**
 * @brief 获取单调递增系统毫秒时间戳（ms）
 */
  uint32_t BspGetTickMs(void);

  /**
 * @brief 获取当前 DWT CPU 周期计数（480 MHz 下约 8.95 s 回绕一次）
 */
  uint32_t BspGetCycles(void);

  /**
 * @brief 将 CPU 周期差换算为微秒（us）
 */
  float BspCyclesToUs(uint32_t cycles);

  /**
 * @brief 复位耗时统计对象
 */
  void BspProfileReset(BspProfile *profile);

  /**
 * @brief 记录测量起点
 */
  void BspProfileBegin(BspProfile *profile);

  /**
 * @brief 记录测量终点并更新统计（返回本次耗时周期数）
 */
  uint32_t BspProfileEnd(BspProfile *profile);

#ifdef __cplusplus
}
#endif

#endif // BSP_TIME_H
