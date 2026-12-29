/**
 * @file bsp_critical.h
 * @brief 基于 BASEPRI 的可嵌套短临界区与无锁 Seqlock 并发原语
 */

#ifndef BSP_CRITICAL_H
#define BSP_CRITICAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief 临界区屏蔽阈值的原始 BASEPRI 值（对齐 FreeRTOS configMAX_SYSCALL_INTERRUPT_PRIORITY = 5）
 * @note STM32H7 使用高 4 位 NVIC 优先级，priority 5 左移 4 位为 0x50。
 *       高于 priority 5（数值 0..4，如 TIM6 prio 4）的硬实时中断不会被延迟。
 */
  enum
  {
    kBspCriticalBasepri = (5U << 4U),
  };

  /**
 * @brief 进入可嵌套 BASEPRI 短临界区
 * @return 进入前的 BASEPRI 寄存值，须原样传给 BspExitCritical()
 */
  static inline uint32_t BspEnterCritical(void)
  {
    uint32_t saved = __get_BASEPRI();
    if (saved == 0U || saved > (uint32_t)kBspCriticalBasepri)
    {
      __set_BASEPRI((uint32_t)kBspCriticalBasepri);
    }
    __asm volatile("" ::: "memory");
    return saved;
  }

  /**
 * @brief 退出可嵌套 BASEPRI 短临界区并恢复先前屏蔽级别
 * @param saved_basepri 由配对 BspEnterCritical() 返回的值
 */
  static inline void BspExitCritical(uint32_t saved_basepri)
  {
    __asm volatile("" ::: "memory");
    __set_BASEPRI(saved_basepri);
  }

  /**
 * @brief 单写者-多读者无锁顺序锁（Seqlock），适用于高频传感器/电机只读快照
 * @note 写者必须串行（如单一 ISR 或单任务），读者零关中断即可保证原子一致读取。
 */
  typedef struct
  {
    volatile uint32_t seq;
  } BspSeqlock;

  static inline void BspSeqlockInit(BspSeqlock *lock)
  {
    if (lock != NULL)
    {
      lock->seq = 0U;
    }
  }

  /**
 * @brief 写者开始更新受保护数据（seq 置为奇数）
 */
  static inline void BspSeqlockWriteBegin(BspSeqlock *lock)
  {
    lock->seq = lock->seq + 1U;
    __DMB();
  }

  /**
 * @brief 写者结束更新受保护数据（seq 置为偶数）
 */
  static inline void BspSeqlockWriteEnd(BspSeqlock *lock)
  {
    __DMB();
    lock->seq = lock->seq + 1U;
  }

  /**
 * @brief 读者开始尝试读取，等待写者完成（获取偶数版本号）
 * @return 读取起始版本号，须传给 BspSeqlockReadRetry()
 */
  static inline uint32_t BspSeqlockReadBegin(const BspSeqlock *lock)
  {
    uint32_t seq;
    do
    {
      seq = lock->seq;
    } while ((seq & 1U) != 0U);
    __DMB();
    return seq;
  }

  /**
 * @brief 检查读取期间是否发生写者并发修改
 * @return true 发生并发写入需重试; false 本次读取原子一致
 */
  static inline bool BspSeqlockReadRetry(const BspSeqlock *lock, uint32_t start_seq)
  {
    __DMB();
    return lock->seq != start_seq;
  }

#ifdef __cplusplus
}
#endif

#endif // BSP_CRITICAL_H
