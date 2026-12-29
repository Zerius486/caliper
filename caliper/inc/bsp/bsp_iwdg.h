/**
 * @file bsp_iwdg.h
 * @brief STM32H7 独立硬件看门狗封装（Debug 模式下自动冻结）
 */

#ifndef BSP_IWDG_H
#define BSP_IWDG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief 启动 IWDG1 独立看门狗（LSI 约 32 kHz，支持 1..16384 ms，自动选择分频）
 * @param timeout_ms 看门狗超时时间（ms，1..16384）
 * @return true 启动成功; false 参数非法或 HAL 初始化失败
 */
  bool BspIwdgInit(uint32_t timeout_ms);

  /**
 * @brief 喂狗（刷新 IWDG1 计数器）
 */
  void BspIwdgFeed(void);

  /**
 * @brief 查询本次上电是否由 IWDG1 看门狗超时复位引起
 */
  bool BspIwdgWasReset(void);

#ifdef __cplusplus
}
#endif

#endif // BSP_IWDG_H
