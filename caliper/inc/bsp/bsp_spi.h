/**
 * @file bsp_spi.h
 * @brief CS 感知 SPI 总线封装（支持启动阻塞读写与运行期异步 DMA 事务，ISR 无阻塞 Abort）
 */

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kBspSpiMaxAsyncSize = 64U,
  };

  /**
 * @brief GPIO 片选引脚描述
 */
  typedef struct
  {
    GPIO_TypeDef *port;
    uint16_t pin;
  } BspGpioPin;

  /**
 * @brief SPI 异步 DMA 事务完成回调（在自动拉高 CS 并拷出 RX 后触发）
 */
  typedef void (*BspSpiDoneCallback)(bool ok, void *ctx);

  /**
 * @brief 注册并初始化 SPI 总线对象
 */
  bool BspSpiInit(SPI_HandleTypeDef *hspi);

  /**
 * @brief 阻塞全双工传输（自动管理 CS 拉低/拉高，适合上电寄存器自检与标定）
 */
  bool BspSpiTransferBlocking(SPI_HandleTypeDef *hspi, BspGpioPin cs, const uint8_t *tx,
                              uint8_t *rx, uint16_t len, uint32_t timeout_ms);

  /**
 * @brief 异步 DMA 全双工传输（自动拉低 CS，完成或出错时拉高 CS 并回调 done_cb）
 * @note 内部经 32 B 对齐的非缓存 .dma_buffer 中转，tx/rx 可位于任意内存区（含 DTCM/栈外静区）。
 *       rx 指针须在 done_cb 触发前保持有效（传 NULL 表示忽略接收数据）。
 */
  bool BspSpiTransferAsync(SPI_HandleTypeDef *hspi, BspGpioPin cs, const uint8_t *tx, uint8_t *rx,
                           uint16_t len, BspSpiDoneCallback done_cb, void *ctx);

  /**
 * @brief 查询 SPI 总线当前是否有未完成异步 DMA 事务
 */
  bool BspSpiIsBusy(const SPI_HandleTypeDef *hspi);

  /**
 * @brief 在任务上下文中执行 SPI 错误恢复（替代 ISR 内阻塞 HAL_SPI_Abort）
 */
  void BspSpiServiceRecovery(SPI_HandleTypeDef *hspi);

#ifdef __cplusplus
}
#endif

#endif // BSP_SPI_H
