/**
 * @file bsp_uart.h
 * @brief Circular DMA UART 端口抽象（带上下文回调、防 IDLE 512B 重放与非阻塞错误自愈）
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kBspUartMaxTxSize = 512U,
  };

  typedef enum
  {
    kBspUart1 = 0U,
    kBspUart2 = 1U,
    kBspUart3 = 2U,
    kBspUart5 = 3U,
    kBspUart7 = 4U,
    kBspUart10 = 5U,
    kBspUartCount = 6U,
  } BspUartId;

  typedef struct BspUartPort BspUartPort;

  /**
 * @brief UART 增量接收回调（ISR 上下文，携带用户上下文指针）
 */
  typedef void (*BspUartRxCallback)(const uint8_t *data, uint16_t len, void *ctx);

  /**
 * @brief UART 端口诊断统计
 */
  typedef struct
  {
    uint32_t rx_bytes;
    uint32_t tx_frames;
    uint32_t tx_dropped;
    uint32_t err_ore_count;
    uint32_t err_frame_count;
    uint32_t err_dma_count;
  } BspUartStats;

  /**
 * @brief 初始化并启动指定 UART 端口的 Circular DMA 接收
 */
  BspUartPort *BspUartInit(BspUartId id, UART_HandleTypeDef *huart, BspUartRxCallback rx_cb,
                           void *ctx);

  /**
 * @brief 获取已初始化的 UART 端口对象
 */
  BspUartPort *BspUartGetPort(BspUartId id);

  /**
 * @brief 动态更换已初始化端口的接收回调与上下文
 */
  bool BspUartSetRxCallback(BspUartPort *port, BspUartRxCallback rx_cb, void *ctx);

  /**
 * @brief 通过硬件寄存器 CR3.DEM 查询端口是否为硬件 RS485 模式
 */
  bool BspUartIsRs485(const BspUartPort *port);

  /**
 * @brief 动态修改非 RS485 串口波特率并自动重启 Circular DMA 接收
 */
  bool BspUartSetBaudrate(BspUartPort *port, uint32_t baudrate);

  /**
 * @brief 非阻塞提交 DMA 发送（缩短临界区，仅拷贝期间占槽，不阻塞等待完成）
 */
  bool BspUartTransmitTry(BspUartPort *port, const uint8_t *tx_data, uint16_t tx_len);

  /**
 * @brief 纯只读查询端口当前是否可接受下一次发送（无副作用）
 */
  bool BspUartTransmitReady(const BspUartPort *port);

  /**
 * @brief 在任务上下文中执行非阻塞错误恢复（重启异常 RX/TX DMA，避免在 ISR 中阻塞 Abort）
 */
  void BspUartServiceRecovery(BspUartPort *port);

  /**
 * @brief 批量维护全部已初始化 UART 端口的错误恢复
 */
  void BspUartServiceAll(void);

  /**
 * @brief 读取端口统计快照
 */
  bool BspUartGetStats(const BspUartPort *port, BspUartStats *out);

#ifdef __cplusplus
}
#endif

#endif // BSP_UART_H
