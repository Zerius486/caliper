#include "bsp_uart.h"

#include <stddef.h>
#include <string.h>

#include "bsp_critical.h"

enum
{
  kBspUartStdRxSize = 512U,
  kBspUartStdTxSize = 512U,
  kBspUart5RxSize = 128U, // UART5 专用于仅接收的 SBUS/DT7，省去无用 512 B TX 缓冲
};

// 仅原始 DMA 收发数组置于 Non-Cacheable RAM_D2（32 B 对齐），控制元数据保留在 .bss
static uint8_t s_uart1_rx[kBspUartStdRxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart1_tx[kBspUartStdTxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart2_rx[kBspUartStdRxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart2_tx[kBspUartStdTxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart3_rx[kBspUartStdRxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart3_tx[kBspUartStdTxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart5_rx[kBspUart5RxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart7_rx[kBspUartStdRxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart7_tx[kBspUartStdTxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart10_rx[kBspUartStdRxSize] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_uart10_tx[kBspUartStdTxSize] __attribute__((section(".dma_buffer"), aligned(32)));

struct BspUartPort
{
  UART_HandleTypeDef *huart;
  uint8_t *rx_buf;
  uint8_t *tx_buf;
  uint16_t rx_size;
  uint16_t tx_size;
  uint16_t rx_old_pos;
  volatile uint8_t tx_submitting;
  volatile bool rx_recovery_needed;
  volatile bool tx_recovery_needed;
  BspUartRxCallback rx_cb;
  void *rx_ctx;
  volatile uint32_t rx_bytes;
  volatile uint32_t tx_frames;
  volatile uint32_t tx_dropped;
  volatile uint32_t err_ore_count;
  volatile uint32_t err_frame_count;
  volatile uint32_t err_dma_count;
  bool initialized;
};

static struct BspUartPort s_uart_ports[kBspUartCount] = {0};

static void BspUartAssignBuffers(BspUartId id, struct BspUartPort *port)
{
  switch (id)
  {
  case kBspUart1:
    port->rx_buf = s_uart1_rx;
    port->tx_buf = s_uart1_tx;
    port->rx_size = kBspUartStdRxSize;
    port->tx_size = kBspUartStdTxSize;
    break;
  case kBspUart2:
    port->rx_buf = s_uart2_rx;
    port->tx_buf = s_uart2_tx;
    port->rx_size = kBspUartStdRxSize;
    port->tx_size = kBspUartStdTxSize;
    break;
  case kBspUart3:
    port->rx_buf = s_uart3_rx;
    port->tx_buf = s_uart3_tx;
    port->rx_size = kBspUartStdRxSize;
    port->tx_size = kBspUartStdTxSize;
    break;
  case kBspUart5:
    port->rx_buf = s_uart5_rx;
    port->tx_buf = NULL;
    port->rx_size = kBspUart5RxSize;
    port->tx_size = 0U;
    break;
  case kBspUart7:
    port->rx_buf = s_uart7_rx;
    port->tx_buf = s_uart7_tx;
    port->rx_size = kBspUartStdRxSize;
    port->tx_size = kBspUartStdTxSize;
    break;
  case kBspUart10:
    port->rx_buf = s_uart10_rx;
    port->tx_buf = s_uart10_tx;
    port->rx_size = kBspUartStdRxSize;
    port->tx_size = kBspUartStdTxSize;
    break;
  default:
    port->rx_buf = NULL;
    port->tx_buf = NULL;
    port->rx_size = 0U;
    port->tx_size = 0U;
    break;
  }
}

static struct BspUartPort *BspUartFindByHandle(const UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return NULL;
  }
  for (uint32_t i = 0U; i < (uint32_t)kBspUartCount; ++i)
  {
    if (s_uart_ports[i].initialized && s_uart_ports[i].huart == huart)
    {
      return &s_uart_ports[i];
    }
  }
  return NULL;
}

static bool BspUartStartRxDma(struct BspUartPort *port)
{
  if (port == NULL || port->huart == NULL || port->rx_buf == NULL || port->rx_size == 0U)
  {
    return false;
  }
  port->rx_old_pos = 0U;
  HAL_StatusTypeDef st = HAL_UARTEx_ReceiveToIdle_DMA(port->huart, port->rx_buf, port->rx_size);
  if (st != HAL_OK)
  {
    (void)HAL_UART_AbortReceive(port->huart);
    st = HAL_UARTEx_ReceiveToIdle_DMA(port->huart, port->rx_buf, port->rx_size);
  }
  return st == HAL_OK;
}

BspUartPort *BspUartInit(BspUartId id, UART_HandleTypeDef *huart, BspUartRxCallback rx_cb,
                         void *ctx)
{
  if ((uint32_t)id >= (uint32_t)kBspUartCount || huart == NULL)
  {
    return NULL;
  }

  struct BspUartPort *port = &s_uart_ports[id];

  // 先在任务上下文安全停止旧传输，避免在临界区外清零活跃端口槽
  if (port->initialized && port->huart != NULL)
  {
    (void)HAL_UART_Abort(port->huart);
  }

  uint32_t saved = BspEnterCritical();
  memset(port, 0, sizeof(*port));
  BspUartAssignBuffers(id, port);
  port->huart = huart;
  port->rx_cb = rx_cb;
  port->rx_ctx = ctx;
  port->initialized = true;
  BspExitCritical(saved);

  if (!BspUartStartRxDma(port))
  {
    port->rx_recovery_needed = true;
  }
  return port;
}

BspUartPort *BspUartGetPort(BspUartId id)
{
  if ((uint32_t)id >= (uint32_t)kBspUartCount)
  {
    return NULL;
  }
  return s_uart_ports[id].initialized ? &s_uart_ports[id] : NULL;
}

bool BspUartSetRxCallback(BspUartPort *port, BspUartRxCallback rx_cb, void *ctx)
{
  if (port == NULL || !port->initialized)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  port->rx_cb = rx_cb;
  port->rx_ctx = ctx;
  BspExitCritical(saved);
  return true;
}

bool BspUartIsRs485(const BspUartPort *port)
{
  if (port == NULL || !port->initialized || port->huart == NULL || port->huart->Instance == NULL)
  {
    return false;
  }
  return (port->huart->Instance->CR3 & USART_CR3_DEM) != 0U;
}

bool BspUartSetBaudrate(BspUartPort *port, uint32_t baudrate)
{
  if (port == NULL || !port->initialized || port->huart == NULL || baudrate == 0U)
  {
    return false;
  }
  if (BspUartIsRs485(port))
  {
    return false;
  }

  (void)HAL_UART_Abort(port->huart);

  uint32_t saved = BspEnterCritical();
  port->tx_submitting = 0U;
  port->rx_recovery_needed = false;
  port->tx_recovery_needed = false;
  BspExitCritical(saved);

  port->huart->Init.BaudRate = baudrate;
  if (HAL_UART_Init(port->huart) != HAL_OK)
  {
    return false;
  }

  return BspUartStartRxDma(port);
}

bool BspUartTransmitReady(const BspUartPort *port)
{
  if (port == NULL || !port->initialized || port->huart == NULL || port->tx_buf == NULL ||
      port->tx_size == 0U || port->tx_recovery_needed || port->tx_submitting != 0U)
  {
    return false;
  }
  if (port->huart->gState != HAL_UART_STATE_READY)
  {
    return false;
  }
  if (port->huart->hdmatx != NULL && port->huart->hdmatx->State != HAL_DMA_STATE_READY)
  {
    return false;
  }
  return true;
}

bool BspUartTransmitTry(BspUartPort *port, const uint8_t *tx_data, uint16_t tx_len)
{
  if (port == NULL || !port->initialized || port->huart == NULL || port->tx_buf == NULL ||
      tx_data == NULL || tx_len == 0U || tx_len > port->tx_size)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  if (port->tx_recovery_needed || port->tx_submitting != 0U ||
      port->huart->gState != HAL_UART_STATE_READY ||
      (port->huart->hdmatx != NULL && port->huart->hdmatx->State != HAL_DMA_STATE_READY))
  {
    port->tx_dropped++;
    BspExitCritical(saved);
    return false;
  }
  port->tx_submitting = 1U;
  BspExitCritical(saved);

  memcpy(port->tx_buf, tx_data, tx_len);
  HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(port->huart, port->tx_buf, tx_len);

  saved = BspEnterCritical();
  port->tx_submitting = 0U;
  if (status == HAL_OK)
  {
    port->tx_frames++;
  }
  else
  {
    port->tx_dropped++;
  }
  BspExitCritical(saved);
  return status == HAL_OK;
}

void BspUartServiceRecovery(BspUartPort *port)
{
  if (port == NULL || !port->initialized || port->huart == NULL)
  {
    return;
  }

  if (port->tx_recovery_needed)
  {
    (void)HAL_UART_AbortTransmit(port->huart);
    uint32_t saved = BspEnterCritical();
    port->tx_submitting = 0U;
    port->tx_recovery_needed = false;
    BspExitCritical(saved);
  }

  if (port->rx_recovery_needed)
  {
    (void)HAL_UART_AbortReceive(port->huart);
    if (BspUartStartRxDma(port))
    {
      port->rx_recovery_needed = false;
    }
  }
}

void BspUartServiceAll(void)
{
  for (uint32_t i = 0U; i < (uint32_t)kBspUartCount; ++i)
  {
    if (s_uart_ports[i].initialized)
    {
      BspUartServiceRecovery(&s_uart_ports[i]);
    }
  }
}

bool BspUartGetStats(const BspUartPort *port, BspUartStats *out)
{
  if (port == NULL || !port->initialized || out == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  out->rx_bytes = port->rx_bytes;
  out->tx_frames = port->tx_frames;
  out->tx_dropped = port->tx_dropped;
  out->err_ore_count = port->err_ore_count;
  out->err_frame_count = port->err_frame_count;
  out->err_dma_count = port->err_dma_count;
  BspExitCritical(saved);
  return true;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t rx_pos)
{
  struct BspUartPort *port = BspUartFindByHandle(huart);
  if (port == NULL || port->rx_buf == NULL || rx_pos > port->rx_size)
  {
    return;
  }

  // 修复 Circular DMA + IDLE 512 B 历史重放：
  // TC 刚将 rx_old_pos 归零后，紧随其后的 IDLE 传入 Size = rx_size（NDTR == rx_size）
  if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_IDLE && rx_pos == port->rx_size)
  {
    rx_pos = 0U;
  }

  uint16_t old_pos = port->rx_old_pos;
  if (rx_pos == old_pos)
  {
    return;
  }

  BspUartRxCallback cb = port->rx_cb;
  void *ctx = port->rx_ctx;
  uint8_t *rx_buf = port->rx_buf;

  if (rx_pos > old_pos)
  {
    uint16_t len = (uint16_t)(rx_pos - old_pos);
    port->rx_old_pos = (rx_pos == port->rx_size) ? 0U : rx_pos;
    port->rx_bytes += len;
    if (cb != NULL)
    {
      cb(&rx_buf[old_pos], len, ctx);
    }
  }
  else
  {
    uint16_t tail_len = (uint16_t)(port->rx_size - old_pos);
    port->rx_old_pos = rx_pos;
    port->rx_bytes += (uint32_t)tail_len + (uint32_t)rx_pos;
    if (cb != NULL)
    {
      cb(&rx_buf[old_pos], tail_len, ctx);
      if (rx_pos > 0U)
      {
        cb(&rx_buf[0], rx_pos, ctx);
      }
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  struct BspUartPort *port = BspUartFindByHandle(huart);
  if (port == NULL)
  {
    return;
  }

  uint32_t err = huart->ErrorCode;
  if ((err & HAL_UART_ERROR_ORE) != 0U)
  {
    port->err_ore_count++;
  }
  if ((err & (HAL_UART_ERROR_FE | HAL_UART_ERROR_NE | HAL_UART_ERROR_PE)) != 0U)
  {
    port->err_frame_count++;
  }
  if ((err & HAL_UART_ERROR_DMA) != 0U)
  {
    port->err_dma_count++;
  }

  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);

  // 严禁在 ISR 中调用阻塞 HAL_UART_AbortReceive，标记交由任务态 BspUartServiceRecovery 重启
  port->rx_recovery_needed = true;
  if ((err & HAL_UART_ERROR_DMA) != 0U ||
      (huart->hdmatx != NULL && huart->hdmatx->State != HAL_DMA_STATE_READY &&
       huart->gState == HAL_UART_STATE_READY))
  {
    port->tx_recovery_needed = true;
  }
}
