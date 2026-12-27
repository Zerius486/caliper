#include "bsp_uart.h"

#include <stdint.h>
#include <string.h>

#include "bsp_critical.h"
#include "stm32h7xx_hal.h"

// 纯原始 DMA 收发缓冲区结构体，单独放入 Non-Cacheable .dma_buffer (NOLOAD) 并按 32B 对齐
typedef struct
{
  uint8_t rx[kUartBufferSize] __attribute__((aligned(32)));
  uint8_t tx[kUartBufferSize] __attribute__((aligned(32)));
} UartDmaBuffer;

// 控制元数据保留在 .bss（启动清零、可被 D-Cache 缓存，避免混入 NOLOAD 段）
UartObject g_uart_object[kUartNbr] = {0};

static UartDmaBuffer s_uart_dma_buffers[kUartNbr]
    __attribute__((section(".dma_buffer"), aligned(32)));

static void UartBindBuffers(uint8_t index)
{
  g_uart_object[index].rx_buffer = s_uart_dma_buffers[index].rx;
  g_uart_object[index].tx_buffer = s_uart_dma_buffers[index].tx;
}

/**
 * @brief 获取已绑定UART句柄的对象实例索引
 * @param huart UART句柄
 * @return UART对象实例索引，0xFF表示未找到或无效
 */
uint8_t UartIndex(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return 0xFFU;
  }
  for (uint8_t i = 0U; i < (uint8_t)kUartNbr; ++i)
  {
    if (g_uart_object[i].huart == huart)
    {
      return i;
    }
  }
  return 0xFFU;
}

static uint8_t UartFindOrAllocIndex(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return 0xFFU;
  }
  uint32_t primask = BspEnterCritical();
  uint8_t empty_index = 0xFFU;
  for (uint8_t i = 0U; i < (uint8_t)kUartNbr; ++i)
  {
    if (g_uart_object[i].huart == huart)
    {
      BspExitCritical(primask);
      return i;
    }
    if (empty_index == 0xFFU && g_uart_object[i].huart == NULL)
    {
      empty_index = i;
    }
  }
  if (empty_index != 0xFFU)
  {
    g_uart_object[empty_index].huart = huart;
    UartBindBuffers(empty_index);
  }
  BspExitCritical(primask);
  return empty_index;
}

/**
 * @brief 判断是否为RS485电机总线串口（USART2/USART3）
 * @param huart UART句柄
 * @return true 为RS485串口; false 非RS485串口
 */
bool UartIsRs485(UART_HandleTypeDef *huart)
{
  return huart != NULL &&
         (huart->Instance == USART2 || huart->Instance == USART3);
}

/**
 * @brief 动态配置UART波特率（非RS485串口适用）
 * @param huart UART句柄
 * @param baudrate 目标波特率（bps）
 * @return true 配置成功; false 参数无效或HAL初始化失败
 */
bool UartSetBaudrate(UART_HandleTypeDef *huart, uint32_t baudrate)
{
  if (huart == NULL || baudrate == 0U)
  {
    return false;
  }
  if (huart->Init.BaudRate == baudrate)
  {
    return true;
  }

  uint8_t index = UartIndex(huart);
  if (index != 0xFFU)
  {
    g_uart_object[index].tx_submitting = 0U;
  }
  (void)HAL_UART_Abort(huart);
  huart->Init.BaudRate = baudrate;
  return HAL_UART_Init(huart) == HAL_OK;
}

static void UartStartRxDma(uint32_t index)
{
  UART_HandleTypeDef *huart = g_uart_object[index].huart;
  uint8_t *rx_buffer = g_uart_object[index].rx_buffer;
  if (huart == NULL || rx_buffer == NULL)
  {
    return;
  }

  g_uart_object[index].rx_old_pos = 0U;
  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                   UART_CLEAR_NEF | UART_CLEAR_PEF);
  if (HAL_UARTEx_ReceiveToIdle_DMA(huart, rx_buffer, kUartBufferSize) != HAL_OK)
  {
    (void)HAL_UART_AbortReceive(huart);
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                     UART_CLEAR_NEF | UART_CLEAR_PEF);
    (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, rx_buffer, kUartBufferSize);
  }
}

/**
 * @brief 初始化UART
 * @param huart UART句柄
 * @param callback 接收回调函数指针
 */
void UartInit(UART_HandleTypeDef *huart, UartRxCallback callback)
{
  uint32_t index = UartFindOrAllocIndex(huart);
  if (index == 0xFFU)
  {
    return;
  }

  memset(&g_uart_object[index], 0, sizeof(g_uart_object[index]));
  UartBindBuffers((uint8_t)index);
  g_uart_object[index].huart = huart;
  g_uart_object[index].callback = callback;
  UartStartRxDma(index);
}

/**
 * @brief 发送UART数据帧
 * @param huart UART句柄
 * @param tx_data 发送数据指针
 * @param tx_length 发送长度
 */
void UartTransmit(UART_HandleTypeDef *huart, uint8_t *tx_data,
                  uint16_t tx_length)
{
  (void)UartTransmitTry(huart, tx_data, tx_length);
}

/**
 * @brief 提交UART DMA发送
 * @param huart UART句柄
 * @param tx_data 发送数据指针
 * @param tx_length 发送长度
 * @return 是否成功提交
 */
bool UartTransmitTry(UART_HandleTypeDef *huart, uint8_t *tx_data,
                     uint16_t tx_length)
{
  uint32_t index = UartFindOrAllocIndex(huart);
  if (index == 0xFFU || tx_data == NULL || tx_length == 0U ||
      tx_length > kUartBufferSize || g_uart_object[index].tx_buffer == NULL)
  {
    return false;
  }

  // 仅在极短临界区内抢占发送槽位，将 memcpy 与 HAL_UART_Transmit_DMA 移出关中断窗口
  uint32_t primask = BspEnterCritical();
  bool ready = !g_uart_object[index].tx_submitting &&
               huart->gState == HAL_UART_STATE_READY &&
               huart->hdmatx != NULL &&
               huart->hdmatx->State == HAL_DMA_STATE_READY;
  if (!ready)
  {
    BspExitCritical(primask);
    return false;
  }
  g_uart_object[index].tx_submitting = 1U;
  BspExitCritical(primask);

  memcpy(g_uart_object[index].tx_buffer, tx_data, tx_length);
  __DMB();
  HAL_StatusTypeDef status =
      HAL_UART_Transmit_DMA(huart, g_uart_object[index].tx_buffer, tx_length);
  __DMB();
  g_uart_object[index].tx_submitting = 0U;
  return status == HAL_OK;
}

/**
 * @brief 检查UART DMA发送通道是否空闲
 * @param huart UART句柄
 * @return 是否可立即提交发送
 */
bool UartTransmitReady(UART_HandleTypeDef *huart)
{
  if (huart == NULL || huart->gState != HAL_UART_STATE_READY ||
      huart->hdmatx == NULL || huart->hdmatx->State != HAL_DMA_STATE_READY)
  {
    return false;
  }
  uint8_t index = UartFindOrAllocIndex(huart);
  return index != 0xFFU && !g_uart_object[index].tx_submitting;
}

/**
 * @brief HAL库 UART接收事件回调函数（Circular DMA环形增量读取）
 * @param huart UART句柄
 * @param rx_pos 当前DMA写入游标（0..kUartBufferSize）
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t rx_pos)
{
  uint32_t index = UartIndex(huart);
  if (index == 0xFFU || rx_pos > kUartBufferSize)
  {
    return;
  }

  uint16_t old_pos = g_uart_object[index].rx_old_pos;
  if (rx_pos == old_pos)
  {
    return;
  }

  UartRxCallback callback = g_uart_object[index].callback;
  uint8_t *rx_buf = g_uart_object[index].rx_buffer;
  if (rx_buf == NULL)
  {
    return;
  }

  if (rx_pos > old_pos)
  {
    uint16_t len = rx_pos - old_pos;
    g_uart_object[index].rx_old_pos =
        (rx_pos == kUartBufferSize) ? 0U : rx_pos;
    if (callback != NULL)
    {
      callback(&rx_buf[old_pos], len);
    }
  }
  else
  {
    uint16_t tail_len = kUartBufferSize - old_pos;
    g_uart_object[index].rx_old_pos = rx_pos;
    if (callback != NULL)
    {
      callback(&rx_buf[old_pos], tail_len);
      if (rx_pos > 0U)
      {
        callback(&rx_buf[0], rx_pos);
      }
    }
  }
}

/**
 * @brief HAL库 UART错误回调函数
 * @param huart UART句柄
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  uint32_t index = UartIndex(huart);
  if (index == 0xFFU || g_uart_object[index].huart == NULL)
  {
    return;
  }

  (void)HAL_UART_AbortReceive(huart);
  UartStartRxDma(index);
}
