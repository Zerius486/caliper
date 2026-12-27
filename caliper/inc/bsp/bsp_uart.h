#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

// UART缓冲区大小和外设数量
enum
{
  kUartBufferSize = 512,
  kUartNbr = 6,
};

// UART接收回调函数指针
typedef void (*UartRxCallback)(uint8_t *rx_buffer, uint16_t rx_length);

// UART对象控制元数据结构体（存放于 .bss，DMA 原始收发缓冲独立置于 .dma_buffer）
typedef struct
{
  uint8_t *rx_buffer;             // 指向 .dma_buffer 环形接收缓冲区（32B 对齐）
  uint8_t *tx_buffer;             // 指向 .dma_buffer 发送缓冲区（32B 对齐）
  UART_HandleTypeDef *huart;      // UART句柄
  uint16_t rx_old_pos;            // 环形接收缓冲区已读取游标
  volatile uint8_t tx_submitting; // 发送缓冲占槽标志（缩小关中断窗口）
  UartRxCallback callback;        // 接收回调函数指针
} UartObject;

extern UartObject g_uart_object[kUartNbr];

uint8_t UartIndex(UART_HandleTypeDef *huart);
bool UartIsRs485(UART_HandleTypeDef *huart);
bool UartSetBaudrate(UART_HandleTypeDef *huart, uint32_t baudrate);
void UartInit(UART_HandleTypeDef *huart, UartRxCallback callback);
void UartTransmit(UART_HandleTypeDef *huart, uint8_t *tx_data,
                  uint16_t tx_length);
bool UartTransmitTry(UART_HandleTypeDef *huart, uint8_t *tx_data,
                     uint16_t tx_length);
bool UartTransmitReady(UART_HandleTypeDef *huart);

#endif // BSP_UART_H
