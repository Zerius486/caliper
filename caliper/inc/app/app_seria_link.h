/**
 * @file app_seria_link.h
 * @brief 轻量级 seria Custom Struct 双向通信复用层（无 RobotSystem 依赖）
 * @note
 * - 上行帧格式：0xAA 0x55 + 小端载荷 + CRC16-Modbus LE（末尾 2 字节）。
 * - 下行指令格式：10 B 定长（0xAA 0x55 + cmd + param_id + f32 LE + CRC16-Modbus LE）。
 */

#ifndef APP_SERIA_LINK_H
#define APP_SERIA_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_stream.h"
#include "bsp_uart.h"
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

enum
{
  kSeriaFrameHead0 = 0xAAU,
  kSeriaFrameHead1 = 0x55U,
  kSeriaDefaultBaudrate = 921600U,
  kSeriaRxStreamCapacity = 80U,
  kSeriaCmdQueueCapacity = 16U,
};

typedef enum
{
  kSeriaCmdSetParam = 0x01U, // 在线设置浮点参数
  kSeriaCmdAction = 0x02U,   // 触发一次性动作
} SeriaCmdType;

#pragma pack(push, 1)

typedef struct
{
  uint8_t head[2];  // 固定为 {0xAA, 0x55}
  uint8_t cmd;      // SeriaCmdType
  uint8_t param_id; // 参数或动作 ID
  float value;      // 小端 float32（动作指令可忽略）
  uint16_t crc16;   // CRC16-Modbus LE（覆盖前 8 字节）
} SeriaRxCommand;

#pragma pack(pop)

_Static_assert(sizeof(SeriaRxCommand) == 10U,
               "SeriaRxCommand size must be 10 bytes");

typedef struct
{
  uint32_t tx_frame_count;
  uint32_t tx_drop_count;
  uint32_t rx_frame_count;
  uint32_t rx_crc_error_count;
  uint32_t rx_queue_overflow_count;
} SeriaLinkStats;

typedef struct
{
  UART_HandleTypeDef *huart;
  uint8_t rx_stream_buf[kSeriaRxStreamCapacity];
  StreamBuffer rx_stream;
  bool rx_stream_inited;
  SeriaRxCommand cmd_queue[kSeriaCmdQueueCapacity];
  uint8_t cmd_head;
  uint8_t cmd_tail;
  uint8_t cmd_count;
  SeriaLinkStats stats;
} SeriaLink;

void SeriaLinkReset(SeriaLink *link);
bool SeriaLinkInit(SeriaLink *link, UART_HandleTypeDef *huart,
                   uint32_t baudrate, UartRxCallback rx_cb);
void SeriaLinkFeedBytes(SeriaLink *link, const uint8_t *data, uint16_t length);
bool SeriaLinkPollCommand(SeriaLink *link, SeriaRxCommand *out);
bool SeriaLinkSendFrame(SeriaLink *link, uint8_t *frame_buf,
                        uint16_t frame_len);
void SeriaLinkGetStats(const SeriaLink *link, SeriaLinkStats *out);

#ifdef __cplusplus
}
#endif

#endif // APP_SERIA_LINK_H
