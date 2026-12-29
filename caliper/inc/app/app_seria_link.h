/**
 * @file app_seria_link.h
 * @brief 轻量级 seria Custom Struct 双向通信复用层（基于 AlgRingBuf 与 BspUartPort）
 */

#ifndef APP_SERIA_LINK_H
#define APP_SERIA_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_ringbuf.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kSeriaFrameHead0 = 0xAAU,
    kSeriaFrameHead1 = 0x55U,
    kSeriaDefaultBaudrate = 921600U,
    kSeriaRxRingCapacity = 128U, // 必须为 2 的幂次
    kSeriaCmdQueueCapacity = 16U,
  };

  typedef enum
  {
    kSeriaCmdSetParam = 0x01U,
    kSeriaCmdAction = 0x02U,
  } SeriaCmdType;

#pragma pack(push, 1)

  typedef struct
  {
    uint8_t head[2];  // 固定为 {0xAA, 0x55}
    uint8_t cmd;      // SeriaCmdType
    uint8_t param_id; // 参数或动作 ID
    float value;      // 小端 float32
    uint16_t crc16;   // CRC16-Modbus LE
  } SeriaRxCommand;

#pragma pack(pop)

  _Static_assert(sizeof(SeriaRxCommand) == 10U, "SeriaRxCommand size must be 10 bytes");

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
    BspUartPort *port;
    uint8_t rx_ring_buf[kSeriaRxRingCapacity];
    AlgRingBuf rx_ring;
    bool initialized;
    SeriaRxCommand cmd_queue[kSeriaCmdQueueCapacity];
    uint8_t cmd_head;
    uint8_t cmd_tail;
    uint8_t cmd_count;
    SeriaLinkStats stats;
  } SeriaLink;

  void SeriaLinkReset(SeriaLink *link);
  bool SeriaLinkInit(SeriaLink *link, BspUartPort *port, uint32_t baudrate);
  void SeriaLinkFeedBytes(SeriaLink *link, const uint8_t *data, uint16_t length);
  bool SeriaLinkPollCommand(SeriaLink *link, SeriaRxCommand *out);
  bool SeriaLinkSendFrame(SeriaLink *link, uint8_t *frame_buf, uint16_t frame_len);
  void SeriaLinkGetStats(const SeriaLink *link, SeriaLinkStats *out);

#ifdef __cplusplus
}
#endif

#endif // APP_SERIA_LINK_H
