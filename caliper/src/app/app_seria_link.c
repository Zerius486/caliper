#include "app_seria_link.h"

#include <stddef.h>
#include <string.h>

#include "alg_crc.h"
#include "bsp_critical.h"

static uint16_t ReadU16Le(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void WriteU16Le(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void EnqueueCommandLocked(SeriaLink *link, const SeriaRxCommand *cmd)
{
  if (link->cmd_count < (uint8_t)kSeriaCmdQueueCapacity)
  {
    link->cmd_queue[link->cmd_tail] = *cmd;
    link->cmd_tail =
        (uint8_t)((link->cmd_tail + 1U) % (uint8_t)kSeriaCmdQueueCapacity);
    link->cmd_count++;
  }
  else
  {
    link->stats.rx_queue_overflow_count++;
  }
}

void SeriaLinkReset(SeriaLink *link)
{
  if (link == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  link->huart = NULL;
  StreamBufferInit(&link->rx_stream, link->rx_stream_buf,
                   (uint16_t)kSeriaRxStreamCapacity);
  link->rx_stream_inited = true;
  link->cmd_head = 0U;
  link->cmd_tail = 0U;
  link->cmd_count = 0U;
  memset(link->cmd_queue, 0, sizeof(link->cmd_queue));
  memset(&link->stats, 0, sizeof(link->stats));
  BspExitCritical(primask);
}

bool SeriaLinkInit(SeriaLink *link, UART_HandleTypeDef *huart,
                   uint32_t baudrate, UartRxCallback rx_cb)
{
  if (link == NULL)
  {
    return false;
  }
  SeriaLinkReset(link);

  if (huart == NULL || UartIsRs485(huart))
  {
    return false;
  }

  link->huart = huart;
  if (baudrate > 0U && !UartSetBaudrate(huart, baudrate))
  {
    link->huart = NULL;
    return false;
  }
  UartInit(huart, rx_cb);
  return true;
}

void SeriaLinkFeedBytes(SeriaLink *link, const uint8_t *data, uint16_t length)
{
  if (link == NULL || data == NULL || length == 0U)
  {
    return;
  }

  uint32_t primask = BspEnterCritical();
  if (!link->rx_stream_inited)
  {
    StreamBufferInit(&link->rx_stream, link->rx_stream_buf,
                     (uint16_t)kSeriaRxStreamCapacity);
    link->rx_stream_inited = true;
  }

  StreamBufferAppend(&link->rx_stream, data, length);

  while (link->rx_stream.length >= (uint16_t)sizeof(SeriaRxCommand))
  {
    if (link->rx_stream.buffer[0] != (uint8_t)kSeriaFrameHead0 ||
        link->rx_stream.buffer[1] != (uint8_t)kSeriaFrameHead1)
    {
      StreamBufferConsume(&link->rx_stream, 1U);
      continue;
    }

    if (!CheckCrc16Modbus(link->rx_stream.buffer,
                          (uint16_t)sizeof(SeriaRxCommand)))
    {
      link->stats.rx_crc_error_count++;
      StreamBufferConsume(&link->rx_stream, 1U);
      continue;
    }

    SeriaRxCommand cmd;
    memcpy(&cmd, link->rx_stream.buffer, sizeof(cmd));
    StreamBufferConsume(&link->rx_stream, (uint16_t)sizeof(cmd));
    link->stats.rx_frame_count++;
    EnqueueCommandLocked(link, &cmd);
  }
  BspExitCritical(primask);
}

bool SeriaLinkPollCommand(SeriaLink *link, SeriaRxCommand *out)
{
  if (link == NULL || out == NULL)
  {
    return false;
  }
  uint32_t primask = BspEnterCritical();
  if (link->cmd_count == 0U)
  {
    BspExitCritical(primask);
    return false;
  }
  *out = link->cmd_queue[link->cmd_head];
  link->cmd_head =
      (uint8_t)((link->cmd_head + 1U) % (uint8_t)kSeriaCmdQueueCapacity);
  link->cmd_count--;
  BspExitCritical(primask);
  return true;
}

bool SeriaLinkSendFrame(SeriaLink *link, uint8_t *frame_buf,
                        uint16_t frame_len)
{
  if (link == NULL || link->huart == NULL || frame_buf == NULL ||
      frame_len < 4U)
  {
    return false;
  }

  frame_buf[0] = (uint8_t)kSeriaFrameHead0;
  frame_buf[1] = (uint8_t)kSeriaFrameHead1;
  uint16_t crc_offset = (uint16_t)(frame_len - 2U);
  uint16_t crc = GetCrc16Modbus(frame_buf, crc_offset);
  WriteU16Le(&frame_buf[crc_offset], crc);
  // 确保小端校验读取与主机端一致
  (void)ReadU16Le;

  bool sent = UartTransmitTry(link->huart, frame_buf, frame_len);
  uint32_t primask = BspEnterCritical();
  if (sent)
  {
    link->stats.tx_frame_count++;
  }
  else
  {
    link->stats.tx_drop_count++;
  }
  BspExitCritical(primask);
  return sent;
}

void SeriaLinkGetStats(const SeriaLink *link, SeriaLinkStats *out)
{
  if (link == NULL || out == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  *out = link->stats;
  BspExitCritical(primask);
}
