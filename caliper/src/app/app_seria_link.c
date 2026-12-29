#include "app_seria_link.h"

#include <stddef.h>
#include <string.h>

#include "alg_crc.h"
#include "bsp_critical.h"

static void SeriaUartRxThunk(const uint8_t *data, uint16_t len, void *ctx)
{
  SeriaLinkFeedBytes((SeriaLink *)ctx, data, len);
}

static void WriteU16Le(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

void SeriaLinkReset(SeriaLink *link)
{
  if (link == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  link->port = NULL;
  (void)AlgRingBufInit(&link->rx_ring, link->rx_ring_buf, (uint32_t)sizeof(link->rx_ring_buf));
  link->initialized = true;
  link->cmd_head = 0U;
  link->cmd_tail = 0U;
  link->cmd_count = 0U;
  memset(link->cmd_queue, 0, sizeof(link->cmd_queue));
  memset(&link->stats, 0, sizeof(link->stats));
  BspExitCritical(saved);
}

bool SeriaLinkInit(SeriaLink *link, BspUartPort *port, uint32_t baudrate)
{
  if (link == NULL)
  {
    return false;
  }
  SeriaLinkReset(link);

  if (port == NULL || BspUartIsRs485(port))
  {
    return false;
  }
  if (baudrate > 0U && !BspUartSetBaudrate(port, baudrate))
  {
    return false;
  }
  if (!BspUartSetRxCallback(port, SeriaUartRxThunk, link))
  {
    return false;
  }
  link->port = port;
  return true;
}

void SeriaLinkFeedBytes(SeriaLink *link, const uint8_t *data, uint16_t length)
{
  if (link == NULL || data == NULL || length == 0U)
  {
    return;
  }
  if (!link->initialized)
  {
    (void)AlgRingBufInit(&link->rx_ring, link->rx_ring_buf, (uint32_t)sizeof(link->rx_ring_buf));
    link->initialized = true;
  }

  (void)AlgRingBufWrite(&link->rx_ring, data, length);

  uint8_t raw[sizeof(SeriaRxCommand)];
  while (AlgRingBufReadable(&link->rx_ring) >= sizeof(SeriaRxCommand))
  {
    uint8_t h0 = 0U;
    uint8_t h1 = 0U;
    (void)AlgRingBufPeekByte(&link->rx_ring, 0U, &h0);
    (void)AlgRingBufPeekByte(&link->rx_ring, 1U, &h1);
    if (h0 != (uint8_t)kSeriaFrameHead0 || h1 != (uint8_t)kSeriaFrameHead1)
    {
      AlgRingBufSkip(&link->rx_ring, 1U);
      continue;
    }

    (void)AlgRingBufPeek(&link->rx_ring, 0U, raw, (uint32_t)sizeof(raw));
    if (!CheckCrc16Modbus(raw, (uint16_t)sizeof(raw)))
    {
      uint32_t saved = BspEnterCritical();
      link->stats.rx_crc_error_count++;
      BspExitCritical(saved);
      AlgRingBufSkip(&link->rx_ring, 1U);
      continue;
    }

    SeriaRxCommand cmd;
    memcpy(&cmd, raw, sizeof(cmd));
    AlgRingBufSkip(&link->rx_ring, (uint32_t)sizeof(raw));

    uint32_t saved = BspEnterCritical();
    link->stats.rx_frame_count++;
    if (link->cmd_count < (uint8_t)kSeriaCmdQueueCapacity)
    {
      link->cmd_queue[link->cmd_tail] = cmd;
      link->cmd_tail = (uint8_t)((link->cmd_tail + 1U) % (uint8_t)kSeriaCmdQueueCapacity);
      link->cmd_count++;
    }
    else
    {
      link->stats.rx_queue_overflow_count++;
    }
    BspExitCritical(saved);
  }
}

bool SeriaLinkPollCommand(SeriaLink *link, SeriaRxCommand *out)
{
  if (link == NULL || out == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  if (link->cmd_count == 0U)
  {
    BspExitCritical(saved);
    return false;
  }
  *out = link->cmd_queue[link->cmd_head];
  link->cmd_head = (uint8_t)((link->cmd_head + 1U) % (uint8_t)kSeriaCmdQueueCapacity);
  link->cmd_count--;
  BspExitCritical(saved);
  return true;
}

bool SeriaLinkSendFrame(SeriaLink *link, uint8_t *frame_buf, uint16_t frame_len)
{
  if (link == NULL || link->port == NULL || frame_buf == NULL || frame_len < 4U ||
      frame_len > kBspUartMaxTxSize)
  {
    return false;
  }

  frame_buf[0] = (uint8_t)kSeriaFrameHead0;
  frame_buf[1] = (uint8_t)kSeriaFrameHead1;
  uint16_t crc_offset = (uint16_t)(frame_len - 2U);
  uint16_t crc = GetCrc16Modbus(frame_buf, crc_offset);
  WriteU16Le(&frame_buf[crc_offset], crc);

  bool sent = BspUartTransmitTry(link->port, frame_buf, frame_len);
  uint32_t saved = BspEnterCritical();
  if (sent)
  {
    link->stats.tx_frame_count++;
  }
  else
  {
    link->stats.tx_drop_count++;
  }
  BspExitCritical(saved);
  return sent;
}

void SeriaLinkGetStats(const SeriaLink *link, SeriaLinkStats *out)
{
  if (link == NULL || out == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  *out = link->stats;
  BspExitCritical(saved);
}
