#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_crc.h"
#include "app_seria_link.h"
#include "stm32h7xx_hal.h"

static void PackCmd(uint8_t cmd, uint8_t param_id, float value, uint8_t out[10])
{
  out[0] = (uint8_t)kSeriaFrameHead0;
  out[1] = (uint8_t)kSeriaFrameHead1;
  out[2] = cmd;
  out[3] = param_id;
  memcpy(&out[4], &value, sizeof(float));
  uint16_t crc = GetCrc16Modbus(out, 8U);
  out[8] = (uint8_t)(crc & 0xFFU);
  out[9] = (uint8_t)((crc >> 8) & 0xFFU);
}

int main(void)
{
  HostResetEnv();

  SeriaLink link;
  UART_HandleTypeDef rs485_uart = {.Instance = 2U};
  UART_HandleTypeDef dbg_uart = {.Instance = 7U};

  /* Reject NULL and RS485 ports */
  assert(!SeriaLinkInit(NULL, &dbg_uart, 921600U, NULL));
  assert(!SeriaLinkInit(&link, NULL, 921600U, NULL));
  assert(!SeriaLinkInit(&link, &rs485_uart, 921600U, NULL));

  assert(SeriaLinkInit(&link, &dbg_uart, 921600U, NULL));

  /* Leading garbage + fragmented valid command */
  uint8_t raw1[10];
  PackCmd((uint8_t)kSeriaCmdSetParam, 0x05U, 1.25f, raw1);
  uint8_t garbage[3] = {0x11U, 0xAAU, 0x22U};
  SeriaLinkFeedBytes(&link, garbage, 3U);
  SeriaLinkFeedBytes(&link, raw1, 4U);
  SeriaRxCommand rx;
  assert(!SeriaLinkPollCommand(&link, &rx));
  SeriaLinkFeedBytes(&link, &raw1[4], 6U);
  assert(SeriaLinkPollCommand(&link, &rx));
  assert(rx.cmd == (uint8_t)kSeriaCmdSetParam);
  assert(rx.param_id == 0x05U);
  assert(fabsf(rx.value - 1.25f) <= 1e-6f);
  assert(!SeriaLinkPollCommand(&link, &rx));

  /* Corrupted CRC rejected and counted */
  uint8_t bad[10];
  PackCmd((uint8_t)kSeriaCmdAction, 0x01U, 0.0f, bad);
  bad[9] ^= 0xFFU;
  SeriaLinkFeedBytes(&link, bad, 10U);
  assert(!SeriaLinkPollCommand(&link, &rx));

  /* Back-to-back commands + queue overflow counter */
  uint8_t batch[20];
  PackCmd((uint8_t)kSeriaCmdAction, 0x02U, 0.0f, &batch[0]);
  PackCmd((uint8_t)kSeriaCmdAction, 0x03U, 0.0f, &batch[10]);
  SeriaLinkFeedBytes(&link, batch, 20U);
  assert(SeriaLinkPollCommand(&link, &rx) && rx.param_id == 0x02U);
  assert(SeriaLinkPollCommand(&link, &rx) && rx.param_id == 0x03U);

  for (int i = 0; i < (int)kSeriaCmdQueueCapacity + 3; ++i)
  {
    uint8_t cmd_buf[10];
    PackCmd((uint8_t)kSeriaCmdAction, (uint8_t)i, 0.0f, cmd_buf);
    SeriaLinkFeedBytes(&link, cmd_buf, 10U);
  }
  SeriaLinkStats stats;
  SeriaLinkGetStats(&link, &stats);
  assert(stats.rx_crc_error_count == 1U);
  assert(stats.rx_queue_overflow_count == 3U);

  /* Outgoing frame sets header and CRC16-Modbus LE */
  uint8_t tx_frame[12] = {0};
  uint32_t payload_t = 0x12345678U;
  float payload_v = 3.5f;
  memcpy(&tx_frame[2], &payload_t, 4U);
  memcpy(&tx_frame[6], &payload_v, 4U);
  assert(SeriaLinkSendFrame(&link, tx_frame, 12U));

  const uint8_t *last_tx = NULL;
  uint16_t last_len = 0U;
  HostGetLastUartTx(&last_tx, &last_len);
  assert(last_len == 12U);
  assert(last_tx[0] == 0xAAU && last_tx[1] == 0x55U);
  assert(CheckCrc16Modbus(last_tx, last_len));

  SeriaLinkGetStats(&link, &stats);
  assert(stats.tx_frame_count == 1U);
  assert(stats.tx_drop_count == 0U);
  return 0;
}
