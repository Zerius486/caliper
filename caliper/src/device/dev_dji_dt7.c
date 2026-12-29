#include "dev_dji_dt7.h"

#include <stddef.h>
#include <string.h>

#include "bsp_time.h"

enum
{
  kDt7InterFrameGapMs = 5U,
};

static bool Dt7ChannelValid(uint16_t raw)
{
  return (raw >= (uint16_t)kDt7ChValueMin) && (raw <= (uint16_t)kDt7ChValueMax);
}

static bool Dt7SwitchValid(uint8_t sw)
{
  return (sw == (uint8_t)kDt7SwUp) || (sw == (uint8_t)kDt7SwMid) || (sw == (uint8_t)kDt7SwDown);
}

static void Dt7GuardOfflineHook(void *device_ptr)
{
  Dt7Receiver *rc = (Dt7Receiver *)device_ptr;
  if (rc == NULL)
  {
    return;
  }
  BspSeqlockWriteBegin(&rc->seq);
  memset(&rc->rocker, 0, sizeof(rc->rocker));
  memset(&rc->mouse, 0, sizeof(rc->mouse));
  rc->key_mask = 0U;
  BspSeqlockWriteEnd(&rc->seq);
}

static const PeripheralOps s_dt7_peripheral_ops = {
    .on_disable = Dt7GuardOfflineHook,
    .on_offline = Dt7GuardOfflineHook,
    .on_resync = NULL,
    .on_reconnect_probe = NULL,
};

static void Dt7ParseFrame(Dt7Receiver *rc, const uint8_t frame[kDt7FrameLength], uint32_t now_ms)
{
  uint16_t raw_ch0 = ((uint16_t)frame[0] | ((uint16_t)frame[1] << 8U)) & 0x07FFU;
  uint16_t raw_ch1 = (((uint16_t)frame[1] >> 3U) | ((uint16_t)frame[2] << 5U)) & 0x07FFU;
  uint16_t raw_ch2 =
      (((uint16_t)frame[2] >> 6U) | ((uint16_t)frame[3] << 2U) | ((uint16_t)frame[4] << 10U)) &
      0x07FFU;
  uint16_t raw_ch3 = (((uint16_t)frame[4] >> 1U) | ((uint16_t)frame[5] << 7U)) & 0x07FFU;
  uint8_t sw1 = (uint8_t)(((frame[5] >> 4U) & 0x0CU) >> 2U);
  uint8_t sw2 = (uint8_t)((frame[5] >> 4U) & 0x03U);
  uint16_t raw_wheel = ((uint16_t)frame[16] | ((uint16_t)frame[17] << 8U)) & 0x07FFU;

  // 严格校验通道、拨杆与鼠标按键 0/1 范围，过滤乱码帧
  if (!Dt7ChannelValid(raw_ch0) || !Dt7ChannelValid(raw_ch1) || !Dt7ChannelValid(raw_ch2) ||
      !Dt7ChannelValid(raw_ch3) || !Dt7SwitchValid(sw1) || !Dt7SwitchValid(sw2) ||
      (raw_wheel != 0U && !Dt7ChannelValid(raw_wheel)) || frame[12] > 1U || frame[13] > 1U)
  {
    return;
  }

  Dt7Rocker rocker;
  rocker.ch0 = (int16_t)((int32_t)raw_ch0 - (int32_t)kDt7ChValueOffset);
  rocker.ch1 = (int16_t)((int32_t)raw_ch1 - (int32_t)kDt7ChValueOffset);
  rocker.ch2 = (int16_t)((int32_t)raw_ch2 - (int32_t)kDt7ChValueOffset);
  rocker.ch3 = (int16_t)((int32_t)raw_ch3 - (int32_t)kDt7ChValueOffset);
  rocker.wheel = (raw_wheel == 0U) ? 0 : (int16_t)((int32_t)raw_wheel - (int32_t)kDt7ChValueOffset);
  rocker.sw1 = sw1;
  rocker.sw2 = sw2;

  Dt7Mouse mouse;
  mouse.x = (int16_t)((uint16_t)frame[6] | ((uint16_t)frame[7] << 8U));
  mouse.y = (int16_t)((uint16_t)frame[8] | ((uint16_t)frame[9] << 8U));
  mouse.z = (int16_t)((uint16_t)frame[10] | ((uint16_t)frame[11] << 8U));
  mouse.l = frame[12];
  mouse.r = frame[13];

  uint16_t key_mask = (uint16_t)((uint16_t)frame[14] | ((uint16_t)frame[15] << 8U));

  PeripheralGuardFeed(&rc->guard, now_ms);
  if (!PeripheralManagerIsEmergencyStopped())
  {
    (void)PeripheralGuardConfirmEnabled(&rc->guard);
  }

  BspSeqlockWriteBegin(&rc->seq);
  rc->rocker = rocker;
  rc->mouse = mouse;
  rc->key_mask = key_mask;
  rc->last_update_tick = now_ms;
  rc->frame_count++;
  BspSeqlockWriteEnd(&rc->seq);
}

static void Dt7UartRxTrampoline(const uint8_t *data, uint16_t len, void *ctx)
{
  Dt7Receiver *rc = (Dt7Receiver *)ctx;
  if (rc == NULL)
  {
    return;
  }
  Dt7FeedBytes(rc, data, len, BspGetTickMs());
}

bool Dt7Init(Dt7Receiver *rc, const Dt7Config *cfg)
{
  if (rc == NULL || cfg == NULL)
  {
    return false;
  }

  memset(rc, 0, sizeof(*rc));
  rc->uart = cfg->uart;
  PeripheralGuardInit(&rc->guard, (cfg->name != NULL) ? cfg->name : "dji_dt7",
                      kPeripheralTypeRemote, cfg->timeout_ms, rc, &s_dt7_peripheral_ops);

  if (rc->uart != NULL)
  {
    if (!BspUartSetRxCallback(rc->uart, Dt7UartRxTrampoline, rc))
    {
      return false;
    }
  }
  return true;
}

void Dt7FeedBytes(Dt7Receiver *rc, const uint8_t *data, uint16_t len, uint32_t now_ms)
{
  if (rc == NULL || data == NULL || len == 0U)
  {
    return;
  }

  // DBUS 帧周期约 14 ms、单帧传输仅 1.8 ms；超过 5 ms 静默说明是新帧起点，自动丢弃残片
  if (rc->has_byte_tick && (now_ms - rc->last_byte_tick) > (uint32_t)kDt7InterFrameGapMs)
  {
    rc->asm_len = 0U;
  }
  rc->last_byte_tick = now_ms;
  rc->has_byte_tick = true;

  for (uint16_t i = 0U; i < len; ++i)
  {
    rc->asm_buf[rc->asm_len++] = data[i];
    if (rc->asm_len == (uint8_t)kDt7FrameLength)
    {
      Dt7ParseFrame(rc, rc->asm_buf, now_ms);
      rc->asm_len = 0U;
    }
  }
}

bool Dt7GetSnapshot(const Dt7Receiver *rc, Dt7Snapshot *out)
{
  if (rc == NULL || out == NULL)
  {
    return false;
  }

  uint32_t seq;
  do
  {
    seq = BspSeqlockReadBegin(&rc->seq);
    out->rocker = rc->rocker;
    out->mouse = rc->mouse;
    out->key_mask = rc->key_mask;
    out->frame_count = rc->frame_count;
    out->last_update_tick = rc->last_update_tick;
    out->guard_state = PeripheralGetState(&rc->guard);
  } while (BspSeqlockReadRetry(&rc->seq, seq));

  return true;
}
