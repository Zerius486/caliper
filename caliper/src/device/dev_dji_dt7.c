#include "dev_dji_dt7.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "bsp_critical.h"
#include "stm32h7xx_hal.h"

enum
{
  kDt7FrameLength = 18U
};

// DT7 遥控器对象实例
Dt7Object g_dt7_object;

static bool Dt7ChannelValid(uint16_t raw)
{
  return raw >= kRcChValueMin && raw <= kRcChValueMax;
}

static bool Dt7SwitchValid(uint8_t sw)
{
  return sw == kRcSwUp || sw == kRcSwMid || sw == kRcSwDown;
}

static void Dt7GuardOfflineHook(void *device_ptr)
{
  Dt7Object *dt7 = (Dt7Object *)device_ptr;
  if (dt7 == NULL)
  {
    return;
  }
  // 离线失联保护：摇杆归中、开关置下位安全态、鼠标键盘清零
  uint32_t primask = BspEnterCritical();
  dt7->rocker.ch0 = 0;
  dt7->rocker.ch1 = 0;
  dt7->rocker.ch2 = 0;
  dt7->rocker.ch3 = 0;
  dt7->rocker.wheel = 0;
  dt7->rocker.sw1 = kRcSwDown;
  dt7->rocker.sw2 = kRcSwDown;
  dt7->mouse.x = 0;
  dt7->mouse.y = 0;
  dt7->mouse.z = 0;
  dt7->mouse.l = 0;
  dt7->mouse.r = 0;
  memset(&dt7->key, 0, sizeof(dt7->key));
  BspExitCritical(primask);
}

void Dt7Init(void)
{
  memset(&g_dt7_object, 0, sizeof(g_dt7_object));
  g_dt7_object.rocker.sw1 = kRcSwDown;
  g_dt7_object.rocker.sw2 = kRcSwDown;

  PeripheralOps ops = {
      .on_enable = NULL,
      .on_disable = Dt7GuardOfflineHook,
      .on_offline = Dt7GuardOfflineHook,
      .on_resync = NULL,
      .on_clear_fault = NULL,
      .on_reconnect_probe = NULL,
  };
  PeripheralGuardInit(&g_dt7_object.guard, "dji_dt7", kPeripheralTypeRemote,
                      kPeripheralDefaultTimeoutRemoteMs, &g_dt7_object, &ops);
}

/**
 * @brief DT7 遥控器接收回调函数，解析并校验18字节DBUS数据包
 * @param rx_buffer 接收缓冲区指针
 * @param length 接收数据长度
 */
void Dt7RxCallback(uint8_t *rx_buffer, uint16_t length)
{
  if (rx_buffer == NULL || length != kDt7FrameLength)
  {
    return;
  }

  uint16_t raw_ch0 =
      ((uint16_t)rx_buffer[0] | ((uint16_t)rx_buffer[1] << 8)) & 0x07FFU;
  uint16_t raw_ch1 =
      (((uint16_t)rx_buffer[1] >> 3) | ((uint16_t)rx_buffer[2] << 5)) &
      0x07FFU;
  uint16_t raw_ch2 =
      (((uint16_t)rx_buffer[2] >> 6) | ((uint16_t)rx_buffer[3] << 2) |
       ((uint16_t)rx_buffer[4] << 10)) &
      0x07FFU;
  uint16_t raw_ch3 =
      (((uint16_t)rx_buffer[4] >> 1) | ((uint16_t)rx_buffer[5] << 7)) &
      0x07FFU;
  uint8_t sw1 = (uint8_t)(((rx_buffer[5] >> 4) & 0x0CU) >> 2);
  uint8_t sw2 = (uint8_t)((rx_buffer[5] >> 4) & 0x03U);
  uint16_t raw_wheel =
      ((uint16_t)rx_buffer[16] | ((uint16_t)rx_buffer[17] << 8)) & 0x07FFU;

  if (!Dt7ChannelValid(raw_ch0) || !Dt7ChannelValid(raw_ch1) ||
      !Dt7ChannelValid(raw_ch2) || !Dt7ChannelValid(raw_ch3) ||
      !Dt7SwitchValid(sw1) || !Dt7SwitchValid(sw2) ||
      (raw_wheel != 0U && !Dt7ChannelValid(raw_wheel)))
  {
    return;
  }

  Dt7Rocker rocker = {0};
  rocker.ch0 = (int16_t)raw_ch0 - (int16_t)kRcChValueOffset;
  rocker.ch1 = (int16_t)raw_ch1 - (int16_t)kRcChValueOffset;
  rocker.ch2 = (int16_t)raw_ch2 - (int16_t)kRcChValueOffset;
  rocker.ch3 = (int16_t)raw_ch3 - (int16_t)kRcChValueOffset;
  rocker.sw1 = sw1;
  rocker.sw2 = sw2;
  rocker.wheel =
      (raw_wheel == 0U) ? 0 : ((int16_t)raw_wheel - (int16_t)kRcChValueOffset);

  Dt7Mouse mouse = {0};
  mouse.x = (int16_t)((uint16_t)rx_buffer[6] | ((uint16_t)rx_buffer[7] << 8));
  mouse.y = (int16_t)((uint16_t)rx_buffer[8] | ((uint16_t)rx_buffer[9] << 8));
  mouse.z = (int16_t)((uint16_t)rx_buffer[10] | ((uint16_t)rx_buffer[11] << 8));
  mouse.l = rx_buffer[12];
  mouse.r = rx_buffer[13];

  uint16_t key_bits =
      (uint16_t)rx_buffer[14] | ((uint16_t)rx_buffer[15] << 8);
  Dt7Key key = {0};
  key.w = (uint8_t)((key_bits & kKeyPressedOffsetW) != 0U);
  key.s = (uint8_t)((key_bits & kKeyPressedOffsetS) != 0U);
  key.a = (uint8_t)((key_bits & kKeyPressedOffsetA) != 0U);
  key.d = (uint8_t)((key_bits & kKeyPressedOffsetD) != 0U);
  key.shift = (uint8_t)((key_bits & kKeyPressedOffsetShift) != 0U);
  key.ctrl = (uint8_t)((key_bits & kKeyPressedOffsetCtrl) != 0U);
  key.q = (uint8_t)((key_bits & kKeyPressedOffsetQ) != 0U);
  key.e = (uint8_t)((key_bits & kKeyPressedOffsetE) != 0U);
  key.r = (uint8_t)((key_bits & kKeyPressedOffsetR) != 0U);
  key.f = (uint8_t)((key_bits & kKeyPressedOffsetF) != 0U);
  key.g = (uint8_t)((key_bits & kKeyPressedOffsetG) != 0U);
  key.z = (uint8_t)((key_bits & kKeyPressedOffsetZ) != 0U);
  key.x = (uint8_t)((key_bits & kKeyPressedOffsetX) != 0U);
  key.c = (uint8_t)((key_bits & kKeyPressedOffsetC) != 0U);
  key.v = (uint8_t)((key_bits & kKeyPressedOffsetV) != 0U);
  key.b = (uint8_t)((key_bits & kKeyPressedOffsetB) != 0U);

  uint32_t now_tick = HAL_GetTick();
  uint32_t primask = BspEnterCritical();
  g_dt7_object.rocker = rocker;
  g_dt7_object.mouse = mouse;
  g_dt7_object.key = key;
  g_dt7_object.last_update_tick = now_tick;
  g_dt7_object.frame_count++;
  BspExitCritical(primask);
  PeripheralGuardFeed(&g_dt7_object.guard, now_tick);
}

/**
 * @brief 获取DT7遥控器状态的原子快照（线程/ISR安全）
 * @param out 输出快照指针
 * @return true 读取成功; false 参数为空
 */
bool Dt7GetSnapshot(Dt7Snapshot *out)
{
  if (out == NULL)
  {
    return false;
  }
  uint32_t primask = BspEnterCritical();
  out->rocker = g_dt7_object.rocker;
  out->mouse = g_dt7_object.mouse;
  out->key = g_dt7_object.key;
  out->frame_count = g_dt7_object.frame_count;
  out->last_update_tick = g_dt7_object.last_update_tick;
  out->guard_state = g_dt7_object.guard.state;
  BspExitCritical(primask);
  return true;
}

uint32_t Dt7FrameCount(void)
{
  return g_dt7_object.frame_count;
}

uint32_t Dt7LastUpdateTick(void)
{
  return g_dt7_object.last_update_tick;
}
