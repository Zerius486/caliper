/**
 * @file dev_dji_dt7.h
 * @brief DJI DT7/DR16 遥控器驱动（非单例、18B 环形帧重组、uint16_t 键位掩码与 Seqlock）
 */

#ifndef DEV_DJI_DT7_H
#define DEV_DJI_DT7_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_critical.h"
#include "bsp_uart.h"
#include "dev_peripheral.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kDt7FrameLength = 18U,
    kDt7ChValueMin = 364,
    kDt7ChValueOffset = 1024,
    kDt7ChValueMax = 1684,
    kDt7SwUp = 1U,
    kDt7SwDown = 2U,
    kDt7SwMid = 3U,
  };

  enum
  {
    kDt7KeyW = (1U << 0),
    kDt7KeyS = (1U << 1),
    kDt7KeyA = (1U << 2),
    kDt7KeyD = (1U << 3),
    kDt7KeyShift = (1U << 4),
    kDt7KeyCtrl = (1U << 5),
    kDt7KeyQ = (1U << 6),
    kDt7KeyE = (1U << 7),
    kDt7KeyR = (1U << 8),
    kDt7KeyF = (1U << 9),
    kDt7KeyG = (1U << 10),
    kDt7KeyZ = (1U << 11),
    kDt7KeyX = (1U << 12),
    kDt7KeyC = (1U << 13),
    kDt7KeyV = (1U << 14),
    kDt7KeyB = (1U << 15),
  };

  typedef struct
  {
    int16_t ch0;
    int16_t ch1;
    int16_t ch2;
    int16_t ch3;
    int16_t wheel;
    uint8_t sw1;
    uint8_t sw2;
  } Dt7Rocker;

  typedef struct
  {
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t l;
    uint8_t r;
  } Dt7Mouse;

  typedef struct
  {
    Dt7Rocker rocker;
    Dt7Mouse mouse;
    uint16_t key_mask;
    uint32_t frame_count;
    uint32_t last_update_tick;
    PeripheralState guard_state;
  } Dt7Snapshot;

  typedef struct
  {
    const char *name;
    BspUartPort *uart;
    uint32_t timeout_ms; // 0 使用默认 100 ms
  } Dt7Config;

  typedef struct
  {
    BspUartPort *uart;
    // 18 B 帧重组缓冲（彻底解决 512 B / 128 B 环形 DMA 在 HT/TC 边界截断丢帧问题）
    uint8_t asm_buf[kDt7FrameLength];
    uint8_t asm_len;
    uint32_t last_byte_tick;
    bool has_byte_tick;

    BspSeqlock seq;
    Dt7Rocker rocker;
    Dt7Mouse mouse;
    uint16_t key_mask;
    uint32_t frame_count;
    uint32_t last_update_tick;

    PeripheralGuard guard;
  } Dt7Receiver;

  bool Dt7Init(Dt7Receiver *rc, const Dt7Config *cfg);
  void Dt7FeedBytes(Dt7Receiver *rc, const uint8_t *data, uint16_t len, uint32_t now_ms);
  bool Dt7GetSnapshot(const Dt7Receiver *rc, Dt7Snapshot *out);

  static inline bool Dt7KeyPressed(const Dt7Snapshot *snap, uint16_t key_mask)
  {
    return (snap != NULL) && ((snap->key_mask & key_mask) != 0U);
  }

  static inline bool Dt7SwitchIsUp(uint8_t sw)
  {
    return sw == kDt7SwUp;
  }

  static inline bool Dt7SwitchIsMid(uint8_t sw)
  {
    return sw == kDt7SwMid;
  }

  static inline bool Dt7SwitchIsDown(uint8_t sw)
  {
    return sw == kDt7SwDown;
  }

#ifdef __cplusplus
}
#endif

#endif // DEV_DJI_DT7_H
