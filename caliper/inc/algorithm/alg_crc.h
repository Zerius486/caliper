/**
 * @file alg_crc.h
 * @brief CRC8 / CRC16（裁判系统）与 CRC16-Modbus（查表加速）纯 C11 校验库
 */

#ifndef ALG_CRC_H
#define ALG_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  uint8_t GetCrc8(const uint8_t *message, uint32_t length);
  bool CheckCrc8(const uint8_t *message, uint32_t length);
  void AppendCrc8(uint8_t *message, uint32_t length);

  uint16_t GetCrc16(const uint8_t *message, uint32_t length);
  bool CheckCrc16(const uint8_t *message, uint32_t length);
  void AppendCrc16(uint8_t *message, uint32_t length);

  uint16_t GetCrc16Modbus(const uint8_t *message, size_t length);
  bool CheckCrc16Modbus(const uint8_t *message, size_t length);
  void AppendCrc16Modbus(uint8_t *message, size_t length);

#ifdef __cplusplus
}
#endif

#endif // ALG_CRC_H
