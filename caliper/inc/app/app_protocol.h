/**
 * @file app_protocol.h
 * @brief 视觉上位机（vernier）双向串口通信协议（921600 bps、Seqlock 快照与微秒级运动学外推）
 */

#ifndef APP_PROTOCOL_H
#define APP_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_attitude.h"
#include "bsp_uart.h"
#include "dev_peripheral.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kVisionProtocolBaudrate = 921600U,
  };

#pragma pack(push, 1)

  typedef struct
  {
    uint8_t head[2];       // 固定为 "AB"
    uint8_t mode;          // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
    float q[4];            // 姿态四元数 (w, x, y, z)
    float yaw;             // 云台 yaw 角度 (rad)
    float yaw_velocity;    // 云台 yaw 欧拉角速度 (rad/s)
    float pitch;           // 云台 pitch 角度 (rad, 抬头为正)
    float pitch_velocity;  // 云台 pitch 欧拉角速度 (rad/s, 抬头为正)
    float bullet_speed;    // 弹速 (m/s)
    uint16_t bullet_count; // 累计发弹数
    uint16_t crc16;        // CRC16 LE
  } GimbalToVision;

  typedef struct
  {
    uint8_t head[2];          // 固定为 "AB"
    uint8_t mode;             // 0: 不控制, 1: 控制云台, 2: 控制云台并开火
    float yaw;                // 视觉期望 yaw (rad)
    float yaw_velocity;       // 视觉期望 yaw 速度 (rad/s)
    float yaw_acceleration;   // 视觉期望 yaw 加速度 (rad/s^2)
    float pitch;              // 视觉期望 pitch (rad)
    float pitch_velocity;     // 视觉期望 pitch 速度 (rad/s)
    float pitch_acceleration; // 视觉期望 pitch 加速度 (rad/s^2)
    uint8_t fire_rate_hz;     // 建议射频 (Hz, 0 表示按默认最大允许射频)
    uint16_t crc16;           // CRC16 LE
  } VisionToGimbal;

#pragma pack(pop)

  typedef struct
  {
    uint32_t rx_frame_count;
    uint32_t crc_error_count;
    uint32_t invalid_frame_count;
    uint32_t tx_frame_count;
    uint32_t tx_drop_count;
  } VisionProtocolStats;

  extern PeripheralGuard g_vision_guard;

  bool VisionProtocolInit(BspUartPort *port);
  void VisionProtocolFeedBytes(const uint8_t *rx_buffer, uint16_t rx_length);
  bool VisionProtocolGetCommand(VisionToGimbal *out);
  bool VisionProtocolSampleCommand(VisionToGimbal *out, float max_extrapolate_s);
  float VisionProtocolGetFireFrequency(const VisionToGimbal *cmd, float max_frequency_hz);

  void VisionProtocolUpdateGimbalState(uint8_t mode, const float q[4], float yaw,
                                       float yaw_velocity, float pitch, float pitch_velocity,
                                       float bullet_speed, uint16_t bullet_count);

  /**
 * @brief 直接从 FLU 机体系 IMU 四元数与三轴角速度更新上行状态（内部执行严格欧拉角速度投影）
 */
  void VisionProtocolUpdateFromFluImu(uint8_t mode, Quaternion q_i2w, const float gyro_flu_rad_s[3],
                                      float bullet_speed, uint16_t bullet_count);

  void VisionProtocolTransmitGimbalState(void);
  void VisionProtocolGetStats(VisionProtocolStats *out);

#ifdef __cplusplus
}
#endif

#endif // APP_PROTOCOL_H
