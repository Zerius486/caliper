#include "app_protocol.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_crc.h"
#include "alg_ringbuf.h"
#include "bsp_critical.h"
#include "bsp_time.h"

static const float kVisionDefaultBulletSpeed = 24.0f;
static const float kVisionBulletSpeedMin = 8.0f;
static const float kVisionBulletSpeedMax = 40.0f;
static const float kVisionMaxAngleRad = 100.0f;
static const float kVisionMaxPitchRad = 2.0f;
static const float kVisionMaxVelRadS = 50.0f;
static const float kVisionMaxAccRadS2 = 500.0f;

enum
{
  kVisionRxRingCapacity = 256U, // 必须为 2 的幂次
};

_Static_assert(sizeof(GimbalToVision) == 43U, "GimbalToVision size mismatch");
_Static_assert(sizeof(VisionToGimbal) == 30U, "VisionToGimbal size mismatch");

PeripheralGuard g_vision_guard = {0};

static GimbalToVision s_gimbal_to_vision = {
    .head = {'A', 'B'},
    .q = {1.0f, 0.0f, 0.0f, 0.0f},
    .bullet_speed = 24.0f,
};

static VisionToGimbal s_vision_to_gimbal = {
    .head = {'A', 'B'},
};

static BspSeqlock s_cmd_seq = {0};
static BspUartPort *s_vision_port = NULL;
static uint32_t s_last_rx_tick_ms = 0U;
static uint32_t s_last_rx_cycles = 0U;
static VisionProtocolStats s_vision_stats = {0};
static uint8_t s_vision_rx_storage[kVisionRxRingCapacity];
static AlgRingBuf s_vision_rx_ring = {0};
static bool s_vision_initialized = false;

static void VisionGuardOfflineHook(void *device_ptr)
{
  (void)device_ptr;
  BspSeqlockWriteBegin(&s_cmd_seq);
  s_vision_to_gimbal.mode = 0U;
  s_vision_to_gimbal.yaw_velocity = 0.0f;
  s_vision_to_gimbal.yaw_acceleration = 0.0f;
  s_vision_to_gimbal.pitch_velocity = 0.0f;
  s_vision_to_gimbal.pitch_acceleration = 0.0f;
  s_vision_to_gimbal.fire_rate_hz = 0U;
  BspSeqlockWriteEnd(&s_cmd_seq);
}

static const PeripheralOps kVisionOps = {
    .on_disable = VisionGuardOfflineHook,
    .on_offline = VisionGuardOfflineHook,
    .on_resync = NULL,
    .on_reconnect_probe = NULL,
};

static void VisionUartRxThunk(const uint8_t *data, uint16_t len, void *ctx)
{
  (void)ctx;
  VisionProtocolFeedBytes(data, len);
}

static bool VisionProtocolFrameIsValid(const VisionToGimbal *frame)
{
  if (frame == NULL || frame->mode > 2U || frame->fire_rate_hz > 40U)
  {
    return false;
  }
  float yaw = frame->yaw;
  float yaw_vel = frame->yaw_velocity;
  float yaw_acc = frame->yaw_acceleration;
  float pitch = frame->pitch;
  float pitch_vel = frame->pitch_velocity;
  float pitch_acc = frame->pitch_acceleration;
  return isfinite(yaw) && isfinite(yaw_vel) && isfinite(yaw_acc) && isfinite(pitch) &&
         isfinite(pitch_vel) && isfinite(pitch_acc) && (fabsf(yaw) <= kVisionMaxAngleRad) &&
         (fabsf(pitch) <= kVisionMaxPitchRad) && (fabsf(yaw_vel) <= kVisionMaxVelRadS) &&
         (fabsf(pitch_vel) <= kVisionMaxVelRadS) && (fabsf(yaw_acc) <= kVisionMaxAccRadS2) &&
         (fabsf(pitch_acc) <= kVisionMaxAccRadS2);
}

bool VisionProtocolInit(BspUartPort *port)
{
  PeripheralGuardInit(&g_vision_guard, "vision", kPeripheralTypeVision,
                      kPeripheralDefaultTimeoutVisionMs, &s_vision_to_gimbal, &kVisionOps);
  (void)PeripheralManagerRegister(&g_vision_guard, false);

  (void)AlgRingBufInit(&s_vision_rx_ring, s_vision_rx_storage,
                       (uint32_t)sizeof(s_vision_rx_storage));

  uint32_t saved = BspEnterCritical();
  BspSeqlockInit(&s_cmd_seq);
  memset(&s_vision_to_gimbal, 0, sizeof(s_vision_to_gimbal));
  s_vision_to_gimbal.head[0] = 'A';
  s_vision_to_gimbal.head[1] = 'B';
  memset(&s_gimbal_to_vision, 0, sizeof(s_gimbal_to_vision));
  s_gimbal_to_vision.head[0] = 'A';
  s_gimbal_to_vision.head[1] = 'B';
  s_gimbal_to_vision.q[0] = 1.0f;
  s_gimbal_to_vision.bullet_speed = kVisionDefaultBulletSpeed;
  s_last_rx_tick_ms = 0U;
  s_last_rx_cycles = 0U;
  memset(&s_vision_stats, 0, sizeof(s_vision_stats));
  s_vision_port = NULL;
  s_vision_initialized = true;
  BspExitCritical(saved);

  if (port == NULL || BspUartIsRs485(port))
  {
    return false;
  }

  s_vision_port = port;
  (void)BspUartSetBaudrate(port, kVisionProtocolBaudrate);
  (void)BspUartSetRxCallback(port, VisionUartRxThunk, NULL);
  return true;
}

void VisionProtocolFeedBytes(const uint8_t *rx_buffer, uint16_t rx_length)
{
  if (!s_vision_initialized || rx_buffer == NULL || rx_length == 0U)
  {
    return;
  }

  (void)AlgRingBufWrite(&s_vision_rx_ring, rx_buffer, rx_length);

  uint8_t raw[sizeof(VisionToGimbal)];
  while (AlgRingBufReadable(&s_vision_rx_ring) >= sizeof(VisionToGimbal))
  {
    uint8_t h0 = 0U;
    uint8_t h1 = 0U;
    (void)AlgRingBufPeekByte(&s_vision_rx_ring, 0U, &h0);
    (void)AlgRingBufPeekByte(&s_vision_rx_ring, 1U, &h1);
    if (h0 != 'A' || h1 != 'B')
    {
      AlgRingBufSkip(&s_vision_rx_ring, 1U);
      continue;
    }

    (void)AlgRingBufPeek(&s_vision_rx_ring, 0U, raw, (uint32_t)sizeof(raw));
    if (!CheckCrc16(raw, (uint16_t)sizeof(raw)))
    {
      uint32_t saved = BspEnterCritical();
      s_vision_stats.crc_error_count++;
      BspExitCritical(saved);
      AlgRingBufSkip(&s_vision_rx_ring, 1U);
      continue;
    }

    VisionToGimbal frame;
    memcpy(&frame, raw, sizeof(frame));
    AlgRingBufSkip(&s_vision_rx_ring, (uint32_t)sizeof(raw));

    if (!VisionProtocolFrameIsValid(&frame))
    {
      uint32_t saved = BspEnterCritical();
      s_vision_stats.invalid_frame_count++;
      BspExitCritical(saved);
      continue;
    }

    uint32_t now_ms = BspGetTickMs();
    uint32_t now_cycles = BspGetCycles();

    BspSeqlockWriteBegin(&s_cmd_seq);
    s_vision_to_gimbal = frame;
    s_last_rx_tick_ms = now_ms;
    s_last_rx_cycles = now_cycles;
    BspSeqlockWriteEnd(&s_cmd_seq);

    uint32_t saved = BspEnterCritical();
    s_vision_stats.rx_frame_count++;
    BspExitCritical(saved);

    PeripheralGuardFeed(&g_vision_guard, now_ms);
  }
}

bool VisionProtocolGetCommand(VisionToGimbal *out)
{
  return VisionProtocolSampleCommand(out, 0.0f);
}

bool VisionProtocolSampleCommand(VisionToGimbal *out, float max_extrapolate_s)
{
  if (out == NULL)
  {
    return false;
  }
  if (!PeripheralIsReady(&g_vision_guard))
  {
    memset(out, 0, sizeof(*out));
    out->head[0] = 'A';
    out->head[1] = 'B';
    return false;
  }

  VisionToGimbal snap;
  uint32_t rx_tick_ms = 0U;
  uint32_t rx_cycles = 0U;
  uint32_t seq;
  do
  {
    seq = BspSeqlockReadBegin(&s_cmd_seq);
    snap = s_vision_to_gimbal;
    rx_tick_ms = s_last_rx_tick_ms;
    rx_cycles = s_last_rx_cycles;
  } while (BspSeqlockReadRetry(&s_cmd_seq, seq));

  if (!VisionProtocolFrameIsValid(&snap))
  {
    memset(out, 0, sizeof(*out));
    out->head[0] = 'A';
    out->head[1] = 'B';
    return false;
  }

  if (snap.mode != 0U && isfinite(max_extrapolate_s) && max_extrapolate_s > 0.0f)
  {
    uint32_t elapsed_ms = BspGetTickMs() - rx_tick_ms;
    float dt = 0.0f;
    if (elapsed_ms <= 1000U)
    {
      uint32_t delta_cycles = BspGetCycles() - rx_cycles;
      float dt_cycles = BspCyclesToUs(delta_cycles) * 1.0e-6f;
      dt = (dt_cycles > 0.0f) ? dt_cycles : ((float)elapsed_ms * 0.001f);
    }
    else
    {
      dt = max_extrapolate_s;
    }

    if (dt > max_extrapolate_s)
    {
      dt = max_extrapolate_s;
    }
    if (dt > 0.0f)
    {
      snap.yaw += snap.yaw_velocity * dt + 0.5f * snap.yaw_acceleration * dt * dt;
      snap.yaw_velocity += snap.yaw_acceleration * dt;
      snap.pitch += snap.pitch_velocity * dt + 0.5f * snap.pitch_acceleration * dt * dt;
      snap.pitch_velocity += snap.pitch_acceleration * dt;
    }
  }

  *out = snap;
  return true;
}

float VisionProtocolGetFireFrequency(const VisionToGimbal *cmd, float max_frequency_hz)
{
  if (cmd == NULL || cmd->mode != 2U || !isfinite(max_frequency_hz) || max_frequency_hz <= 0.0f)
  {
    return 0.0f;
  }
  if (cmd->fire_rate_hz == 0U)
  {
    return max_frequency_hz;
  }
  float req = (float)cmd->fire_rate_hz;
  return (req < max_frequency_hz) ? req : max_frequency_hz;
}

void VisionProtocolUpdateGimbalState(uint8_t mode, const float q[4], float yaw, float yaw_velocity,
                                     float pitch, float pitch_velocity, float bullet_speed,
                                     uint16_t bullet_count)
{
  float q_norm[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  if (q != NULL && isfinite(q[0]) && isfinite(q[1]) && isfinite(q[2]) && isfinite(q[3]))
  {
    float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (n2 > 1.0e-6f)
    {
      float inv_n = 1.0f / sqrtf(n2);
      q_norm[0] = q[0] * inv_n;
      q_norm[1] = q[1] * inv_n;
      q_norm[2] = q[2] * inv_n;
      q_norm[3] = q[3] * inv_n;
    }
  }

  uint8_t safe_mode = (mode <= 3U) ? mode : 0U;
  float safe_yaw = isfinite(yaw) ? yaw : 0.0f;
  float safe_yaw_vel = isfinite(yaw_velocity) ? yaw_velocity : 0.0f;
  float safe_pitch = isfinite(pitch) ? pitch : 0.0f;
  float safe_pitch_vel = isfinite(pitch_velocity) ? pitch_velocity : 0.0f;

  uint32_t saved = BspEnterCritical();
  s_gimbal_to_vision.head[0] = 'A';
  s_gimbal_to_vision.head[1] = 'B';
  s_gimbal_to_vision.mode = safe_mode;
  memcpy(s_gimbal_to_vision.q, q_norm, sizeof(q_norm));
  s_gimbal_to_vision.yaw = safe_yaw;
  s_gimbal_to_vision.yaw_velocity = safe_yaw_vel;
  s_gimbal_to_vision.pitch = safe_pitch;
  s_gimbal_to_vision.pitch_velocity = safe_pitch_vel;
  if (isfinite(bullet_speed) && bullet_speed > kVisionBulletSpeedMin &&
      bullet_speed < kVisionBulletSpeedMax)
  {
    s_gimbal_to_vision.bullet_speed = bullet_speed;
  }
  else if (!isfinite(s_gimbal_to_vision.bullet_speed) ||
           s_gimbal_to_vision.bullet_speed <= kVisionBulletSpeedMin ||
           s_gimbal_to_vision.bullet_speed >= kVisionBulletSpeedMax)
  {
    s_gimbal_to_vision.bullet_speed = kVisionDefaultBulletSpeed;
  }
  s_gimbal_to_vision.bullet_count = bullet_count;
  BspExitCritical(saved);
}

void VisionProtocolUpdateFromFluImu(uint8_t mode, Quaternion q_i2w, const float gyro_flu_rad_s[3],
                                    float bullet_speed, uint16_t bullet_count)
{
  float q_arr[4] = {q_i2w.w, q_i2w.x, q_i2w.y, q_i2w.z};
  Euler euler = QuaternionToEuler(q_i2w);
  float gyro_body[3] = {0.0f, 0.0f, 0.0f};
  if (gyro_flu_rad_s != NULL)
  {
    gyro_body[0] = gyro_flu_rad_s[0];
    gyro_body[1] = gyro_flu_rad_s[1];
    gyro_body[2] = gyro_flu_rad_s[2];
  }
  EulerRate rates = BodyGyroToEulerRate(euler, gyro_body);
  // FLU 下 ZYX 欧拉角绕 +Y（左轴）正向旋转使枪口下压，故 pitch 及 pitch_rate 抬头为正须取反
  VisionProtocolUpdateGimbalState(mode, q_arr, euler.yaw, rates.yaw_rate, -euler.pitch,
                                  -rates.pitch_rate, bullet_speed, bullet_count);
}

void VisionProtocolTransmitGimbalState(void)
{
  if (s_vision_port == NULL)
  {
    uint32_t saved = BspEnterCritical();
    s_vision_stats.tx_drop_count++;
    BspExitCritical(saved);
    return;
  }

  uint8_t tx_buffer[sizeof(GimbalToVision)];
  uint32_t saved = BspEnterCritical();
  s_gimbal_to_vision.head[0] = 'A';
  s_gimbal_to_vision.head[1] = 'B';
  memcpy(tx_buffer, &s_gimbal_to_vision, sizeof(tx_buffer));
  BspExitCritical(saved);

  uint16_t crc16 = GetCrc16(tx_buffer, (uint16_t)(sizeof(tx_buffer) - sizeof(uint16_t)));
  tx_buffer[sizeof(tx_buffer) - 2U] = (uint8_t)(crc16 & 0xFFU);
  tx_buffer[sizeof(tx_buffer) - 1U] = (uint8_t)(crc16 >> 8);

  bool sent = BspUartTransmitTry(s_vision_port, tx_buffer, (uint16_t)sizeof(tx_buffer));
  saved = BspEnterCritical();
  if (sent)
  {
    s_vision_stats.tx_frame_count++;
  }
  else
  {
    s_vision_stats.tx_drop_count++;
  }
  BspExitCritical(saved);
}

void VisionProtocolGetStats(VisionProtocolStats *out)
{
  if (out == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  *out = s_vision_stats;
  BspExitCritical(saved);
}
