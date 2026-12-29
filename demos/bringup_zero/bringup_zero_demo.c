/**
 * @file bringup_zero_demo.c
 * @brief 标准单轴 DM 电机零位角与机械行程测算 Bring-up Demo（基于 bringup_common 与 app_seria_link）
 * @note 仅发送 0xFD 失能查询帧，绝不发 0xFC 使能 / MIT 力矩 / 0xFE 写零点帧。
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "bringup_common.h"

enum
{
  kDemoLoopPeriodMs = 20U,     // 50 Hz 查询与遥测
  kDemoZeroSampleTarget = 25U, // 零位均值采样帧数（约 0.5 s）
};

typedef enum
{
  kZeroStatusOnline = (1U << 0),
  kZeroStatusZeroSet = (1U << 1),
  kZeroStatusSampling = (1U << 2),
  kZeroStatusSweepOk = (1U << 3),
  kZeroStatusDirInv = (1U << 4),
  kZeroStatusDmErr = (1U << 5),
  kZeroStatusLinkLost = (1U << 6),
  kZeroStatusDisOnly = (1U << 7),
} BringupZeroStatusBit;

typedef enum
{
  kZeroActionSampleZero = 0x01U,
  kZeroActionResetSweep = 0x02U,
  kZeroActionToggleDir = 0x03U,
  kZeroActionClearZero = 0x04U,
} BringupZeroActionId;

#pragma pack(push, 1)

typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupZeroStatusBit
  float raw_rad;        // CH2: 原始协议角 (rad)
  float raw_deg;        // CH3: 原始协议角 (deg)
  float zero_angle;     // CH4: 折算后 zero_angle (rad)
  float rel_rad;        // CH5: 相对零位角 (rad)
  float rel_deg;        // CH6: 相对零位角 (deg)
  float travel_min;     // CH7: 行程下限 (rad)
  float travel_max;     // CH8: 行程上限 (rad)
  float omega;          // CH9: 角速度 (rad/s)
  float dm_err_code;    // CH10: DM 原始错误码 (0..15)
  float temp_max;       // CH11: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH12: 累计接收帧数
  uint32_t drop_count;  // CH13: UART 发送丢帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupZeroTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupZeroTelemetryFrame) == 58U,
               "BringupZeroTelemetryFrame must be 58 bytes");

static const BringupAppSpec kZeroSpec = {
    .task_name = "BringupZero",
    .period_ms = kDemoLoopPeriodMs,
    .motor_direction = 1,
};

static uint32_t s_last_rx_seen = 0U;
static bool s_ever_online = false;
static bool s_dir_inverted = false;

static bool s_zero_set = false;
static float s_zero_raw_rad = 0.0f;
static bool s_zero_sampling = false;
static uint32_t s_zero_sample_count = 0U;
static double s_zero_sample_sum = 0.0;

static bool s_sweep_inited = false;
static float s_raw_rel_min = 0.0f;
static float s_raw_rel_max = 0.0f;

const BringupAppSpec *BringupGetSpec(void)
{
  return &kZeroSpec;
}

void BringupOnInit(BringupContext *ctx)
{
  (void)ctx;
}

void BringupOnStep(BringupContext *ctx, uint32_t now_ms)
{
  // 纯 0xFD 失能查询：零输出、不写零点 Flash
  (void)DmMotorRequestDisable(&ctx->motor);

  MotorFeedback fb = {0};
  (void)DmMotorGetFeedback(&ctx->motor, &fb);
  bool has_new_rx = (fb.rx_count != s_last_rx_seen);
  s_last_rx_seen = fb.rx_count;

  bool online = PeripheralIsOnline(&ctx->motor.guard) && fb.angle_initialized && (fb.rx_count > 0U);
  bool dm_err = (fb.guard_state == kPeripheralStateFault) ||
                ((fb.rx_count > 0U) && DmMotorErrorIsFault((uint8_t)fb.error_code));

  if (online)
  {
    s_ever_online = true;
    if (s_zero_sampling && has_new_rx && isfinite(fb.single_turn_angle_rad))
    {
      s_zero_sample_sum += (double)fb.single_turn_angle_rad;
      s_zero_sample_count++;
      if (s_zero_sample_count >= kDemoZeroSampleTarget)
      {
        s_zero_raw_rad = (float)(s_zero_sample_sum / (double)s_zero_sample_count);
        s_zero_set = true;
        s_zero_sampling = false;
        s_raw_rel_min = 0.0f;
        s_raw_rel_max = 0.0f;
        s_sweep_inited = true;
      }
    }

    float raw_rel = fb.single_turn_angle_rad - (s_zero_set ? s_zero_raw_rad : 0.0f);
    if (isfinite(raw_rel))
    {
      if (!s_sweep_inited)
      {
        s_raw_rel_min = raw_rel;
        s_raw_rel_max = raw_rel;
        s_sweep_inited = true;
      }
      else
      {
        if (raw_rel < s_raw_rel_min)
        {
          s_raw_rel_min = raw_rel;
        }
        if (raw_rel > s_raw_rel_max)
        {
          s_raw_rel_max = raw_rel;
        }
      }
    }
  }

  SeriaRxCommand cmd;
  while (SeriaLinkPollCommand(&ctx->link, &cmd))
  {
    if (cmd.cmd != (uint8_t)kSeriaCmdAction)
    {
      continue;
    }
    switch ((BringupZeroActionId)cmd.param_id)
    {
    case kZeroActionSampleZero:
      if (online)
      {
        s_zero_sampling = true;
        s_zero_sample_count = 0U;
        s_zero_sample_sum = 0.0;
      }
      break;
    case kZeroActionResetSweep:
      if (online && isfinite(fb.single_turn_angle_rad))
      {
        float raw_rel = fb.single_turn_angle_rad - (s_zero_set ? s_zero_raw_rad : 0.0f);
        s_raw_rel_min = raw_rel;
        s_raw_rel_max = raw_rel;
        s_sweep_inited = true;
      }
      else
      {
        s_raw_rel_min = 0.0f;
        s_raw_rel_max = 0.0f;
        s_sweep_inited = false;
      }
      break;
    case kZeroActionToggleDir:
      s_dir_inverted = !s_dir_inverted;
      break;
    case kZeroActionClearZero:
      s_zero_sampling = false;
      s_zero_sample_count = 0U;
      s_zero_sample_sum = 0.0;
      s_zero_set = false;
      s_zero_raw_rad = 0.0f;
      s_raw_rel_min = 0.0f;
      s_raw_rel_max = 0.0f;
      s_sweep_inited = false;
      break;
    default:
      break;
    }
  }

  uint16_t status = (uint16_t)kZeroStatusDisOnly;
  if (online)
  {
    status |= (uint16_t)kZeroStatusOnline;
  }
  if (s_zero_set)
  {
    status |= (uint16_t)kZeroStatusZeroSet;
  }
  if (s_zero_sampling)
  {
    status |= (uint16_t)kZeroStatusSampling;
  }
  if (s_sweep_inited)
  {
    status |= (uint16_t)kZeroStatusSweepOk;
  }
  if (s_dir_inverted)
  {
    status |= (uint16_t)kZeroStatusDirInv;
  }
  if (dm_err)
  {
    status |= (uint16_t)kZeroStatusDmErr;
  }
  if (s_ever_online && !online)
  {
    status |= (uint16_t)kZeroStatusLinkLost;
  }

  float dir_sign = s_dir_inverted ? -1.0f : 1.0f;
  float zero_raw = s_zero_set ? s_zero_raw_rad : 0.0f;
  float raw_rad = online ? fb.single_turn_angle_rad : 0.0f;
  float rel_rad = online ? (dir_sign * (raw_rad - zero_raw)) : 0.0f;
  float travel_min = s_sweep_inited ? (s_dir_inverted ? -s_raw_rel_max : s_raw_rel_min) : 0.0f;
  float travel_max = s_sweep_inited ? (s_dir_inverted ? -s_raw_rel_min : s_raw_rel_max) : 0.0f;
  float temp_max = (fb.rx_count > 0U) ? fmaxf(fb.temperature_mos_c, fb.temperature_c) : 0.0f;

  SeriaLinkStats stats = {0};
  SeriaLinkGetStats(&ctx->link, &stats);

  BringupZeroTelemetryFrame frame;
  memset(&frame, 0, sizeof(frame));
  frame.t_ms = now_ms;
  frame.status_bits = status;
  frame.raw_rad = BringupSanitizeFloat(raw_rad);
  frame.raw_deg = BringupSanitizeFloat(RadianToDegree(raw_rad));
  frame.zero_angle = BringupSanitizeFloat(dir_sign * zero_raw);
  frame.rel_rad = BringupSanitizeFloat(rel_rad);
  frame.rel_deg = BringupSanitizeFloat(RadianToDegree(rel_rad));
  frame.travel_min = BringupSanitizeFloat(travel_min);
  frame.travel_max = BringupSanitizeFloat(travel_max);
  frame.omega = BringupSanitizeFloat(online ? (dir_sign * fb.omega_rad_s) : 0.0f);
  frame.dm_err_code = (fb.rx_count > 0U) ? (float)fb.error_code : 0.0f;
  frame.temp_max = BringupSanitizeFloat(temp_max);
  frame.rx_count = fb.rx_count;
  frame.drop_count = stats.tx_drop_count;

  (void)SeriaLinkSendFrame(&ctx->link, (uint8_t *)&frame, (uint16_t)sizeof(frame));
}
