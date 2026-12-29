#include "alg_conversion.h"

static const float kRpmToRadS = ALG_PI_F / 30.0f;
static const float kRadSToRpm = 30.0f / ALG_PI_F;
static const float kRadToDeg = 180.0f / ALG_PI_F;
static const float kDegToRad = ALG_PI_F / 180.0f;
static const float kEncoder13Max = 8192.0f;

float RpmToRadS(float rpm)
{
  return isfinite(rpm) ? (rpm * kRpmToRadS) : 0.0f;
}

float RadSToRpm(float rad_s)
{
  return isfinite(rad_s) ? (rad_s * kRadSToRpm) : 0.0f;
}

float RadianToDegree(float rad)
{
  return isfinite(rad) ? (rad * kRadToDeg) : 0.0f;
}

float DegreeToRadian(float deg)
{
  return isfinite(deg) ? (deg * kDegToRad) : 0.0f;
}

float EncoderToRadian(uint16_t encoder)
{
  return ((float)(encoder & 0x1FFFU) * ALG_TWO_PI_F) / kEncoder13Max;
}

float EncoderToDegree(uint16_t encoder)
{
  return ((float)(encoder & 0x1FFFU) * 360.0f) / kEncoder13Max;
}

float EncoderBitsToRadian(uint32_t raw, uint8_t bits)
{
  if (bits == 0U || bits > 24U)
  {
    return 0.0f;
  }
  uint32_t counts = 1UL << bits;
  uint32_t masked = raw & (counts - 1UL);
  return ((float)masked * ALG_TWO_PI_F) / (float)counts;
}
