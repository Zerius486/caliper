/**
 * @file alg_conversion.h
 * @brief 纯 C11 单位换算、编码器转换与通用标量数学内联工具
 */

#ifndef ALG_CONVERSION_H
#define ALG_CONVERSION_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define ALG_PI_F 3.14159265358979323846f
#define ALG_TWO_PI_F 6.28318530717958647692f
#define ALG_HALF_PI_F 1.57079632679489661923f

  static inline float MathClamp(float value, float min_val, float max_val)
  {
    if (!isfinite(value))
    {
      return 0.0f;
    }
    if (value < min_val)
    {
      return min_val;
    }
    if (value > max_val)
    {
      return max_val;
    }
    return value;
  }

  static inline float MathDeadband(float value, float threshold)
  {
    if (!isfinite(value) || !isfinite(threshold))
    {
      return 0.0f;
    }
    float th = fabsf(threshold);
    return (fabsf(value) < th) ? 0.0f : value;
  }

  static inline float MathSign(float value)
  {
    if (!isfinite(value) || value == 0.0f)
    {
      return 0.0f;
    }
    return (value > 0.0f) ? 1.0f : -1.0f;
  }

  static inline float MathWrapPi(float angle)
  {
    if (!isfinite(angle))
    {
      return 0.0f;
    }
    float wrapped = fmodf(angle + ALG_PI_F, ALG_TWO_PI_F);
    if (wrapped < 0.0f)
    {
      wrapped += ALG_TWO_PI_F;
    }
    wrapped -= ALG_PI_F;
    if (wrapped >= ALG_PI_F)
    {
      wrapped -= ALG_TWO_PI_F;
    }
    return wrapped;
  }

  static inline float MathWrap2Pi(float angle)
  {
    if (!isfinite(angle))
    {
      return 0.0f;
    }
    float wrapped = fmodf(angle, ALG_TWO_PI_F);
    if (wrapped < 0.0f)
    {
      wrapped += ALG_TWO_PI_F;
    }
    // 防止极小负数（如 -1e-9f）在 float32 加 2π 后舍入到闭端点 2π
    if (wrapped >= ALG_TWO_PI_F)
    {
      wrapped = 0.0f;
    }
    return wrapped;
  }

  static inline float MathAngleDiff(float target, float current)
  {
    if (!isfinite(target) || !isfinite(current))
    {
      return 0.0f;
    }
    return MathWrapPi(target - current);
  }

  float RpmToRadS(float rpm);
  float RadSToRpm(float rad_s);
  float RadianToDegree(float rad);
  float DegreeToRadian(float deg);
  float EncoderToRadian(uint16_t encoder);
  float EncoderToDegree(uint16_t encoder);
  float EncoderBitsToRadian(uint32_t raw, uint8_t bits);

#ifdef __cplusplus
}
#endif

#endif // ALG_CONVERSION_H
