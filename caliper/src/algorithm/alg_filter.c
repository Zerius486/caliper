#include "alg_filter.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

/* ======================== 一阶低通滤波器 ======================== */

bool Lpf1stInit(Lpf1stObject *lpf, float alpha)
{
  if (lpf == NULL || !isfinite(alpha) || !(alpha > 0.0f && alpha <= 1.0f))
  {
    return false;
  }
  lpf->alpha = alpha;
  lpf->prev_output = 0.0f;
  lpf->initialized = false;
  return true;
}

bool Lpf1stInitCutoff(Lpf1stObject *lpf, float fc_hz, float fs_hz)
{
  if (lpf == NULL || !isfinite(fc_hz) || !isfinite(fs_hz) || !(fc_hz > 0.0f) || !(fs_hz > 0.0f) ||
      fc_hz >= 0.5f * fs_hz)
  {
    return false;
  }
  float dt = 1.0f / fs_hz;
  float rc = 1.0f / (ALG_TWO_PI_F * fc_hz);
  float alpha = dt / (rc + dt);
  return Lpf1stInit(lpf, alpha);
}

void Lpf1stReset(Lpf1stObject *lpf, float init_value)
{
  if (lpf == NULL)
  {
    return;
  }
  lpf->prev_output = isfinite(init_value) ? init_value : 0.0f;
  lpf->initialized = true;
}

float Lpf1stUpdate(Lpf1stObject *lpf, float input)
{
  if (lpf == NULL)
  {
    return isfinite(input) ? input : 0.0f;
  }
  if (!isfinite(input))
  {
    return lpf->prev_output;
  }
  if (!lpf->initialized)
  {
    lpf->prev_output = input;
    lpf->initialized = true;
    return input;
  }
  float out = lpf->alpha * input + (1.0f - lpf->alpha) * lpf->prev_output;
  lpf->prev_output = out;
  return out;
}

/* ======================== 标准二阶 Biquad 滤波器 ======================== */

bool BiquadInitButterworthLpf(BiquadObject *bq, float fc_hz, float fs_hz)
{
  if (bq == NULL)
  {
    return false;
  }
  memset(bq, 0, sizeof(*bq));
  if (!isfinite(fc_hz) || !isfinite(fs_hz) || !(fc_hz > 0.0f) || !(fs_hz > 0.0f) ||
      fc_hz >= 0.499f * fs_hz)
  {
    return false;
  }

  // 标准双线性变换二阶 Butterworth 低通（Q = 1/sqrt(2)，极点严格位于单位圆内右半平面/共轭对）
  float omega = ALG_TWO_PI_F * (fc_hz / fs_hz);
  float sn = sinf(omega);
  float cs = cosf(omega);
  float alpha = sn * 0.7071067811865475244f; // sin(w) / (2 * Q), Q = sqrt(2)/2 -> 2Q = sqrt(2)
  float a0 = 1.0f + alpha;
  if (!(a0 > 0.0f) || !isfinite(a0))
  {
    return false;
  }
  float inv_a0 = 1.0f / a0;
  float one_minus_cs = 1.0f - cs;

  bq->b0 = (0.5f * one_minus_cs) * inv_a0;
  bq->b1 = one_minus_cs * inv_a0;
  bq->b2 = bq->b0;
  bq->a1 = (-2.0f * cs) * inv_a0;
  bq->a2 = (1.0f - alpha) * inv_a0;
  bq->z1 = 0.0f;
  bq->z2 = 0.0f;
  bq->valid = true;
  return true;
}

bool BiquadInitNotch(BiquadObject *bq, float f0_hz, float q, float fs_hz)
{
  if (bq == NULL)
  {
    return false;
  }
  memset(bq, 0, sizeof(*bq));
  if (!isfinite(f0_hz) || !isfinite(q) || !isfinite(fs_hz) || !(f0_hz > 0.0f) || !(q > 0.0f) ||
      !(fs_hz > 0.0f) || f0_hz >= 0.499f * fs_hz)
  {
    return false;
  }

  float omega = ALG_TWO_PI_F * (f0_hz / fs_hz);
  float sn = sinf(omega);
  float cs = cosf(omega);
  float alpha = sn / (2.0f * q);
  float a0 = 1.0f + alpha;
  if (!(a0 > 0.0f) || !isfinite(a0))
  {
    return false;
  }
  float inv_a0 = 1.0f / a0;

  bq->b0 = inv_a0;
  bq->b1 = (-2.0f * cs) * inv_a0;
  bq->b2 = inv_a0;
  bq->a1 = bq->b1;
  bq->a2 = (1.0f - alpha) * inv_a0;
  bq->z1 = 0.0f;
  bq->z2 = 0.0f;
  bq->valid = true;
  return true;
}

void BiquadReset(BiquadObject *bq, float init_value)
{
  if (bq == NULL || !bq->valid)
  {
    return;
  }
  float v = isfinite(init_value) ? init_value : 0.0f;
  // Direct Form II Transposed 稳态平衡初值，避免重置瞬态台阶
  bq->z1 = (bq->b1 + bq->b2 - bq->a1 - bq->a2) * v;
  bq->z2 = (bq->b2 - bq->a2) * v;
}

float BiquadUpdate(BiquadObject *bq, float input)
{
  if (bq == NULL)
  {
    return isfinite(input) ? input : 0.0f;
  }
  if (!bq->valid)
  {
    return isfinite(input) ? input : 0.0f;
  }
  if (!isfinite(input))
  {
    return bq->z1;
  }

  float out = bq->b0 * input + bq->z1;
  bq->z1 = bq->b1 * input - bq->a1 * out + bq->z2;
  bq->z2 = bq->b2 * input - bq->a2 * out;
  return out;
}

/* ======================== 5 点无分支中值滤波器 ======================== */

static inline void SortPair(float *a, float *b)
{
  float lo = fminf(*a, *b);
  float hi = fmaxf(*a, *b);
  *a = lo;
  *b = hi;
}

bool MedianFilterInit(MedianFilterObject *mf)
{
  if (mf == NULL)
  {
    return false;
  }
  memset(mf, 0, sizeof(*mf));
  return true;
}

void MedianFilterReset(MedianFilterObject *mf)
{
  if (mf == NULL)
  {
    return;
  }
  memset(mf, 0, sizeof(*mf));
}

float MedianFilterUpdate(MedianFilterObject *mf, float input)
{
  if (mf == NULL)
  {
    return isfinite(input) ? input : 0.0f;
  }
  if (!isfinite(input))
  {
    return (mf->count > 0U) ? mf->window[(mf->index + kMedianWindowSize - 1U) % kMedianWindowSize]
                            : 0.0f;
  }

  mf->window[mf->index] = input;
  mf->index = (uint8_t)((mf->index + 1U) % kMedianWindowSize);
  if (mf->count < kMedianWindowSize)
  {
    mf->count++;
    if (mf->count < kMedianWindowSize)
    {
      // 窗口未满时对前 count 个元素做极小规模插入排序取中位
      float tmp[kMedianWindowSize];
      for (uint8_t i = 0U; i < mf->count; ++i)
      {
        tmp[i] = mf->window[i];
      }
      for (uint8_t i = 1U; i < mf->count; ++i)
      {
        float key = tmp[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && tmp[j] > key)
        {
          tmp[j + 1] = tmp[j];
          j--;
        }
        tmp[j + 1] = key;
      }
      return tmp[mf->count / 2U];
    }
  }

  // 6 比较器最优 5 元素中值选择网络（编译为 Cortex-M7 VMINNM/VMAXNM 无分支指令）
  float a = mf->window[0];
  float b = mf->window[1];
  float c = mf->window[2];
  float d = mf->window[3];
  float e = mf->window[4];

  SortPair(&a, &b);
  SortPair(&c, &d);
  if (a > c)
  {
    float t = a;
    a = c;
    c = t;
    t = b;
    b = d;
    d = t;
  }
  SortPair(&b, &e);
  if (b > c)
  {
    return fminf(b, d);
  }
  return fminf(c, e);
}

/* ======================== Fhan 非线性跟踪微分器 ======================== */

bool TdNlInit(TdNlObject *td, float r, float h)
{
  if (td == NULL)
  {
    return false;
  }
  memset(td, 0, sizeof(*td));
  if (!isfinite(r) || !isfinite(h) || !(r > 0.0f) || !(h > 0.0f))
  {
    return false;
  }
  float d = r * h * h;
  if (!isfinite(d) || !(d > 0.0f))
  {
    return false;
  }
  td->r = r;
  td->h = h;
  td->valid = true;
  return true;
}

void TdNlReset(TdNlObject *td, float x1, float x2)
{
  if (td == NULL)
  {
    return;
  }
  td->x1 = isfinite(x1) ? x1 : 0.0f;
  td->x2 = isfinite(x2) ? x2 : 0.0f;
}

bool TdNlUpdate(TdNlObject *td, float target, float dt)
{
  if (td == NULL || !td->valid || !isfinite(target) || !isfinite(dt) || !(dt > 0.0f))
  {
    return false;
  }

  float r = td->r;
  float h = td->h;
  float d = r * h * h;
  float a0 = h * td->x2;
  float y = (td->x1 - target) + a0;
  float radicand = d * (d + 8.0f * fabsf(y));
  if (!isfinite(radicand) || radicand < 0.0f)
  {
    return false;
  }
  float a1 = sqrtf(radicand);
  float a2 = a0 + MathSign(y) * 0.5f * (a1 - d);
  float sy = 0.5f * (MathSign(y + d) - MathSign(y - d));
  float a = (a0 + y - a2) * sy + a2;
  float sa = 0.5f * (MathSign(a + d) - MathSign(a - d));
  float fh = -r * ((a / d) - MathSign(a)) * sa - r * MathSign(a);

  if (!isfinite(fh))
  {
    return false;
  }

  td->x1 += dt * td->x2;
  td->x2 += dt * fh;
  return true;
}
