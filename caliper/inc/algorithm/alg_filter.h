/**
 * @file alg_filter.h
 * @brief 统一一维信号滤波库：一阶 LPF、二阶 Biquad（真 Butterworth / 陷波）、5 点中值、Fhan TD
 */

#ifndef ALG_FILTER_H
#define ALG_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kMedianWindowSize = 5U,
  };

  typedef struct
  {
    float alpha;
    float prev_output;
    bool initialized;
  } Lpf1stObject;

  /**
 * @brief 标准二阶 IIR 双二阶滤波器（Direct Form II Transposed）
 *        H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 */
  typedef struct
  {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float z1;
    float z2;
    bool valid;
  } BiquadObject;

  typedef struct
  {
    float window[kMedianWindowSize];
    uint8_t index;
    uint8_t count;
  } MedianFilterObject;

  typedef struct
  {
    float r;  // 跟踪加速度上限（> 0）
    float h;  // 滤波因子（> 0）
    float x1; // 平滑位置输出
    float x2; // 平滑微分输出
    bool valid;
  } TdNlObject;

  /* ---- 一阶低通滤波器 ---- */
  bool Lpf1stInit(Lpf1stObject *lpf, float alpha);
  bool Lpf1stInitCutoff(Lpf1stObject *lpf, float fc_hz, float fs_hz);
  void Lpf1stReset(Lpf1stObject *lpf, float init_value);
  float Lpf1stUpdate(Lpf1stObject *lpf, float input);

  /* ---- 二阶 Biquad（真 Butterworth 低通 / 陷波） ---- */
  bool BiquadInitButterworthLpf(BiquadObject *bq, float fc_hz, float fs_hz);
  bool BiquadInitNotch(BiquadObject *bq, float f0_hz, float q, float fs_hz);
  void BiquadReset(BiquadObject *bq, float init_value);
  float BiquadUpdate(BiquadObject *bq, float input);

  /* ---- 5 点无分支中值滤波器 ---- */
  bool MedianFilterInit(MedianFilterObject *mf);
  void MedianFilterReset(MedianFilterObject *mf);
  float MedianFilterUpdate(MedianFilterObject *mf, float input);

  /* ---- Fhan 非线性跟踪微分器 ---- */
  bool TdNlInit(TdNlObject *td, float r, float h);
  void TdNlReset(TdNlObject *td, float x1, float x2);
  bool TdNlUpdate(TdNlObject *td, float target, float dt);

#ifdef __cplusplus
}
#endif

#endif // ALG_FILTER_H
