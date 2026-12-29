/**
 * @file alg_pid.h
 * @brief 并联 PID 控制器（直接积分 i_out 免 1kHz 除法、D 项低通、环绕角模式、饱和标志与无扰调参）
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float kp;
    float ki;
    float kd;
    float kff;
    float sampling_time;               // 采样周期（s，> 0）
    float output_max;                  // 输出对称限幅（> 0）
    float integral_max;                // 积分输出幅值上限（与 output 同量纲，>= 0）
    float d_lpf_alpha;                 // 微分项一阶低通系数 (0, 1]（0 或 1 表示不滤波）
    float deadband_threshold;          // 输出死区阈值（>= 0）
    float integral_separate_threshold; // 积分分离误差阈值（>= 0）
    bool derivative_on_feedback;       // 微分先行（抑制设定值阶跃微分冲击）
    bool integral_separate_enabled;    // 误差超阈值时暂停积分
    bool angle_wrap_enabled;           // 连续环绕角模式（误差按 [-π, π) 折叠）
  } PidConfig;

  typedef struct
  {
    float kp;
    float ki;
    float kd;
    float kff;
    float sampling_time;
    float inv_dt;
    float output_max;
    float integral_max;
    float d_lpf_alpha;
    float deadband_threshold;
    float integral_separate_threshold;
    bool derivative_on_feedback;
    bool integral_separate_enabled;
    bool angle_wrap_enabled;

    float target;
    float previous_target;
    float feedback;
    float previous_feedback;
    float error;
    float previous_error;
    float last_d_error;
    float p_out;
    float i_out;
    float d_out;
    float ff_out;
    float raw_output;
    float output;
    bool is_saturated;
    bool is_first_run;
    bool initialized;
  } PidObject;

  void PidConfigInit(PidConfig *cfg);
  bool PidInit(PidObject *pid, const PidConfig *cfg);
  void PidReset(PidObject *pid);
  bool PidSetGains(PidObject *pid, float kp, float ki, float kd);
  bool PidSetLimits(PidObject *pid, float output_max, float integral_max);
  void PidTrackOutput(PidObject *pid, float output_delta);
  float PidCalculate(PidObject *pid, float target, float feedback);

#ifdef __cplusplus
}
#endif

#endif // ALG_PID_H
