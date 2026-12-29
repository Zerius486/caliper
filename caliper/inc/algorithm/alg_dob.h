/**
 * @file alg_dob.h
 * @brief 一阶 Q 滤波扰动观测器（DOB），纯 C11 SI 单位
 */

#ifndef ALG_DOB_H
#define ALG_DOB_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float j_motor;          // 电机转子惯量（kg·m^2，>= 0）
    float j_load;           // 输出轴侧负载惯量（kg·m^2，>= 0）
    float reduction_ratio;  // 减速比（直驱为 1，> 0）
    float torque_constant;  // 转子侧转矩常数（N·m/A，> 0）
    float sampling_time;    // 采样周期（s，> 0）
    float filter_cutoff_hz; // Q 滤波截止频率（Hz，> 0）
    float max_compensation; // 补偿电流对称上限（A，>= 0）
  } DobConfig;

  typedef struct
  {
    DobConfig config;
    float j_equivalent;
    float inv_torque_constant;
    float filter_decay;
    float filter_derivative_gain;
    float filtered_current;
    float filtered_omega;
    float estimated_disturbance;
    float compensation_current;
    bool has_sample;
    bool initialized;
  } DobObject;

  bool DobInit(DobObject *dob, const DobConfig *config);
  void DobReset(DobObject *dob);
  float DobUpdate(DobObject *dob, float actual_torque_current, float rotor_omega);

#ifdef __cplusplus
}
#endif

#endif // ALG_DOB_H
