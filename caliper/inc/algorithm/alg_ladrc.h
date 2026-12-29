/**
 * @file alg_ladrc.h
 * @brief 1 阶 / 2 阶 ZOH 离散线性自抗扰控制器（纯 SI 单位、双语义前馈与环绕角模式）
 */

#ifndef ALG_LADRC_H
#define ALG_LADRC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kLadrcOrder1st = 1U, // 1 阶（速度环）：2 维 LESO [z1=y, z2=f]
    kLadrcOrder2nd = 2U, // 2 阶（位置环）：3 维 LESO [z1=y, z2=dy/dt, z3=f]
  } LadrcOrder;

  typedef struct
  {
    LadrcOrder order;
    float omega_0;           // 观测器带宽（rad/s，> 0）
    float omega_c;           // 控制器带宽（rad/s，> 0）
    float b0;                // 标称控制增益估计（> 0）
    float dt;                // 离散采样周期（s，> 0）
    float output_max;        // 输出对称限幅（> 0）
    bool angle_wrap_enabled; // 连续环绕角模式（2 阶位置环 [-π, π) 折叠）
  } LadrcConfig;

  typedef struct
  {
    LadrcOrder order;
    float omega_0;
    float omega_c;
    float b0;
    float inv_b0;
    float dt;
    float output_max;
    bool angle_wrap_enabled;

    // ZOH 离散增益（含 2 阶速度辅助降阶 ESO 增益 lv1/lv2）
    float l1;
    float l2;
    float l3;
    float lv1;
    float lv2;
    float kp;
    float kd;

    // LESO 状态与输出跟踪
    float z1;
    float z2;
    float z3;
    float u_prev;
    float last_dist_ff;
    float output;
    bool is_saturated;
    bool is_first_run;
    bool initialized;
  } LadrcObject;

  void LadrcConfigInit(LadrcConfig *cfg, LadrcOrder order, float dt_s);
  bool LadrcInit(LadrcObject *ladrc, const LadrcConfig *cfg);
  void LadrcReset(LadrcObject *ladrc);
  bool LadrcSetBandwidths(LadrcObject *ladrc, float omega_0, float omega_c);
  bool LadrcSetB0(LadrcObject *ladrc, float b0);
  bool LadrcSetDt(LadrcObject *ladrc, float dt_s);
  void LadrcSetAngleWrap(LadrcObject *ladrc, bool enabled);
  void LadrcTrackOutput(LadrcObject *ladrc, float actual_ladrc_u);
  void LadrcTrackTotalOutput(LadrcObject *ladrc, float actual_total_output);

  float LadrcCalculate(LadrcObject *ladrc, float ref, float feedback);
  float LadrcCalculateFull(LadrcObject *ladrc, float ref, float feedback, float ref_accel_ff,
                           float dist_ff);

  /**
   * @brief 2 阶速度辅助降阶 ZOH LADRC（云台陀螺/达妙角速度直测场景，降观测相位滞后与高频放噪）
   */
  float LadrcCalculateWithVelocity(LadrcObject *ladrc, float ref_pos, float feedback_pos,
                                   float ref_vel, float feedback_vel, float ref_accel_ff,
                                   float dist_ff);

#ifdef __cplusplus
}
#endif

#endif // ALG_LADRC_H
