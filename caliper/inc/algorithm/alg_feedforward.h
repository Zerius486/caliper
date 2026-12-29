/**
 * @file alg_feedforward.h
 * @brief 云台双级前馈（速度/惯量加速度/粘滞/平滑库仑/重力），支持与 Sysid 模型联动
 */

#ifndef ALG_FEEDFORWARD_H
#define ALG_FEEDFORWARD_H

#include <stdbool.h>

#include "alg_sysid.h"

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    bool enabled;
    bool enable_velocity_ff;
    bool enable_dynamic_ff;
    bool enable_gravity_ff;

    float kv_vel;
    float ka_acc;
    float kv_viscous;
    float kc_coulomb;
    float coulomb_smooth_omega;

    float kg_gravity;
    float gravity_zero_angle;

    float omega_ff_limit;
    float acc_ff_limit;
    float output_ff_limit;
    float lpf_cutoff_hz;
  } GimbalFeedforwardConfig;

  typedef struct
  {
    float omega_ff;
    float accel_ff;
    float dist_ff;
    float output_ff;
  } GimbalFeedforwardOutput;

  typedef struct
  {
    GimbalFeedforwardConfig config;
    float omega_filtered;
    float accel_filtered;
    GimbalFeedforwardOutput last_output;
    bool initialized;
  } GimbalFeedforward;

  void GimbalFeedforwardConfigInit(GimbalFeedforwardConfig *cfg);
  bool GimbalFeedforwardInit(GimbalFeedforward *ff, const GimbalFeedforwardConfig *config);
  void GimbalFeedforwardReset(GimbalFeedforward *ff);
  void GimbalFeedforwardSetEnabled(GimbalFeedforward *ff, bool enabled);
  bool GimbalFeedforwardLoadSysidModel(GimbalFeedforward *ff, const SysidModel *model,
                                       float torque_constant);
  GimbalFeedforwardOutput GimbalFeedforwardCalculate(GimbalFeedforward *ff, float target_omega,
                                                     float target_accel, float current_angle,
                                                     float dt);

#ifdef __cplusplus
}
#endif

#endif // ALG_FEEDFORWARD_H
