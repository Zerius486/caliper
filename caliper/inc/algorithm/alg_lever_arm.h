/**
 * @file alg_lever_arm.h
 * @brief 独立纯 C11 刚体 IMU 杆臂效应补偿器（从原 alg_motion 解耦，零底盘头文件依赖）
 */

#ifndef ALG_LEVER_ARM_H
#define ALG_LEVER_ARM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float lever_arm[3];
    float prev_lever_arm[3];
    float lever_arm_vel[3];
    float prev_lever_arm_vel[3];
    float lever_arm_acc[3];
    float prev_gyro[3];
    float gyro_dot[3];
    float diff_lpf_tau;
    bool initialized;
    bool arm_static;
  } LeverArmCompensator;

  bool LeverArmInit(LeverArmCompensator *comp, const float lever_arm[3], float diff_lpf_tau);
  void LeverArmReset(LeverArmCompensator *comp);
  bool LeverArmSetArm(LeverArmCompensator *comp, const float lever_arm[3]);
  bool LeverArmUpdate(LeverArmCompensator *comp, const float accel[3], const float gyro[3],
                      float dt, float out_accel[3]);

#ifdef __cplusplus
}
#endif

#endif // ALG_LEVER_ARM_H
