/**
 * @file alg_imu_eskf.h
 * @brief 无奇点 6 态四元数误差状态卡尔曼滤波器（ESKF，支持动态 dt 与静止 ZUPT 零速修正）
 */

#ifndef ALG_IMU_ESKF_H
#define ALG_IMU_ESKF_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_attitude.h"
#include "alg_matrix.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kEskfImuStateSize = 6U,
    kEskfImuMeasSize = 3U,
  };

  typedef struct
  {
    float dt;
    float gravity;
    Quaternion q;             // 名义姿态四元数（机体系 -> 世界系）
    float gyro_bias[3];       // 陀螺零偏（rad/s）
    float p[36];              // 6x6 误差状态协方差 [dtheta(3), dbias(3)]
    float q_diag[6];          // 过程噪声对角线
    float r_diag[3];          // 加速度计重力方向观测噪声对角线
    float corrected_gyro[3];  // 去零偏角速度（rad/s）
    float predicted_accel[3]; // 预测机体系重力比力（m/s^2）
    float accel_norm_gate;    // 动态加计自适应门限（m/s^2）
    bool initialized;
  } ImuEskfObject;

  bool ImuEskfInit(ImuEskfObject *eskf, float dt, float gravity, const float q_diag[6],
                   const float r_diag[3]);
  void ImuEskfReset(ImuEskfObject *eskf);
  bool ImuEskfSetState(ImuEskfObject *eskf, Quaternion q, const float gyro_bias[3]);
  bool ImuEskfSetEuler(ImuEskfObject *eskf, Euler euler, const float gyro_bias[3]);
  bool ImuEskfSetQr(ImuEskfObject *eskf, const float q_diag[6], const float r_diag[3]);

  /**
 * @brief 执行一拍 ESKF 预测 + 加计观测更新（dt <= 0 时使用初始化默认 eskf->dt）
 */
  AlgMatrixStatus ImuEskfUpdate(ImuEskfObject *eskf, const float accel[3], const float gyro[3],
                                float dt);

  /**
 * @brief 静止零速修正（ZUPT）：直接观测三轴陀螺零偏，使水平静止下 Yaw 零偏可观
 */
  AlgMatrixStatus ImuEskfUpdateZupt(ImuEskfObject *eskf, const float gyro[3], float zupt_r);

  void ImuEskfGetState(const ImuEskfObject *eskf, Quaternion *q_out, Euler *euler_out,
                       EulerRate *rate_out, float gyro_bias_out[3]);

#ifdef __cplusplus
}
#endif

#endif // ALG_IMU_ESKF_H
