#ifndef ALG_IMU_ESKF_H
#define ALG_IMU_ESKF_H

#include <stdint.h>

#include "alg_euler.h"
#include "alg_matrix.h"
#include "alg_quaternion.h"

enum
{
  kEskfImuStateSize = 6U,
  kEskfImuMeasSize = 3U,
  kEskfImuInputSize = 3U,
};

// 无奇点 6 态四元数误差状态卡尔曼滤波器（ESKF：q 表达名义姿态，δx = [δθ, δb]）
typedef struct
{
  float dt;                                          // 采样周期（s）
  float gravity;                                     // 重力加速度（m/s²）
  uint8_t is_inited;                                 // 初始化标志
  Quaternion q;                                      // 名义姿态四元数（机体系->世界系，ZYX FLU）
  float gyro_bias[kEskfImuInputSize];                // 陀螺零偏估计（rad/s）
  float corrected_gyro[kEskfImuInputSize];           // 扣偏后角速度（rad/s）
  float p[kEskfImuStateSize * kEskfImuStateSize];    // 误差状态协方差 P（6x6）
  float q_diag[kEskfImuStateSize];                   // 过程噪声 Q 对角线
  float r_diag[kEskfImuMeasSize];                    // 加计观测噪声 R 对角线
} ImuEskfObject;

int8_t ImuEskfInit(ImuEskfObject *eskf, float dt, float gravity);
void ImuEskfReset(ImuEskfObject *eskf);
void ImuEskfSetQr(ImuEskfObject *eskf, const float q_diag[kEskfImuStateSize],
                  const float r_diag[kEskfImuMeasSize]);
void ImuEskfSetQuaternion(ImuEskfObject *eskf, Quaternion q);
void ImuEskfSetEuler(ImuEskfObject *eskf, float roll, float pitch, float yaw);
AlgMatrixStatus ImuEskfStep(ImuEskfObject *eskf,
                            const float gyro[kEskfImuInputSize],
                            const float accel[kEskfImuMeasSize]);
AlgMatrixStatus ImuEskfUpdateZupt(ImuEskfObject *eskf,
                                  const float gyro[kEskfImuInputSize],
                                  float r_zupt);
Quaternion ImuEskfGetQuaternion(const ImuEskfObject *eskf);
void ImuEskfGetEuler(const ImuEskfObject *eskf, float *roll, float *pitch,
                     float *yaw);
void ImuEskfGetGyroBias(const ImuEskfObject *eskf,
                        float bias[kEskfImuInputSize]);
void ImuEskfGetBodyGyro(const ImuEskfObject *eskf,
                        float body_gyro[kEskfImuInputSize]);
void ImuEskfGetState(const ImuEskfObject *eskf, Euler *euler,
                     EulerRate *euler_rate);

#endif // ALG_IMU_ESKF_H
