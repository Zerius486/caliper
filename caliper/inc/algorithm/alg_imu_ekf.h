#ifndef ALG_IMU_EKF_H
#define ALG_IMU_EKF_H
#include "alg_euler.h"
#include "alg_matrix.h"

enum
{
  kEkfImuStateSize = 6U,
  kEkfImuMeasSize = 3U,
  kEkfImuInputSize = 3U,
};

// IMU EKF结构体
typedef struct
{
  float dt;                        // 采样时间（s）
  float gravity;                   // 重力加速度（m/s²）
  uint8_t is_inited;               // 初始化标志
  AlgMatrix x;       // 当前状态
  AlgMatrix x_minus; // 预测状态
  AlgMatrix p;       // 当前协方差
  AlgMatrix p_minus; // 预测协方差
  AlgMatrix f;       // 状态雅可比 F
  AlgMatrix f_t;     // F 转置
  AlgMatrix h;       // 观测雅可比 H
  AlgMatrix h_t;     // H 转置
  AlgMatrix q;       // 过程噪声
  AlgMatrix r;       // 观测噪声
  AlgMatrix k;       // 卡尔曼增益
  AlgMatrix s;       // 创新协方差
  AlgMatrix i;       // 单位阵
  AlgMatrix z;       // 观测向量
  AlgMatrix z_pred;  // 预测观测
  AlgMatrix y;       // 创新向量
  AlgMatrix temp_xx_1;
  AlgMatrix temp_xx_2;
  AlgMatrix temp_xz;
  AlgMatrix temp_zx;
  AlgMatrix temp_zz;
  AlgMatrix temp_x1;
  float x_data[kEkfImuStateSize];
  float x_minus_data[kEkfImuStateSize];
  float p_data[kEkfImuStateSize * kEkfImuStateSize];
  float p_minus_data[kEkfImuStateSize * kEkfImuStateSize];
  float f_data[kEkfImuStateSize * kEkfImuStateSize];
  float f_t_data[kEkfImuStateSize * kEkfImuStateSize];
  float h_data[kEkfImuMeasSize * kEkfImuStateSize];
  float h_t_data[kEkfImuStateSize * kEkfImuMeasSize];
  float q_data[kEkfImuStateSize * kEkfImuStateSize];
  float r_data[kEkfImuMeasSize * kEkfImuMeasSize];
  float k_data[kEkfImuStateSize * kEkfImuMeasSize];
  float s_data[kEkfImuMeasSize * kEkfImuMeasSize];
  float i_data[kEkfImuStateSize * kEkfImuStateSize];
  float z_data[kEkfImuMeasSize];
  float z_pred_data[kEkfImuMeasSize];
  float y_data[kEkfImuMeasSize];
  float temp_xx_1_data[kEkfImuStateSize * kEkfImuStateSize];
  float temp_xx_2_data[kEkfImuStateSize * kEkfImuStateSize];
  float temp_xz_data[kEkfImuStateSize * kEkfImuMeasSize];
  float temp_zx_data[kEkfImuMeasSize * kEkfImuStateSize];
  float temp_zz_data[kEkfImuMeasSize * kEkfImuMeasSize];
  float temp_x1_data[kEkfImuStateSize];
  float corrected_gyro_data[kEkfImuInputSize];
} ImuEkfObject;
int8_t ImuEkfInit(ImuEkfObject *ekf, float dt, float gravity);
void ImuEkfReset(ImuEkfObject *ekf);
void ImuEkfSetQr(ImuEkfObject *ekf, const float q_diag[kEkfImuStateSize],
                 const float r_diag[kEkfImuMeasSize]);
void ImuEkfSetEuler(ImuEkfObject *ekf, float roll, float pitch, float yaw);
AlgMatrixStatus ImuEkfStep(ImuEkfObject *ekf,
                           const float gyro[kEkfImuInputSize],
                           const float accel[kEkfImuMeasSize]);
AlgMatrixStatus ImuEkfUpdateZupt(ImuEkfObject *ekf,
                                 const float gyro[kEkfImuInputSize],
                                 float r_zupt);
void ImuEkfGetEuler(const ImuEkfObject *ekf, float *roll, float *pitch,
                    float *yaw);
void ImuEkfGetGyroBias(const ImuEkfObject *ekf, float bias[kEkfImuInputSize]);
void ImuEkfGetState(const ImuEkfObject *ekf, Euler *euler,
                    EulerRate *euler_rate);
#endif // ALG_IMU_EKF_H
