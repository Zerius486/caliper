#ifndef ALG_KF_H
#define ALG_KF_H
#include "alg_matrix.h"
#include "stdint.h"
// 卡尔曼滤波器结构体
typedef struct
{
  uint8_t xhat_size;                  // 状态向量大小
  uint8_t u_size;                     // 控制向量大小
  uint8_t z_size;                     // 观测向量大小
  AlgMatrix xhat;       // 状态估计
  AlgMatrix xhat_minus; // 先验状态估计
  AlgMatrix u;          // 控制输入
  AlgMatrix z;          // 观测值
  AlgMatrix k;          // 卡尔曼增益
  AlgMatrix p;          // 误差协方差矩阵
  AlgMatrix p_minus;    // 先验误差协方差矩阵
  AlgMatrix f;          // 状态转移矩阵
  AlgMatrix f_t;        // 状态转移矩阵的转置
  AlgMatrix b;          // 控制输入矩阵
  AlgMatrix h;          // 观测矩阵
  AlgMatrix h_t;        // 观测矩阵的转置
  AlgMatrix r;          // 观测噪声协方差矩阵
  AlgMatrix q;          // 过程噪声协方差矩阵
  AlgMatrix s;          // 创新协方差
  AlgMatrix i;          // 单位阵 I
  AlgMatrix temp_xx_1;  // x*x 临时矩阵1
  AlgMatrix temp_xx_2;  // x*x 临时矩阵2
  AlgMatrix temp_xz;    // x*z 临时矩阵
  AlgMatrix temp_zx;    // z*x 临时矩阵
  AlgMatrix temp_zz;    // z*z 临时矩阵
  AlgMatrix temp_x1;    // x*1 临时向量
  AlgMatrix temp_z1;    // z*1 临时向量
  float *xhat_data;
  float *xhat_minus_data;
  float *u_data;
  float *z_data;
  float *k_data;
  float *p_data;
  float *p_minus_data;
  float *f_data;
  float *f_t_data;
  float *b_data;
  float *h_data;
  float *h_t_data;
  float *r_data;
  float *q_data;
  float *s_data;
  float *i_data;
  float *temp_xx_1_data;
  float *temp_xx_2_data;
  float *temp_xz_data;
  float *temp_zx_data;
  float *temp_zz_data;
  float *temp_x1_data;
  float *temp_z1_data;
  uint8_t is_inited; // 初始化标志
} KfObject;
uint32_t KfWorkspaceSize(uint8_t xhat_size, uint8_t u_size, uint8_t z_size);
int8_t KfInit(KfObject *kf, uint8_t xhat_size, uint8_t u_size, uint8_t z_size,
              float *workspace, uint32_t workspace_size);
void KfDeinit(KfObject *kf);
AlgMatrixStatus KfPredict(KfObject *kf);
AlgMatrixStatus KfUpdate(KfObject *kf, const float *z_measurement);
AlgMatrixStatus KfStep(KfObject *kf, const float *u,
                       const float *z_measurement);
#endif // ALG_KF_H
