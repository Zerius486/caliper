/**
 * @file alg_kf.h
 * @brief 通用离散线性卡尔曼滤波器（零堆分配、Joseph 稳定协方差更新）
 */

#ifndef ALG_KF_H
#define ALG_KF_H

#include "alg_matrix.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    uint8_t xhat_size;
    uint8_t u_size;
    uint8_t z_size;

    AlgMatrix xhat;
    AlgMatrix xhat_minus;
    AlgMatrix u;
    AlgMatrix z;
    AlgMatrix k;
    AlgMatrix p;
    AlgMatrix p_minus;
    AlgMatrix f;
    AlgMatrix f_t;
    AlgMatrix b;
    AlgMatrix h;
    AlgMatrix h_t;
    AlgMatrix r;
    AlgMatrix q;
    AlgMatrix s;
    AlgMatrix i;
    AlgMatrix temp_xx_1;
    AlgMatrix temp_xx_2;
    AlgMatrix temp_xz;
    AlgMatrix temp_zx;
    AlgMatrix temp_zz;
    AlgMatrix temp_x1;
    AlgMatrix temp_z1;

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

    bool is_inited;
  } KfObject;

  uint32_t KfWorkspaceSize(uint8_t xhat_size, uint8_t u_size, uint8_t z_size);
  bool KfInit(KfObject *kf, uint8_t xhat_size, uint8_t u_size, uint8_t z_size, float *workspace,
              uint32_t workspace_size);
  void KfReset(KfObject *kf);
  void KfDeinit(KfObject *kf);
  AlgMatrixStatus KfPredict(KfObject *kf);
  AlgMatrixStatus KfUpdate(KfObject *kf, const float *z_measurement);
  AlgMatrixStatus KfStep(KfObject *kf, const float *u, const float *z_measurement);

#ifdef __cplusplus
}
#endif

#endif // ALG_KF_H
