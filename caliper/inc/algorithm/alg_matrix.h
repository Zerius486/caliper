/**
 * @file alg_matrix.h
 * @brief 纯 C11 单精度浮点矩阵运算与 SPD 3x3 Cholesky 求逆
 */

#ifndef ALG_MATRIX_H
#define ALG_MATRIX_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kAlgMatrixMaxInverseDim = 8U,
  };

  typedef enum
  {
    kAlgMatrixOk = 0,
    kAlgMatrixNullPointer = -1,
    kAlgMatrixSizeMismatch = -2,
    kAlgMatrixSingular = -3,
    kAlgMatrixNotSupported = -4,
  } AlgMatrixStatus;

  typedef struct
  {
    uint16_t num_rows;
    uint16_t num_cols;
    float *data;
  } AlgMatrix;

  void AlgMatrixInit(AlgMatrix *mat, uint16_t rows, uint16_t cols, float *data);
  AlgMatrixStatus AlgMatrixAdd(const AlgMatrix *a, const AlgMatrix *b, AlgMatrix *dst);
  AlgMatrixStatus AlgMatrixSub(const AlgMatrix *a, const AlgMatrix *b, AlgMatrix *dst);
  AlgMatrixStatus AlgMatrixMult(const AlgMatrix *a, const AlgMatrix *b, AlgMatrix *dst);
  AlgMatrixStatus AlgMatrixTrans(const AlgMatrix *src, AlgMatrix *dst);
  AlgMatrixStatus AlgMatrixScale(const AlgMatrix *src, float scale, AlgMatrix *dst);
  AlgMatrixStatus AlgMatrixInverse(const AlgMatrix *src, AlgMatrix *dst);

  /**
 * @brief 尺度无关对称正定 3x3 Cholesky 求逆（专为 ESKF/KF 观测新息协方差优化）
 */
  AlgMatrixStatus AlgMatrixCholeskyInverse3x3(const float sym3[9], float inv3[9]);

#ifdef __cplusplus
}
#endif

#endif // ALG_MATRIX_H
