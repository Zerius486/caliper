#ifndef ALG_MATRIX_H
#define ALG_MATRIX_H

#include <stdint.h>

enum
{
  kAlgMatrixMaxInverseDim = 8U,
};

typedef enum
{
  kAlgMatrixOk = 0,
  kAlgMatrixArgError = -1,
  kAlgMatrixLengthError = -2,
  kAlgMatrixSizeMismatch = -3,
  kAlgMatrixSingular = -4,
} AlgMatrixStatus;

// 单精度浮点矩阵视图（行优先存储，不拥有底层缓冲区）
typedef struct
{
  uint16_t rows;
  uint16_t cols;
  float *data;
} AlgMatrix;

void AlgMatrixInit(AlgMatrix *mat, uint16_t rows, uint16_t cols, float *data);
AlgMatrixStatus AlgMatrixAdd(const AlgMatrix *a, const AlgMatrix *b,
                             AlgMatrix *dst);
AlgMatrixStatus AlgMatrixSub(const AlgMatrix *a, const AlgMatrix *b,
                             AlgMatrix *dst);
AlgMatrixStatus AlgMatrixMult(const AlgMatrix *a, const AlgMatrix *b,
                              AlgMatrix *dst);
AlgMatrixStatus AlgMatrixTrans(const AlgMatrix *src, AlgMatrix *dst);
AlgMatrixStatus AlgMatrixInverse(const AlgMatrix *src, AlgMatrix *dst);

#endif // ALG_MATRIX_H
