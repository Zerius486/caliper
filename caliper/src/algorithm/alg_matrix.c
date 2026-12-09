#include "alg_matrix.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

static bool AlgMatrixHasData(const AlgMatrix *mat)
{
  return (mat != NULL) && (mat->data != NULL) && (mat->rows > 0U) &&
         (mat->cols > 0U);
}

static bool AlgMatrixAllFinite(const float *data, uint32_t count)
{
  for (uint32_t i = 0U; i < count; ++i)
  {
    if (!isfinite(data[i]))
    {
      return false;
    }
  }
  return true;
}

static AlgMatrixStatus AlgMatrixElementWise(const AlgMatrix *a,
                                            const AlgMatrix *b, AlgMatrix *dst,
                                            bool subtract)
{
  if (!AlgMatrixHasData(a) || !AlgMatrixHasData(b) || !AlgMatrixHasData(dst))
  {
    return kAlgMatrixArgError;
  }
  if ((a->rows != b->rows) || (a->cols != b->cols) ||
      (a->rows != dst->rows) || (a->cols != dst->cols))
  {
    return kAlgMatrixSizeMismatch;
  }

  uint32_t count = (uint32_t)a->rows * (uint32_t)a->cols;
  if (subtract)
  {
    for (uint32_t i = 0U; i < count; ++i)
    {
      dst->data[i] = a->data[i] - b->data[i];
    }
  }
  else
  {
    for (uint32_t i = 0U; i < count; ++i)
    {
      dst->data[i] = a->data[i] + b->data[i];
    }
  }
  return kAlgMatrixOk;
}

/**
 * @brief 绑定矩阵维度与外部数据缓冲区
 */
void AlgMatrixInit(AlgMatrix *mat, uint16_t rows, uint16_t cols, float *data)
{
  if (mat == NULL)
  {
    return;
  }
  mat->rows = rows;
  mat->cols = cols;
  mat->data = data;
}

/**
 * @brief 矩阵加法：dst = a + b（支持原地覆盖）
 */
AlgMatrixStatus AlgMatrixAdd(const AlgMatrix *a, const AlgMatrix *b,
                             AlgMatrix *dst)
{
  return AlgMatrixElementWise(a, b, dst, false);
}

/**
 * @brief 矩阵减法：dst = a - b（支持原地覆盖）
 */
AlgMatrixStatus AlgMatrixSub(const AlgMatrix *a, const AlgMatrix *b,
                             AlgMatrix *dst)
{
  return AlgMatrixElementWise(a, b, dst, true);
}

/**
 * @brief 矩阵乘法：dst = a * b（不允许 dst 与输入缓冲区混叠）
 */
AlgMatrixStatus AlgMatrixMult(const AlgMatrix *a, const AlgMatrix *b,
                              AlgMatrix *dst)
{
  if (!AlgMatrixHasData(a) || !AlgMatrixHasData(b) || !AlgMatrixHasData(dst))
  {
    return kAlgMatrixArgError;
  }
  if ((a->cols != b->rows) || (a->rows != dst->rows) ||
      (b->cols != dst->cols))
  {
    return kAlgMatrixSizeMismatch;
  }
  if ((dst->data == a->data) || (dst->data == b->data))
  {
    return kAlgMatrixArgError;
  }

  const uint32_t rows = a->rows;
  const uint32_t inner = a->cols;
  const uint32_t cols = b->cols;
  const float *a_data = a->data;
  const float *b_data = b->data;
  float *restrict d_data = dst->data;

  for (uint32_t r = 0U; r < rows; ++r)
  {
    const float *a_row = &a_data[r * inner];
    float *restrict d_row = &d_data[r * cols];
    uint32_t c = 0U;

    for (; c + 3U < cols; c += 4U)
    {
      float s0 = 0.0f;
      float s1 = 0.0f;
      float s2 = 0.0f;
      float s3 = 0.0f;
      const float *b_ptr = &b_data[c];
      for (uint32_t k = 0U; k < inner; ++k)
      {
        const float ak = a_row[k];
        s0 += ak * b_ptr[0];
        s1 += ak * b_ptr[1];
        s2 += ak * b_ptr[2];
        s3 += ak * b_ptr[3];
        b_ptr += cols;
      }
      d_row[c] = s0;
      d_row[c + 1U] = s1;
      d_row[c + 2U] = s2;
      d_row[c + 3U] = s3;
    }

    if (c + 1U < cols)
    {
      float s0 = 0.0f;
      float s1 = 0.0f;
      const float *b_ptr = &b_data[c];
      for (uint32_t k = 0U; k < inner; ++k)
      {
        const float ak = a_row[k];
        s0 += ak * b_ptr[0];
        s1 += ak * b_ptr[1];
        b_ptr += cols;
      }
      d_row[c] = s0;
      d_row[c + 1U] = s1;
      c += 2U;
    }

    if (c < cols)
    {
      float s0 = 0.0f;
      const float *b_ptr = &b_data[c];
      for (uint32_t k = 0U; k < inner; ++k)
      {
        s0 += a_row[k] * b_ptr[0];
        b_ptr += cols;
      }
      d_row[c] = s0;
    }
  }
  return kAlgMatrixOk;
}

/**
 * @brief 矩阵转置：dst = src^T（不允许 dst 与 src 混叠）
 */
AlgMatrixStatus AlgMatrixTrans(const AlgMatrix *src, AlgMatrix *dst)
{
  if (!AlgMatrixHasData(src) || !AlgMatrixHasData(dst))
  {
    return kAlgMatrixArgError;
  }
  if ((src->rows != dst->cols) || (src->cols != dst->rows))
  {
    return kAlgMatrixSizeMismatch;
  }
  if (dst->data == src->data)
  {
    return kAlgMatrixArgError;
  }

  const uint32_t rows = src->rows;
  const uint32_t cols = src->cols;
  for (uint32_t r = 0U; r < rows; ++r)
  {
    for (uint32_t c = 0U; c < cols; ++c)
    {
      dst->data[c * rows + r] = src->data[r * cols + c];
    }
  }
  return kAlgMatrixOk;
}

static AlgMatrixStatus AlgMatrixInverseAnalytic(const float *m, float *d,
                                                uint16_t n)
{
  const float kSingularityEps = 1.0e-12f;
  if (n == 1U)
  {
    if (fabsf(m[0]) < kSingularityEps)
    {
      return kAlgMatrixSingular;
    }
    d[0] = 1.0f / m[0];
    return isfinite(d[0]) ? kAlgMatrixOk : kAlgMatrixSingular;
  }
  if (n == 2U)
  {
    float det = m[0] * m[3] - m[1] * m[2];
    if (!isfinite(det) || fabsf(det) < kSingularityEps)
    {
      return kAlgMatrixSingular;
    }
    float inv_det = 1.0f / det;
    d[0] = m[3] * inv_det;
    d[1] = -m[1] * inv_det;
    d[2] = -m[2] * inv_det;
    d[3] = m[0] * inv_det;
    return AlgMatrixAllFinite(d, 4U) ? kAlgMatrixOk : kAlgMatrixSingular;
  }

  // n == 3: 伴随矩阵（代数余子式矩阵转置）除以行列式
  float c00 = m[4] * m[8] - m[5] * m[7];
  float c01 = -(m[3] * m[8] - m[5] * m[6]);
  float c02 = m[3] * m[7] - m[4] * m[6];
  float det = m[0] * c00 + m[1] * c01 + m[2] * c02;
  if (!isfinite(det) || fabsf(det) < kSingularityEps)
  {
    return kAlgMatrixSingular;
  }
  float inv_det = 1.0f / det;
  d[0] = c00 * inv_det;
  d[1] = -(m[1] * m[8] - m[2] * m[7]) * inv_det;
  d[2] = (m[1] * m[5] - m[2] * m[4]) * inv_det;
  d[3] = c01 * inv_det;
  d[4] = (m[0] * m[8] - m[2] * m[6]) * inv_det;
  d[5] = -(m[0] * m[5] - m[2] * m[3]) * inv_det;
  d[6] = c02 * inv_det;
  d[7] = -(m[0] * m[7] - m[1] * m[6]) * inv_det;
  d[8] = (m[0] * m[4] - m[1] * m[3]) * inv_det;
  return AlgMatrixAllFinite(d, 9U) ? kAlgMatrixOk : kAlgMatrixSingular;
}

/**
 * @brief 方阵求逆（1~3 阶走无栈解析路径，4~8 阶走列主元 Gauss-Jordan）
 */
AlgMatrixStatus AlgMatrixInverse(const AlgMatrix *src, AlgMatrix *dst)
{
  const float kSingularityEps = 1.0e-12f;
  if (!AlgMatrixHasData(src) || !AlgMatrixHasData(dst))
  {
    return kAlgMatrixArgError;
  }
  if ((src->rows != src->cols) || (src->rows != dst->rows) ||
      (src->cols != dst->cols))
  {
    return kAlgMatrixSizeMismatch;
  }
  if (dst->data == src->data)
  {
    return kAlgMatrixArgError;
  }
  const uint16_t n = src->rows;
  if ((n == 0U) || (n > kAlgMatrixMaxInverseDim))
  {
    return kAlgMatrixLengthError;
  }
  const uint32_t count = (uint32_t)n * (uint32_t)n;
  if (!AlgMatrixAllFinite(src->data, count))
  {
    return kAlgMatrixArgError;
  }
  if (n <= 3U)
  {
    return AlgMatrixInverseAnalytic(src->data, dst->data, n);
  }

  float work[kAlgMatrixMaxInverseDim * kAlgMatrixMaxInverseDim];
  for (uint16_t r = 0U; r < n; ++r)
  {
    for (uint16_t c = 0U; c < n; ++c)
    {
      uint32_t idx = (uint32_t)r * n + c;
      work[idx] = src->data[idx];
      dst->data[idx] = (r == c) ? 1.0f : 0.0f;
    }
  }

  for (uint16_t i = 0U; i < n; ++i)
  {
    uint16_t pivot = i;
    float max_abs = fabsf(work[(uint32_t)i * n + i]);
    for (uint16_t r = (uint16_t)(i + 1U); r < n; ++r)
    {
      float val = fabsf(work[(uint32_t)r * n + i]);
      if (val > max_abs)
      {
        max_abs = val;
        pivot = r;
      }
    }
    if (!isfinite(max_abs) || (max_abs < kSingularityEps))
    {
      return kAlgMatrixSingular;
    }
    if (pivot != i)
    {
      for (uint16_t c = 0U; c < n; ++c)
      {
        uint32_t idx_i = (uint32_t)i * n + c;
        uint32_t idx_p = (uint32_t)pivot * n + c;
        float tmp_w = work[idx_i];
        work[idx_i] = work[idx_p];
        work[idx_p] = tmp_w;
        float tmp_d = dst->data[idx_i];
        dst->data[idx_i] = dst->data[idx_p];
        dst->data[idx_p] = tmp_d;
      }
    }

    float inv_diag = 1.0f / work[(uint32_t)i * n + i];
    for (uint16_t c = 0U; c < n; ++c)
    {
      uint32_t idx = (uint32_t)i * n + c;
      work[idx] *= inv_diag;
      dst->data[idx] *= inv_diag;
    }

    for (uint16_t r = 0U; r < n; ++r)
    {
      if (r == i)
      {
        continue;
      }
      float factor = work[(uint32_t)r * n + i];
      if (factor == 0.0f)
      {
        continue;
      }
      for (uint16_t c = 0U; c < n; ++c)
      {
        uint32_t idx_r = (uint32_t)r * n + c;
        uint32_t idx_i = (uint32_t)i * n + c;
        work[idx_r] -= factor * work[idx_i];
        dst->data[idx_r] -= factor * dst->data[idx_i];
      }
    }
  }

  return AlgMatrixAllFinite(dst->data, count) ? kAlgMatrixOk
                                              : kAlgMatrixSingular;
}
