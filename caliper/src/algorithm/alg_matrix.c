#include "alg_matrix.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const float kRelSingularityEps = 1.0e-7f;
static const float kMinAbsScale = 1.0e-30f;

static bool AlgMatrixValid(const AlgMatrix *m)
{
  return (m != NULL && m->data != NULL && m->num_rows > 0U && m->num_cols > 0U);
}

static bool AlgMatrixAliasOverlap(const float *a, size_t a_len, const float *b, size_t b_len)
{
  uintptr_t a0 = (uintptr_t)a;
  uintptr_t a1 = a0 + a_len * sizeof(float);
  uintptr_t b0 = (uintptr_t)b;
  uintptr_t b1 = b0 + b_len * sizeof(float);
  return (a0 < b1) && (b0 < a1);
}

void AlgMatrixInit(AlgMatrix *mat, uint16_t rows, uint16_t cols, float *data)
{
  if (mat == NULL)
  {
    return;
  }
  mat->num_rows = rows;
  mat->num_cols = cols;
  mat->data = data;
}

AlgMatrixStatus AlgMatrixAdd(const AlgMatrix *a, const AlgMatrix *b, AlgMatrix *dst)
{
  if (!AlgMatrixValid(a) || !AlgMatrixValid(b) || !AlgMatrixValid(dst))
  {
    return kAlgMatrixNullPointer;
  }
  if (a->num_rows != b->num_rows || a->num_cols != b->num_cols || a->num_rows != dst->num_rows ||
      a->num_cols != dst->num_cols)
  {
    return kAlgMatrixSizeMismatch;
  }
  size_t total = (size_t)a->num_rows * (size_t)a->num_cols;
  for (size_t i = 0U; i < total; ++i)
  {
    dst->data[i] = a->data[i] + b->data[i];
  }
  return kAlgMatrixOk;
}

AlgMatrixStatus AlgMatrixSub(const AlgMatrix *a, const AlgMatrix *b, AlgMatrix *dst)
{
  if (!AlgMatrixValid(a) || !AlgMatrixValid(b) || !AlgMatrixValid(dst))
  {
    return kAlgMatrixNullPointer;
  }
  if (a->num_rows != b->num_rows || a->num_cols != b->num_cols || a->num_rows != dst->num_rows ||
      a->num_cols != dst->num_cols)
  {
    return kAlgMatrixSizeMismatch;
  }
  size_t total = (size_t)a->num_rows * (size_t)a->num_cols;
  for (size_t i = 0U; i < total; ++i)
  {
    dst->data[i] = a->data[i] - b->data[i];
  }
  return kAlgMatrixOk;
}

AlgMatrixStatus AlgMatrixMult(const AlgMatrix *a, const AlgMatrix *b, AlgMatrix *dst)
{
  if (!AlgMatrixValid(a) || !AlgMatrixValid(b) || !AlgMatrixValid(dst))
  {
    return kAlgMatrixNullPointer;
  }
  if (a->num_cols != b->num_rows || dst->num_rows != a->num_rows || dst->num_cols != b->num_cols)
  {
    return kAlgMatrixSizeMismatch;
  }

  size_t a_len = (size_t)a->num_rows * (size_t)a->num_cols;
  size_t b_len = (size_t)b->num_rows * (size_t)b->num_cols;
  size_t d_len = (size_t)dst->num_rows * (size_t)dst->num_cols;
  if (AlgMatrixAliasOverlap(dst->data, d_len, a->data, a_len) ||
      AlgMatrixAliasOverlap(dst->data, d_len, b->data, b_len))
  {
    return kAlgMatrixNotSupported;
  }

  uint16_t m = a->num_rows;
  uint16_t k = a->num_cols;
  uint16_t n = b->num_cols;
  const float *a_data = a->data;
  const float *b_data = b->data;
  float *d_data = dst->data;

  for (uint16_t r = 0U; r < m; ++r)
  {
    float *d_row = &d_data[(size_t)r * n];
    memset(d_row, 0, (size_t)n * sizeof(float));
    for (uint16_t p = 0U; p < k; ++p)
    {
      float av = a_data[(size_t)r * k + p];
      const float *b_row = &b_data[(size_t)p * n];
      for (uint16_t c = 0U; c < n; ++c)
      {
        d_row[c] += av * b_row[c];
      }
    }
  }
  return kAlgMatrixOk;
}

AlgMatrixStatus AlgMatrixTrans(const AlgMatrix *src, AlgMatrix *dst)
{
  if (!AlgMatrixValid(src) || !AlgMatrixValid(dst))
  {
    return kAlgMatrixNullPointer;
  }
  if (src->num_rows != dst->num_cols || src->num_cols != dst->num_rows)
  {
    return kAlgMatrixSizeMismatch;
  }

  size_t total = (size_t)src->num_rows * (size_t)src->num_cols;
  if (AlgMatrixAliasOverlap(src->data, total, dst->data, total))
  {
    return kAlgMatrixNotSupported;
  }

  for (uint16_t r = 0U; r < src->num_rows; ++r)
  {
    for (uint16_t c = 0U; c < src->num_cols; ++c)
    {
      dst->data[(size_t)c * dst->num_cols + r] = src->data[(size_t)r * src->num_cols + c];
    }
  }
  return kAlgMatrixOk;
}

AlgMatrixStatus AlgMatrixScale(const AlgMatrix *src, float scale, AlgMatrix *dst)
{
  if (!AlgMatrixValid(src) || !AlgMatrixValid(dst))
  {
    return kAlgMatrixNullPointer;
  }
  if (src->num_rows != dst->num_rows || src->num_cols != dst->num_cols)
  {
    return kAlgMatrixSizeMismatch;
  }
  if (!isfinite(scale))
  {
    return kAlgMatrixSingular;
  }
  size_t total = (size_t)src->num_rows * (size_t)src->num_cols;
  for (size_t i = 0U; i < total; ++i)
  {
    dst->data[i] = src->data[i] * scale;
  }
  return kAlgMatrixOk;
}

// 4..8 阶 Gauss-Jordan 独立 noinline，避免 1..3 阶解析逆白白在栈上压入 256 B work 数组
__attribute__((noinline)) static AlgMatrixStatus AlgMatrixInverseGeneral(const float *src,
                                                                         float *dst, uint16_t n)
{
  float work[kAlgMatrixMaxInverseDim * kAlgMatrixMaxInverseDim];
  size_t total = (size_t)n * (size_t)n;
  float max_abs = 0.0f;

  for (size_t i = 0U; i < total; ++i)
  {
    float v = src[i];
    if (!isfinite(v))
    {
      return kAlgMatrixSingular;
    }
    work[i] = v;
    float av = fabsf(v);
    if (av > max_abs)
    {
      max_abs = av;
    }
  }
  if (!(max_abs > kMinAbsScale))
  {
    return kAlgMatrixSingular;
  }

  memset(dst, 0, total * sizeof(float));
  for (uint16_t i = 0U; i < n; ++i)
  {
    dst[(size_t)i * n + i] = 1.0f;
  }

  float pivot_tol = max_abs * kRelSingularityEps;

  for (uint16_t i = 0U; i < n; ++i)
  {
    uint16_t pivot_row = i;
    float pivot_abs = fabsf(work[(size_t)i * n + i]);
    for (uint16_t r = (uint16_t)(i + 1U); r < n; ++r)
    {
      float cand = fabsf(work[(size_t)r * n + i]);
      if (cand > pivot_abs)
      {
        pivot_abs = cand;
        pivot_row = r;
      }
    }
    if (!(pivot_abs > pivot_tol) || !isfinite(pivot_abs))
    {
      return kAlgMatrixSingular;
    }

    if (pivot_row != i)
    {
      for (uint16_t c = i; c < n; ++c)
      {
        float tmp = work[(size_t)i * n + c];
        work[(size_t)i * n + c] = work[(size_t)pivot_row * n + c];
        work[(size_t)pivot_row * n + c] = tmp;
      }
      for (uint16_t c = 0U; c < n; ++c)
      {
        float tmp = dst[(size_t)i * n + c];
        dst[(size_t)i * n + c] = dst[(size_t)pivot_row * n + c];
        dst[(size_t)pivot_row * n + c] = tmp;
      }
    }

    float inv_pivot = 1.0f / work[(size_t)i * n + i];
    // 已消元列 0..i 无需重复缩放
    work[(size_t)i * n + i] = 1.0f;
    for (uint16_t c = (uint16_t)(i + 1U); c < n; ++c)
    {
      work[(size_t)i * n + c] *= inv_pivot;
    }
    for (uint16_t c = 0U; c < n; ++c)
    {
      dst[(size_t)i * n + c] *= inv_pivot;
    }

    for (uint16_t r = 0U; r < n; ++r)
    {
      if (r == i)
      {
        continue;
      }
      float factor = work[(size_t)r * n + i];
      if (factor == 0.0f)
      {
        continue;
      }
      work[(size_t)r * n + i] = 0.0f;
      for (uint16_t c = (uint16_t)(i + 1U); c < n; ++c)
      {
        work[(size_t)r * n + c] -= factor * work[(size_t)i * n + c];
      }
      for (uint16_t c = 0U; c < n; ++c)
      {
        dst[(size_t)r * n + c] -= factor * dst[(size_t)i * n + c];
      }
    }
  }
  return kAlgMatrixOk;
}

AlgMatrixStatus AlgMatrixInverse(const AlgMatrix *src, AlgMatrix *dst)
{
  if (!AlgMatrixValid(src) || !AlgMatrixValid(dst))
  {
    return kAlgMatrixNullPointer;
  }
  if (src->num_rows != src->num_cols || dst->num_rows != src->num_rows ||
      dst->num_cols != src->num_cols)
  {
    return kAlgMatrixSizeMismatch;
  }

  uint16_t n = src->num_rows;
  if (n > (uint16_t)kAlgMatrixMaxInverseDim)
  {
    return kAlgMatrixNotSupported;
  }

  const float *s = src->data;
  float *d = dst->data;

  if (n == 1U)
  {
    float v = s[0];
    if (!isfinite(v) || !(fabsf(v) > kMinAbsScale))
    {
      return kAlgMatrixSingular;
    }
    d[0] = 1.0f / v;
    return kAlgMatrixOk;
  }

  if (n == 2U)
  {
    float a00 = s[0], a01 = s[1], a10 = s[2], a11 = s[3];
    float scale = fmaxf(fmaxf(fabsf(a00), fabsf(a01)), fmaxf(fabsf(a10), fabsf(a11)));
    if (!isfinite(scale) || !(scale > kMinAbsScale))
    {
      return kAlgMatrixSingular;
    }
    float inv_s = 1.0f / scale;
    float s00 = a00 * inv_s, s01 = a01 * inv_s, s10 = a10 * inv_s, s11 = a11 * inv_s;
    float det = s00 * s11 - s01 * s10;
    if (!isfinite(det) || !(fabsf(det) > kRelSingularityEps))
    {
      return kAlgMatrixSingular;
    }
    float k = inv_s / det;
    d[0] = s11 * k;
    d[1] = -s01 * k;
    d[2] = -s10 * k;
    d[3] = s00 * k;
    return kAlgMatrixOk;
  }

  if (n == 3U)
  {
    float scale = 0.0f;
    for (uint8_t i = 0U; i < 9U; ++i)
    {
      float av = fabsf(s[i]);
      if (!isfinite(av))
      {
        return kAlgMatrixSingular;
      }
      if (av > scale)
      {
        scale = av;
      }
    }
    if (!(scale > kMinAbsScale))
    {
      return kAlgMatrixSingular;
    }
    float inv_s = 1.0f / scale;
    float m00 = s[0] * inv_s, m01 = s[1] * inv_s, m02 = s[2] * inv_s;
    float m10 = s[3] * inv_s, m11 = s[4] * inv_s, m12 = s[5] * inv_s;
    float m20 = s[6] * inv_s, m21 = s[7] * inv_s, m22 = s[8] * inv_s;

    float c00 = m11 * m22 - m12 * m21;
    float c01 = -(m10 * m22 - m12 * m20);
    float c02 = m10 * m21 - m11 * m20;
    float det = m00 * c00 + m01 * c01 + m02 * c02;
    if (!isfinite(det) || !(fabsf(det) > kRelSingularityEps))
    {
      return kAlgMatrixSingular;
    }
    float k = inv_s / det;
    d[0] = c00 * k;
    d[1] = -(m01 * m22 - m02 * m21) * k;
    d[2] = (m01 * m12 - m02 * m11) * k;
    d[3] = c01 * k;
    d[4] = (m00 * m22 - m02 * m20) * k;
    d[5] = -(m00 * m12 - m02 * m10) * k;
    d[6] = c02 * k;
    d[7] = -(m00 * m21 - m01 * m20) * k;
    d[8] = (m00 * m11 - m01 * m10) * k;
    return kAlgMatrixOk;
  }

  return AlgMatrixInverseGeneral(s, d, n);
}

AlgMatrixStatus AlgMatrixCholeskyInverse3x3(const float sym3[9], float inv3[9])
{
  if (sym3 == NULL || inv3 == NULL)
  {
    return kAlgMatrixNullPointer;
  }

  float a00 = sym3[0];
  float a10 = 0.5f * (sym3[3] + sym3[1]);
  float a11 = sym3[4];
  float a20 = 0.5f * (sym3[6] + sym3[2]);
  float a21 = 0.5f * (sym3[7] + sym3[5]);
  float a22 = sym3[8];

  float diag_max = fmaxf(fmaxf(fabsf(a00), fabsf(a11)), fabsf(a22));
  if (!isfinite(diag_max) || !(diag_max > kMinAbsScale))
  {
    return kAlgMatrixSingular;
  }
  float pivot_floor = diag_max * kRelSingularityEps;

  if (!(a00 > pivot_floor))
  {
    return kAlgMatrixSingular;
  }
  float l00 = sqrtf(a00);
  float inv_l00 = 1.0f / l00;
  float l10 = a10 * inv_l00;
  float l20 = a20 * inv_l00;

  float d1 = a11 - l10 * l10;
  if (!(d1 > pivot_floor))
  {
    return kAlgMatrixSingular;
  }
  float l11 = sqrtf(d1);
  float inv_l11 = 1.0f / l11;
  float l21 = (a21 - l20 * l10) * inv_l11;

  float d2 = a22 - l20 * l20 - l21 * l21;
  if (!(d2 > pivot_floor))
  {
    return kAlgMatrixSingular;
  }
  float inv_l22 = 1.0f / sqrtf(d2);

  // L^-1 下三角元素
  float il00 = inv_l00;
  float il10 = -l10 * inv_l00 * inv_l11;
  float il11 = inv_l11;
  float il20 = (-l20 * il00 - l21 * il10) * inv_l22;
  float il21 = (-l21 * il11) * inv_l22;
  float il22 = inv_l22;

  // S^-1 = (L^-1)^T * (L^-1)
  float s00 = il00 * il00 + il10 * il10 + il20 * il20;
  float s01 = il10 * il11 + il20 * il21;
  float s02 = il20 * il22;
  float s11 = il11 * il11 + il21 * il21;
  float s12 = il21 * il22;
  float s22 = il22 * il22;

  if (!isfinite(s00) || !isfinite(s11) || !isfinite(s22))
  {
    return kAlgMatrixSingular;
  }

  inv3[0] = s00;
  inv3[1] = s01;
  inv3[2] = s02;
  inv3[3] = s01;
  inv3[4] = s11;
  inv3[5] = s12;
  inv3[6] = s02;
  inv3[7] = s12;
  inv3[8] = s22;
  return kAlgMatrixOk;
}
