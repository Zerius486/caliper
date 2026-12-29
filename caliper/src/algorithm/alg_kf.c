#include "alg_kf.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool KfVectorFinite(const float *vec, uint8_t size)
{
  for (uint8_t i = 0U; i < size; ++i)
  {
    if (!isfinite(vec[i]))
    {
      return false;
    }
  }
  return true;
}

static void KfSetIdentity(float *data, uint16_t rows, uint16_t cols)
{
  uint16_t diag_size = (rows < cols) ? rows : cols;
  memset(data, 0, (size_t)rows * (size_t)cols * sizeof(float));
  for (uint16_t i = 0U; i < diag_size; ++i)
  {
    data[(size_t)i * cols + i] = 1.0f;
  }
}

static void KfCopyVector(float *dst, const float *src, uint16_t size)
{
  if (dst == NULL || src == NULL || size == 0U)
  {
    return;
  }
  memcpy(dst, src, (size_t)size * sizeof(float));
}

static void KfSymmetrizeCovariance(float *mat, uint16_t n)
{
  for (uint16_t r = 0U; r < n; ++r)
  {
    float diag = mat[(size_t)r * n + r];
    if (!isfinite(diag) || diag < 1.0e-9f)
    {
      mat[(size_t)r * n + r] = 1.0e-9f;
    }
    for (uint16_t c = (uint16_t)(r + 1U); c < n; ++c)
    {
      float sym = 0.5f * (mat[(size_t)r * n + c] + mat[(size_t)c * n + r]);
      if (!isfinite(sym))
      {
        sym = 0.0f;
      }
      mat[(size_t)r * n + c] = sym;
      mat[(size_t)c * n + r] = sym;
    }
  }
}

uint32_t KfWorkspaceSize(uint8_t xhat_size, uint8_t u_size, uint8_t z_size)
{
  uint32_t x = xhat_size;
  uint32_t u = (u_size > 0U) ? u_size : 1U;
  uint32_t z = z_size;
  return 2U * x + u + z + 8U * x * x + x * u + 5U * x * z + 3U * z * z + x + z;
}

bool KfInit(KfObject *kf, uint8_t xhat_size, uint8_t u_size, uint8_t z_size, float *workspace,
            uint32_t workspace_size)
{
  if (kf == NULL || xhat_size == 0U || z_size == 0U || z_size > (uint8_t)kAlgMatrixMaxInverseDim ||
      workspace == NULL || workspace_size < KfWorkspaceSize(xhat_size, u_size, z_size))
  {
    return false;
  }

  memset(kf, 0, sizeof(*kf));
  kf->xhat_size = xhat_size;
  kf->u_size = u_size;
  kf->z_size = z_size;

  uint32_t offset = 0U;
  uint32_t u_alloc = (u_size > 0U) ? u_size : 1U;

#define KF_ALLOC(pointer, count)                                                                   \
  do                                                                                               \
  {                                                                                                \
    (pointer) = &workspace[offset];                                                                \
    memset((pointer), 0, (size_t)(count) * sizeof(float));                                         \
    offset += (uint32_t)(count);                                                                   \
  } while (0)

  KF_ALLOC(kf->xhat_data, xhat_size);
  KF_ALLOC(kf->xhat_minus_data, xhat_size);
  KF_ALLOC(kf->u_data, u_alloc);
  KF_ALLOC(kf->z_data, z_size);
  KF_ALLOC(kf->k_data, (uint32_t)xhat_size * z_size);
  KF_ALLOC(kf->p_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->p_minus_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->f_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->f_t_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->b_data, (uint32_t)xhat_size * u_alloc);
  KF_ALLOC(kf->h_data, (uint32_t)z_size * xhat_size);
  KF_ALLOC(kf->h_t_data, (uint32_t)xhat_size * z_size);
  KF_ALLOC(kf->r_data, (uint32_t)z_size * z_size);
  KF_ALLOC(kf->q_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->s_data, (uint32_t)z_size * z_size);
  KF_ALLOC(kf->i_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->temp_xx_1_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->temp_xx_2_data, (uint32_t)xhat_size * xhat_size);
  KF_ALLOC(kf->temp_xz_data, (uint32_t)xhat_size * z_size);
  KF_ALLOC(kf->temp_zx_data, (uint32_t)z_size * xhat_size);
  KF_ALLOC(kf->temp_zz_data, (uint32_t)z_size * z_size);
  KF_ALLOC(kf->temp_x1_data, xhat_size);
  KF_ALLOC(kf->temp_z1_data, z_size);

#undef KF_ALLOC

  AlgMatrixInit(&kf->xhat, xhat_size, 1U, kf->xhat_data);
  AlgMatrixInit(&kf->xhat_minus, xhat_size, 1U, kf->xhat_minus_data);
  AlgMatrixInit(&kf->u, (uint16_t)u_alloc, 1U, kf->u_data);
  AlgMatrixInit(&kf->z, z_size, 1U, kf->z_data);
  AlgMatrixInit(&kf->k, xhat_size, z_size, kf->k_data);
  AlgMatrixInit(&kf->p, xhat_size, xhat_size, kf->p_data);
  AlgMatrixInit(&kf->p_minus, xhat_size, xhat_size, kf->p_minus_data);
  AlgMatrixInit(&kf->f, xhat_size, xhat_size, kf->f_data);
  AlgMatrixInit(&kf->f_t, xhat_size, xhat_size, kf->f_t_data);
  AlgMatrixInit(&kf->b, xhat_size, (uint16_t)u_alloc, kf->b_data);
  AlgMatrixInit(&kf->h, z_size, xhat_size, kf->h_data);
  AlgMatrixInit(&kf->h_t, xhat_size, z_size, kf->h_t_data);
  AlgMatrixInit(&kf->r, z_size, z_size, kf->r_data);
  AlgMatrixInit(&kf->q, xhat_size, xhat_size, kf->q_data);
  AlgMatrixInit(&kf->s, z_size, z_size, kf->s_data);
  AlgMatrixInit(&kf->i, xhat_size, xhat_size, kf->i_data);
  AlgMatrixInit(&kf->temp_xx_1, xhat_size, xhat_size, kf->temp_xx_1_data);
  AlgMatrixInit(&kf->temp_xx_2, xhat_size, xhat_size, kf->temp_xx_2_data);
  AlgMatrixInit(&kf->temp_xz, xhat_size, z_size, kf->temp_xz_data);
  AlgMatrixInit(&kf->temp_zx, z_size, xhat_size, kf->temp_zx_data);
  AlgMatrixInit(&kf->temp_zz, z_size, z_size, kf->temp_zz_data);
  AlgMatrixInit(&kf->temp_x1, xhat_size, 1U, kf->temp_x1_data);
  AlgMatrixInit(&kf->temp_z1, z_size, 1U, kf->temp_z1_data);

  KfSetIdentity(kf->f_data, xhat_size, xhat_size);
  KfSetIdentity(kf->i_data, xhat_size, xhat_size);
  KfSetIdentity(kf->h_data, z_size, xhat_size);
  KfSetIdentity(kf->p_data, xhat_size, xhat_size);

  for (uint8_t idx = 0U; idx < xhat_size; ++idx)
  {
    kf->q_data[(size_t)idx * xhat_size + idx] = 1.0e-3f;
  }
  for (uint8_t idx = 0U; idx < z_size; ++idx)
  {
    kf->r_data[(size_t)idx * z_size + idx] = 1.0e-2f;
  }

  kf->is_inited = true;
  return true;
}

void KfReset(KfObject *kf)
{
  if (kf == NULL || !kf->is_inited)
  {
    return;
  }
  uint32_t u_alloc = (kf->u_size > 0U) ? kf->u_size : 1U;
  memset(kf->xhat_data, 0, (size_t)kf->xhat_size * sizeof(float));
  memset(kf->xhat_minus_data, 0, (size_t)kf->xhat_size * sizeof(float));
  memset(kf->u_data, 0, (size_t)u_alloc * sizeof(float));
  memset(kf->z_data, 0, (size_t)kf->z_size * sizeof(float));
  KfSetIdentity(kf->p_data, kf->xhat_size, kf->xhat_size);
  KfSetIdentity(kf->p_minus_data, kf->xhat_size, kf->xhat_size);
}

void KfDeinit(KfObject *kf)
{
  if (kf == NULL)
  {
    return;
  }
  memset(kf, 0, sizeof(*kf));
}

AlgMatrixStatus KfPredict(KfObject *kf)
{
  if (kf == NULL || !kf->is_inited)
  {
    return kAlgMatrixNullPointer;
  }
  if (kf->u_size > 0U && !KfVectorFinite(kf->u_data, kf->u_size))
  {
    return kAlgMatrixSingular;
  }

  AlgMatrixStatus status = AlgMatrixMult(&kf->f, &kf->xhat, &kf->xhat_minus);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  if (kf->u_size > 0U)
  {
    status = AlgMatrixMult(&kf->b, &kf->u, &kf->temp_x1);
    if (status != kAlgMatrixOk)
    {
      return status;
    }
    status = AlgMatrixAdd(&kf->xhat_minus, &kf->temp_x1, &kf->xhat_minus);
    if (status != kAlgMatrixOk)
    {
      return status;
    }
  }
  status = AlgMatrixTrans(&kf->f, &kf->f_t);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->f, &kf->p, &kf->temp_xx_1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->temp_xx_1, &kf->f_t, &kf->p_minus);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixAdd(&kf->p_minus, &kf->q, &kf->p_minus);
  if (status == kAlgMatrixOk)
  {
    KfSymmetrizeCovariance(kf->p_minus_data, kf->xhat_size);
  }
  return status;
}

AlgMatrixStatus KfUpdate(KfObject *kf, const float *z_measurement)
{
  if (kf == NULL || !kf->is_inited || z_measurement == NULL)
  {
    return kAlgMatrixNullPointer;
  }
  if (!KfVectorFinite(z_measurement, kf->z_size))
  {
    return kAlgMatrixSingular;
  }

  KfCopyVector(kf->z_data, z_measurement, kf->z_size);

  AlgMatrixStatus status = AlgMatrixTrans(&kf->h, &kf->h_t);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->h, &kf->p_minus, &kf->temp_zx);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->temp_zx, &kf->h_t, &kf->s);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixAdd(&kf->s, &kf->r, &kf->s);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixInverse(&kf->s, &kf->temp_zz);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->p_minus, &kf->h_t, &kf->temp_xz);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->temp_xz, &kf->temp_zz, &kf->k);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->h, &kf->xhat_minus, &kf->temp_z1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixSub(&kf->z, &kf->temp_z1, &kf->temp_z1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->k, &kf->temp_z1, &kf->temp_x1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixAdd(&kf->xhat_minus, &kf->temp_x1, &kf->xhat);
  if (status != kAlgMatrixOk)
  {
    return status;
  }

  // Joseph 稳定形式：P = (I - K*H) * P^- * (I - K*H)^T + K * R * K^T
  status = AlgMatrixMult(&kf->k, &kf->h, &kf->temp_xx_1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixSub(&kf->i, &kf->temp_xx_1, &kf->temp_xx_2);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->temp_xx_2, &kf->p_minus, &kf->temp_xx_1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixTrans(&kf->temp_xx_2, &kf->f_t);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->temp_xx_1, &kf->f_t, &kf->p);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->k, &kf->r, &kf->temp_xz);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixTrans(&kf->k, &kf->temp_zx);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixMult(&kf->temp_xz, &kf->temp_zx, &kf->temp_xx_1);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  status = AlgMatrixAdd(&kf->p, &kf->temp_xx_1, &kf->temp_xx_2);
  if (status == kAlgMatrixOk)
  {
    size_t n = kf->xhat_size;
    memcpy(kf->p_data, kf->temp_xx_2_data, n * n * sizeof(float));
    KfSymmetrizeCovariance(kf->p_data, kf->xhat_size);
  }
  return status;
}

AlgMatrixStatus KfStep(KfObject *kf, const float *u, const float *z_measurement)
{
  if (kf == NULL || !kf->is_inited)
  {
    return kAlgMatrixNullPointer;
  }
  if (u != NULL && kf->u_size > 0U)
  {
    if (!KfVectorFinite(u, kf->u_size))
    {
      return kAlgMatrixSingular;
    }
    KfCopyVector(kf->u_data, u, kf->u_size);
  }
  if (z_measurement != NULL && !KfVectorFinite(z_measurement, kf->z_size))
  {
    return kAlgMatrixSingular;
  }

  AlgMatrixStatus status = KfPredict(kf);
  if (status != kAlgMatrixOk)
  {
    return status;
  }
  if (z_measurement == NULL)
  {
    // 无观测时允许纯预测推进，将先验写回后验
    KfCopyVector(kf->xhat_data, kf->xhat_minus_data, kf->xhat_size);
    size_t n = kf->xhat_size;
    memcpy(kf->p_data, kf->p_minus_data, n * n * sizeof(float));
    return kAlgMatrixOk;
  }
  return KfUpdate(kf, z_measurement);
}
