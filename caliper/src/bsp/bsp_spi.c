#include "bsp_spi.h"

#include <stddef.h>
#include <string.h>

#include "bsp_critical.h"

enum
{
  kBspSpiMaxInstances = 2U,
};

typedef struct
{
  uint8_t rx_buf[kBspSpiMaxAsyncSize];
  uint8_t tx_buf[kBspSpiMaxAsyncSize];
} BspSpiDmaBuffers;

static BspSpiDmaBuffers s_spi_dma_buffers[kBspSpiMaxInstances]
    __attribute__((section(".dma_buffer"), aligned(32)));

typedef struct
{
  SPI_HandleTypeDef *hspi;
  uint8_t *dma_rx;
  uint8_t *dma_tx;
  uint8_t *user_rx;
  uint16_t transfer_len;
  BspGpioPin active_cs;
  BspSpiDoneCallback done_cb;
  void *done_ctx;
  volatile bool async_busy;
  volatile bool recovery_needed;
  bool initialized;
} BspSpiObject;

static BspSpiObject s_spi_objects[kBspSpiMaxInstances] = {0};

static BspSpiObject *BspSpiFind(const SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return NULL;
  }
  for (uint32_t i = 0U; i < (uint32_t)kBspSpiMaxInstances; ++i)
  {
    if (s_spi_objects[i].initialized && s_spi_objects[i].hspi == hspi)
    {
      return &s_spi_objects[i];
    }
  }
  return NULL;
}

static void BspSpiCsSelect(BspGpioPin cs)
{
  if (cs.port != NULL)
  {
    HAL_GPIO_WritePin(cs.port, cs.pin, GPIO_PIN_RESET);
  }
}

static void BspSpiCsDeselect(BspGpioPin cs)
{
  if (cs.port != NULL)
  {
    HAL_GPIO_WritePin(cs.port, cs.pin, GPIO_PIN_SET);
  }
}

bool BspSpiInit(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  for (uint32_t i = 0U; i < (uint32_t)kBspSpiMaxInstances; ++i)
  {
    if (s_spi_objects[i].initialized && s_spi_objects[i].hspi == hspi)
    {
      BspExitCritical(saved);
      return true;
    }
  }
  for (uint32_t i = 0U; i < (uint32_t)kBspSpiMaxInstances; ++i)
  {
    if (!s_spi_objects[i].initialized)
    {
      memset(&s_spi_objects[i], 0, sizeof(s_spi_objects[i]));
      s_spi_objects[i].hspi = hspi;
      s_spi_objects[i].dma_rx = s_spi_dma_buffers[i].rx_buf;
      s_spi_objects[i].dma_tx = s_spi_dma_buffers[i].tx_buf;
      s_spi_objects[i].initialized = true;
      BspExitCritical(saved);
      return true;
    }
  }
  BspExitCritical(saved);
  return false;
}

bool BspSpiTransferBlocking(SPI_HandleTypeDef *hspi, BspGpioPin cs, const uint8_t *tx, uint8_t *rx,
                            uint16_t len, uint32_t timeout_ms)
{
  if (hspi == NULL || tx == NULL || rx == NULL || len == 0U)
  {
    return false;
  }

  BspSpiObject *obj = BspSpiFind(hspi);
  if (obj != NULL && (obj->async_busy || obj->recovery_needed))
  {
    return false;
  }

  BspSpiCsSelect(cs);
  HAL_StatusTypeDef st =
      HAL_SPI_TransmitReceive(hspi, (uint8_t *)(uintptr_t)tx, rx, len, timeout_ms);
  BspSpiCsDeselect(cs);
  return st == HAL_OK;
}

bool BspSpiTransferAsync(SPI_HandleTypeDef *hspi, BspGpioPin cs, const uint8_t *tx, uint8_t *rx,
                         uint16_t len, BspSpiDoneCallback done_cb, void *ctx)
{
  if (hspi == NULL || len == 0U || len > (uint16_t)kBspSpiMaxAsyncSize)
  {
    return false;
  }

  BspSpiObject *obj = BspSpiFind(hspi);
  if (obj == NULL)
  {
    if (!BspSpiInit(hspi))
    {
      return false;
    }
    obj = BspSpiFind(hspi);
  }
  if (obj == NULL)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  if (obj->async_busy || obj->recovery_needed || hspi->State != HAL_SPI_STATE_READY)
  {
    BspExitCritical(saved);
    return false;
  }
  obj->async_busy = true;
  obj->active_cs = cs;
  obj->user_rx = rx;
  obj->transfer_len = len;
  obj->done_cb = done_cb;
  obj->done_ctx = ctx;
  BspExitCritical(saved);

  if (tx != NULL)
  {
    memcpy(obj->dma_tx, tx, len);
  }
  else
  {
    memset(obj->dma_tx, 0xFF, len);
  }

  BspSpiCsSelect(cs);
  HAL_StatusTypeDef st = HAL_SPI_TransmitReceive_DMA(hspi, obj->dma_tx, obj->dma_rx, len);
  if (st != HAL_OK)
  {
    BspSpiCsDeselect(cs);
    saved = BspEnterCritical();
    obj->async_busy = false;
    obj->done_cb = NULL;
    obj->done_ctx = NULL;
    BspExitCritical(saved);
    return false;
  }
  return true;
}

bool BspSpiIsBusy(const SPI_HandleTypeDef *hspi)
{
  const BspSpiObject *obj = BspSpiFind(hspi);
  return (obj != NULL) && obj->async_busy;
}

void BspSpiServiceRecovery(SPI_HandleTypeDef *hspi)
{
  BspSpiObject *obj = BspSpiFind(hspi);
  if (obj == NULL || !obj->recovery_needed)
  {
    return;
  }
  (void)HAL_SPI_Abort(hspi);
  BspSpiCsDeselect(obj->active_cs);
  uint32_t saved = BspEnterCritical();
  obj->async_busy = false;
  obj->recovery_needed = false;
  BspExitCritical(saved);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  BspSpiObject *obj = BspSpiFind(hspi);
  if (obj == NULL)
  {
    return;
  }

  BspSpiCsDeselect(obj->active_cs);
  if (obj->user_rx != NULL && obj->transfer_len > 0U)
  {
    memcpy(obj->user_rx, obj->dma_rx, obj->transfer_len);
  }

  BspSpiDoneCallback cb = obj->done_cb;
  void *ctx = obj->done_ctx;
  obj->done_cb = NULL;
  obj->done_ctx = NULL;
  obj->async_busy = false;

  if (cb != NULL)
  {
    cb(true, ctx);
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  BspSpiObject *obj = BspSpiFind(hspi);
  if (obj == NULL)
  {
    return;
  }

  // 立即拉高 CS 防止从机总线卡死；严禁在 ISR 内调阻塞 HAL_SPI_Abort
  BspSpiCsDeselect(obj->active_cs);
  obj->recovery_needed = true;

  BspSpiDoneCallback cb = obj->done_cb;
  void *ctx = obj->done_ctx;
  obj->done_cb = NULL;
  obj->done_ctx = NULL;
  obj->async_busy = false;

  if (cb != NULL)
  {
    cb(false, ctx);
  }
}
