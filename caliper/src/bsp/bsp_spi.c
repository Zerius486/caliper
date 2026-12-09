#include "bsp_spi.h"

#include <stdint.h>
#include <string.h>

#include "bsp_critical.h"
#include "stm32h7xx_hal.h"

// SPI对象实例
SpiObject g_spi_object[kSpiNbr]
    __attribute__((section(".dma_buffer"), aligned(32))) = {0};

/**
 * @brief 获取已绑定SPI句柄的对象实例索引
 * @param hspi SPI句柄
 * @return SPI对象实例索引，0xFF表示未找到或无效
 */
static uint8_t SpiIndex(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return 0xFFU;
  }
  for (uint8_t i = 0U; i < (uint8_t)kSpiNbr; ++i)
  {
    if (g_spi_object[i].hspi == hspi)
    {
      return i;
    }
  }
  return 0xFFU;
}

static uint8_t SpiFindOrAllocIndex(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return 0xFFU;
  }
  uint32_t primask = BspEnterCritical();
  uint8_t empty_index = 0xFFU;
  for (uint8_t i = 0U; i < (uint8_t)kSpiNbr; ++i)
  {
    if (g_spi_object[i].hspi == hspi)
    {
      BspExitCritical(primask);
      return i;
    }
    if (empty_index == 0xFFU && g_spi_object[i].hspi == NULL)
    {
      empty_index = i;
    }
  }
  if (empty_index != 0xFFU)
  {
    g_spi_object[empty_index].hspi = hspi;
  }
  BspExitCritical(primask);
  return empty_index;
}

/**
 * @brief 初始化SPI
 * @param hspi SPI句柄
 * @param callback 接收回调函数指针
 */
void SpiInit(SPI_HandleTypeDef *hspi, SpiRxCallback callback)
{
  uint32_t index = SpiFindOrAllocIndex(hspi);
  if (index == 0xFFU)
  {
    return;
  }

  g_spi_object[index].hspi = hspi;
  g_spi_object[index].rx_buffer_user = NULL;
  g_spi_object[index].transfer_length = 0;
  g_spi_object[index].callback = callback;
}

/**
 * @brief SPI同时发送和接收数据
 * @param hspi SPI句柄
 * @param tx_data 发送数据指针
 * @param rx_data 接收数据指针 (可以为NULL，如果不需要接收)
 * @param length 数据长度
 */
void SpiTransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *tx_data,
                        uint8_t *rx_data, uint16_t length)
{
  uint32_t index = SpiFindOrAllocIndex(hspi);
  if (index == 0xFFU || tx_data == NULL || length == 0U ||
      length > kSpiBufferSize)
  {
    return;
  }

  uint32_t primask = BspEnterCritical();
  if (hspi->State != HAL_SPI_STATE_READY)
  {
    BspExitCritical(primask);
    return;
  }

  memcpy(g_spi_object[index].tx_buffer, tx_data, length);
  g_spi_object[index].rx_buffer_user = rx_data;
  g_spi_object[index].transfer_length = length;
  if (HAL_SPI_TransmitReceive_DMA(hspi, g_spi_object[index].tx_buffer,
                                  g_spi_object[index].rx_buffer,
                                  length) != HAL_OK)
  {
    g_spi_object[index].rx_buffer_user = NULL;
    g_spi_object[index].transfer_length = 0;
  }
  BspExitCritical(primask);
}

HAL_StatusTypeDef SpiTransmitReceiveBlocking(SPI_HandleTypeDef *hspi,
                                             uint8_t *tx_data, uint8_t *rx_data,
                                             uint16_t length, uint32_t timeout)
{
  if (hspi == NULL || tx_data == NULL || rx_data == NULL || length == 0U ||
      length > kSpiBufferSize)
  {
    return HAL_ERROR;
  }

  return HAL_SPI_TransmitReceive(hspi, tx_data, rx_data, length, timeout);
}

/**
 * @brief HAL库 SPI传输完成回调函数
 * @param hspi SPI句柄
 */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  uint32_t index = SpiIndex(hspi);
  if (index == 0xFFU)
  {
    return;
  }

  uint16_t transfer_length = g_spi_object[index].transfer_length;
  uint8_t *rx_buffer_user = g_spi_object[index].rx_buffer_user;
  SpiRxCallback callback = g_spi_object[index].callback;
  if (rx_buffer_user != NULL && transfer_length > 0U)
  {
    memcpy(rx_buffer_user, g_spi_object[index].rx_buffer, transfer_length);
  }

  // 在调用用户回调前清空状态，避免回调内链式发起下一次 DMA 传输后被覆盖
  g_spi_object[index].rx_buffer_user = NULL;
  g_spi_object[index].transfer_length = 0;

  if (callback != NULL)
  {
    callback(g_spi_object[index].rx_buffer, transfer_length);
  }
}

/**
 * @brief HAL库 SPI错误回调函数
 * @param hspi SPI句柄
 */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  uint32_t index = SpiIndex(hspi);
  if (index == 0xFFU)
  {
    return;
  }

  g_spi_object[index].rx_buffer_user = NULL;
  g_spi_object[index].transfer_length = 0;
  (void)HAL_SPI_Abort(hspi);
}
