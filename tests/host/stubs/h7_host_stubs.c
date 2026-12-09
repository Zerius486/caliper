#include "stm32h7xx_hal.h"

#include <string.h>

#define HOST_UART_TX_CAP 512U

static uint32_t s_host_tick_ms = 0U;
static uint32_t s_host_irq_lock_count = 0U;
static uint8_t s_host_last_uart_tx[HOST_UART_TX_CAP];
static uint16_t s_host_last_uart_tx_len = 0U;

uint32_t HAL_GetTick(void)
{
  return s_host_tick_ms;
}

void HAL_Delay(uint32_t delay_ms)
{
  s_host_tick_ms += delay_ms;
}

void HostResetEnv(void)
{
  s_host_tick_ms = 0U;
  s_host_irq_lock_count = 0U;
  s_host_last_uart_tx_len = 0U;
  memset(s_host_last_uart_tx, 0, sizeof(s_host_last_uart_tx));
}

void HostSetTick(uint32_t tick_ms)
{
  s_host_tick_ms = tick_ms;
}

void HostAdvanceTick(uint32_t delta_ms)
{
  s_host_tick_ms += delta_ms;
}

uint32_t HostGetIrqLockCount(void)
{
  return s_host_irq_lock_count;
}

void HostIncIrqLockCount(void)
{
  s_host_irq_lock_count++;
}

void HostGetLastUartTx(const uint8_t **data, uint16_t *len)
{
  if (data != NULL)
  {
    *data = s_host_last_uart_tx;
  }
  if (len != NULL)
  {
    *len = s_host_last_uart_tx_len;
  }
}

typedef void (*HostUartRxCallback)(uint8_t *rx_buffer, uint16_t rx_length);
typedef void (*HostSpiRxCallback)(uint8_t *rx_buffer, uint16_t rx_length);

__attribute__((weak)) bool UartIsRs485(UART_HandleTypeDef *huart)
{
  return huart != NULL && (huart->Instance == 2U || huart->Instance == 3U);
}

__attribute__((weak)) bool UartSetBaudrate(UART_HandleTypeDef *huart,
                                           uint32_t baudrate)
{
  (void)huart;
  return huart != NULL && baudrate > 0U;
}

__attribute__((weak)) void UartInit(UART_HandleTypeDef *huart,
                                    HostUartRxCallback callback)
{
  (void)huart;
  (void)callback;
}

__attribute__((weak)) bool UartTransmitTry(UART_HandleTypeDef *huart,
                                           uint8_t *tx_data, uint16_t tx_length)
{
  (void)huart;
  if (tx_data == NULL || tx_length == 0U || tx_length > HOST_UART_TX_CAP)
  {
    return false;
  }
  memcpy(s_host_last_uart_tx, tx_data, tx_length);
  s_host_last_uart_tx_len = tx_length;
  return true;
}

__attribute__((weak)) void UartTransmit(UART_HandleTypeDef *huart,
                                        uint8_t *tx_data, uint16_t tx_length)
{
  (void)UartTransmitTry(huart, tx_data, tx_length);
}

__attribute__((weak)) bool UartTransmitReady(UART_HandleTypeDef *huart)
{
  (void)huart;
  return true;
}

__attribute__((weak)) void SpiInit(SPI_HandleTypeDef *hspi,
                                   HostSpiRxCallback callback)
{
  (void)hspi;
  (void)callback;
}

__attribute__((weak)) void SpiTransmitReceive(SPI_HandleTypeDef *hspi,
                                              uint8_t *tx_data,
                                              uint8_t *rx_data, uint16_t length)
{
  (void)hspi;
  (void)tx_data;
  (void)rx_data;
  (void)length;
}

__attribute__((weak)) HAL_StatusTypeDef SpiTransmitReceiveBlocking(
    SPI_HandleTypeDef *hspi, uint8_t *tx_data, uint8_t *rx_data,
    uint16_t length, uint32_t timeout)
{
  (void)hspi;
  (void)tx_data;
  (void)rx_data;
  (void)length;
  (void)timeout;
  return HAL_OK;
}

__attribute__((weak)) void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx,
                                             uint16_t GPIO_Pin,
                                             GPIO_PinState PinState)
{
  (void)GPIOx;
  (void)GPIO_Pin;
  (void)PinState;
}

__attribute__((weak)) void PwmInit(TIM_HandleTypeDef *htim, uint32_t channel)
{
  (void)htim;
  (void)channel;
}

__attribute__((weak)) void PwmSetDutyRatio(TIM_HandleTypeDef *htim,
                                           uint32_t channel, float duty_ratio)
{
  (void)htim;
  (void)channel;
  (void)duty_ratio;
}
