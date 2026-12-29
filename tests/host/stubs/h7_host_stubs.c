#include "board_config.h"
#include "event_groups.h"
#include "stm32h7xx_hal.h"
#include "task.h"

#include <string.h>

enum
{
  kHostUartTxCap = 512U,
  kHostCanFifoCap = 32U,
};

RCC_TypeDef g_host_rcc = {0};
PWR_TypeDef g_host_pwr = {0};
SCB_Type g_host_scb = {0};
CoreDebug_Type g_host_coredebug = {0};
DWT_Type g_host_dwt = {0};
GPIO_TypeDef g_host_gpioa = {0};
GPIO_TypeDef g_host_gpiob = {0};
GPIO_TypeDef g_host_gpioc = {0};
GPIO_TypeDef g_host_gpioe = {0};
TIM_TypeDef g_host_tim3 = {0};
IWDG_TypeDef g_host_iwdg1 = {0};
uint32_t SystemCoreClock = 480000000U;

static USART_TypeDef s_usart1_reg = {0};
static USART_TypeDef s_usart2_reg = {0};
static USART_TypeDef s_usart3_reg = {0};
static USART_TypeDef s_uart5_reg = {0};
static USART_TypeDef s_uart7_reg = {0};
static USART_TypeDef s_usart10_reg = {0};

static DMA_HandleTypeDef s_dma_uart1_tx = {.State = HAL_DMA_STATE_READY};
static DMA_HandleTypeDef s_dma_uart2_tx = {.State = HAL_DMA_STATE_READY};
static DMA_HandleTypeDef s_dma_uart3_tx = {.State = HAL_DMA_STATE_READY};
static DMA_HandleTypeDef s_dma_uart7_tx = {.State = HAL_DMA_STATE_READY};
static DMA_HandleTypeDef s_dma_uart10_tx = {.State = HAL_DMA_STATE_READY};

static FDCAN_GlobalTypeDef s_fdcan1_reg = {0};
static FDCAN_GlobalTypeDef s_fdcan2_reg = {0};
static FDCAN_GlobalTypeDef s_fdcan3_reg = {0};

UART_HandleTypeDef huart1 = {.Instance = &s_usart1_reg, .hdmatx = &s_dma_uart1_tx};
UART_HandleTypeDef huart2 = {.Instance = &s_usart2_reg, .hdmatx = &s_dma_uart2_tx};
UART_HandleTypeDef huart3 = {.Instance = &s_usart3_reg, .hdmatx = &s_dma_uart3_tx};
UART_HandleTypeDef huart5 = {.Instance = &s_uart5_reg, .hdmatx = NULL};
UART_HandleTypeDef huart7 = {.Instance = &s_uart7_reg, .hdmatx = &s_dma_uart7_tx};
UART_HandleTypeDef huart10 = {.Instance = &s_usart10_reg, .hdmatx = &s_dma_uart10_tx};
SPI_HandleTypeDef hspi2 = {.Instance = 2U, .State = HAL_SPI_STATE_READY};
TIM_HandleTypeDef htim3 = {.Instance = &g_host_tim3};
FDCAN_HandleTypeDef hfdcan1 = {.Instance = &s_fdcan1_reg, .State = HAL_FDCAN_STATE_RESET};
FDCAN_HandleTypeDef hfdcan2 = {.Instance = &s_fdcan2_reg, .State = HAL_FDCAN_STATE_RESET};
FDCAN_HandleTypeDef hfdcan3 = {.Instance = &s_fdcan3_reg, .State = HAL_FDCAN_STATE_RESET};

static uint32_t s_tick_ms = 0U;
static uint32_t s_basepri = 0U;
static uint32_t s_basepri_lock_count = 0U;

static uint8_t s_uart_last_tx[kHostUartTxCap];
static uint16_t s_uart_last_tx_len = 0U;
static uint32_t s_uart_tx_count = 0U;
static uint16_t s_uart_rx_write_pos[6] = {0};

static bool s_can_tx_busy[3] = {false, false, false};
static HostCanFrame s_can_tx_fifo[kHostCanFifoCap];
static uint32_t s_can_tx_head = 0U;
static uint32_t s_can_tx_tail = 0U;
static uint32_t s_can_tx_count = 0U;

static HostCanFrame s_can_rx_fifo[3][kHostCanFifoCap];
static uint32_t s_can_rx_head[3] = {0};
static uint32_t s_can_rx_tail[3] = {0};
static uint32_t s_can_rx_count[3] = {0};

static HostSpiMockFn s_spi_mock_fn = NULL;
static void *s_spi_mock_ctx = NULL;
static bool s_spi_async_hold = false;
static uint8_t *s_spi_pending_rx = NULL;
static uint16_t s_spi_pending_len = 0U;
static uint8_t s_spi_pending_tx[64];

static uint32_t s_iwdg_feed_count = 0U;
static uint32_t s_iwdg_last_prescaler = 0U;
static uint32_t s_iwdg_last_reload = 0U;
static uint32_t s_task_notify_count = 0U;

static int HostUartSlot(const UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    return 0;
  }
  if (huart == &huart2)
  {
    return 1;
  }
  if (huart == &huart3)
  {
    return 2;
  }
  if (huart == &huart5)
  {
    return 3;
  }
  if (huart == &huart7)
  {
    return 4;
  }
  if (huart == &huart10)
  {
    return 5;
  }
  return -1;
}

static int HostFdcanSlot(const FDCAN_HandleTypeDef *hfdcan)
{
  if (hfdcan == &hfdcan1)
  {
    return 0;
  }
  if (hfdcan == &hfdcan2)
  {
    return 1;
  }
  if (hfdcan == &hfdcan3)
  {
    return 2;
  }
  return -1;
}

static uint32_t HostDlcToHal(uint8_t dlc)
{
  return ((uint32_t)(dlc <= 8U ? dlc : 8U)) << 16U;
}

static uint8_t HostHalToDlc(uint32_t hal_dlc)
{
  uint32_t d = (hal_dlc >> 16U) & 0x0FU;
  return (uint8_t)(d <= 8U ? d : 8U);
}

void HostResetEnv(void)
{
  memset(&g_host_rcc, 0, sizeof(g_host_rcc));
  memset(&g_host_pwr, 0, sizeof(g_host_pwr));
  memset(&g_host_scb, 0, sizeof(g_host_scb));
  memset(&g_host_coredebug, 0, sizeof(g_host_coredebug));
  memset(&g_host_dwt, 0, sizeof(g_host_dwt));
  memset(&g_host_gpioa, 0, sizeof(g_host_gpioa));
  memset(&g_host_gpiob, 0, sizeof(g_host_gpiob));
  memset(&g_host_gpioc, 0, sizeof(g_host_gpioc));
  memset(&g_host_gpioe, 0, sizeof(g_host_gpioe));
  memset(&g_host_tim3, 0, sizeof(g_host_tim3));
  g_host_tim3.ARR = 9999U;
  g_host_gpioa.IDR = USER_KEY_Pin; // 默认松开（上拉为高）
  SystemCoreClock = 480000000U;

  memset(&s_usart1_reg, 0, sizeof(s_usart1_reg));
  memset(&s_usart2_reg, 0, sizeof(s_usart2_reg));
  memset(&s_usart3_reg, 0, sizeof(s_usart3_reg));
  memset(&s_uart5_reg, 0, sizeof(s_uart5_reg));
  memset(&s_uart7_reg, 0, sizeof(s_uart7_reg));
  memset(&s_usart10_reg, 0, sizeof(s_usart10_reg));
  // DM-MC02 硬件 RS485 串口：USART2 / USART3 使能 CR3.DEM
  s_usart2_reg.CR3 = USART_CR3_DEM;
  s_usart3_reg.CR3 = USART_CR3_DEM;

  s_dma_uart1_tx.State = HAL_DMA_STATE_READY;
  s_dma_uart2_tx.State = HAL_DMA_STATE_READY;
  s_dma_uart3_tx.State = HAL_DMA_STATE_READY;
  s_dma_uart7_tx.State = HAL_DMA_STATE_READY;
  s_dma_uart10_tx.State = HAL_DMA_STATE_READY;

  UART_HandleTypeDef *uarts[6] = {&huart1, &huart2, &huart3, &huart5, &huart7, &huart10};
  for (int i = 0; i < 6; ++i)
  {
    uarts[i]->gState = HAL_UART_STATE_READY;
    uarts[i]->ErrorCode = HAL_UART_ERROR_NONE;
    uarts[i]->RxEventType = HAL_UART_RXEVENT_IDLE;
    uarts[i]->rx_dma_buf = NULL;
    uarts[i]->rx_dma_size = 0U;
    uarts[i]->Init.BaudRate = 115200U;
    s_uart_rx_write_pos[i] = 0U;
  }

  memset(&s_fdcan1_reg, 0, sizeof(s_fdcan1_reg));
  memset(&s_fdcan2_reg, 0, sizeof(s_fdcan2_reg));
  memset(&s_fdcan3_reg, 0, sizeof(s_fdcan3_reg));
  hfdcan1.State = HAL_FDCAN_STATE_RESET;
  hfdcan2.State = HAL_FDCAN_STATE_RESET;
  hfdcan3.State = HAL_FDCAN_STATE_RESET;

  hspi2.State = HAL_SPI_STATE_READY;

  s_tick_ms = 0U;
  s_basepri = 0U;
  s_basepri_lock_count = 0U;

  memset(s_uart_last_tx, 0, sizeof(s_uart_last_tx));
  s_uart_last_tx_len = 0U;
  s_uart_tx_count = 0U;

  memset(s_can_tx_busy, 0, sizeof(s_can_tx_busy));
  s_can_tx_head = 0U;
  s_can_tx_tail = 0U;
  s_can_tx_count = 0U;
  memset(s_can_rx_head, 0, sizeof(s_can_rx_head));
  memset(s_can_rx_tail, 0, sizeof(s_can_rx_tail));
  memset(s_can_rx_count, 0, sizeof(s_can_rx_count));

  s_spi_mock_fn = NULL;
  s_spi_mock_ctx = NULL;
  s_spi_async_hold = false;
  s_spi_pending_rx = NULL;
  s_spi_pending_len = 0U;

  s_iwdg_feed_count = 0U;
  s_iwdg_last_prescaler = 0U;
  s_iwdg_last_reload = 0U;
  s_task_notify_count = 0U;
}

void HostSetTick(uint32_t tick_ms)
{
  s_tick_ms = tick_ms;
}

void HostAdvanceTick(uint32_t delta_ms)
{
  s_tick_ms += delta_ms;
}

void HostSetCycles(uint32_t cycles)
{
  g_host_dwt.CYCCNT = cycles;
}

void HostAdvanceCycles(uint32_t delta_cycles)
{
  g_host_dwt.CYCCNT += delta_cycles;
}

uint32_t HostGetBasepri(void)
{
  return s_basepri;
}

uint32_t HostGetBasepriLockCount(void)
{
  return s_basepri_lock_count;
}

/* ======================== CMSIS / HAL Core ======================== */

uint32_t __get_BASEPRI(void)
{
  return s_basepri;
}

void __set_BASEPRI(uint32_t basepri)
{
  if (basepri != 0U && s_basepri == 0U)
  {
    s_basepri_lock_count++;
  }
  s_basepri = basepri;
}

void __disable_irq(void)
{
}

void __enable_irq(void)
{
}

uint32_t HAL_GetTick(void)
{
  return s_tick_ms;
}

void HAL_Delay(uint32_t delay_ms)
{
  s_tick_ms += delay_ms;
}

void HAL_PWR_EnableBkUpAccess(void)
{
  g_host_pwr.CR1 |= PWR_CR1_DBP;
}

HAL_StatusTypeDef HAL_PWREx_EnableBkUpReg(void)
{
  return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
  if (GPIOx == NULL)
  {
    return;
  }
  if (PinState == GPIO_PIN_SET)
  {
    GPIOx->ODR |= GPIO_Pin;
  }
  else
  {
    GPIOx->ODR &= (uint32_t)(~GPIO_Pin);
  }
}

GPIO_PinState HAL_GPIO_ReadPin(const GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
  if (GPIOx == NULL)
  {
    return GPIO_PIN_RESET;
  }
  return ((GPIOx->IDR & GPIO_Pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

/* ======================== UART HAL Mock ======================== */

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return HAL_ERROR;
  }
  huart->gState = HAL_UART_STATE_READY;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return HAL_ERROR;
  }
  huart->gState = HAL_UART_STATE_READY;
  if (huart->hdmatx != NULL)
  {
    huart->hdmatx->State = HAL_DMA_STATE_READY;
  }
  int slot = HostUartSlot(huart);
  if (slot >= 0)
  {
    s_uart_rx_write_pos[slot] = 0U;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return HAL_ERROR;
  }
  int slot = HostUartSlot(huart);
  if (slot >= 0)
  {
    s_uart_rx_write_pos[slot] = 0U;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return HAL_ERROR;
  }
  huart->gState = HAL_UART_STATE_READY;
  if (huart->hdmatx != NULL)
  {
    huart->hdmatx->State = HAL_DMA_STATE_READY;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData,
                                               uint16_t Size)
{
  if (huart == NULL || pData == NULL || Size == 0U)
  {
    return HAL_ERROR;
  }
  huart->rx_dma_buf = pData;
  huart->rx_dma_size = Size;
  int slot = HostUartSlot(huart);
  if (slot >= 0)
  {
    s_uart_rx_write_pos[slot] = 0U;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData,
                                        uint16_t Size)
{
  if (huart == NULL || pData == NULL || Size == 0U || Size > kHostUartTxCap)
  {
    return HAL_ERROR;
  }
  if (huart->gState != HAL_UART_STATE_READY ||
      (huart->hdmatx != NULL && huart->hdmatx->State != HAL_DMA_STATE_READY))
  {
    return HAL_BUSY;
  }
  memcpy(s_uart_last_tx, pData, Size);
  s_uart_last_tx_len = Size;
  s_uart_tx_count++;
  return HAL_OK;
}

HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(const UART_HandleTypeDef *huart)
{
  return (huart != NULL) ? huart->RxEventType : HAL_UART_RXEVENT_IDLE;
}

void HostUartSetTxBusy(UART_HandleTypeDef *huart, bool busy)
{
  if (huart == NULL)
  {
    return;
  }
  huart->gState = busy ? HAL_UART_STATE_BUSY_TX : HAL_UART_STATE_READY;
  if (huart->hdmatx != NULL)
  {
    huart->hdmatx->State = busy ? HAL_DMA_STATE_BUSY : HAL_DMA_STATE_READY;
  }
}

void HostUartGetLastTx(const uint8_t **data, uint16_t *len)
{
  if (data != NULL)
  {
    *data = s_uart_last_tx;
  }
  if (len != NULL)
  {
    *len = s_uart_last_tx_len;
  }
}

uint32_t HostUartGetTxCount(void)
{
  return s_uart_tx_count;
}

void HostUartInjectRxBytes(UART_HandleTypeDef *huart, const uint8_t *bytes, uint16_t len,
                           HAL_UART_RxEventTypeTypeDef event_type)
{
  int slot = HostUartSlot(huart);
  if (slot < 0 || huart->rx_dma_buf == NULL || huart->rx_dma_size == 0U || bytes == NULL ||
      len == 0U)
  {
    return;
  }

  uint16_t pos = s_uart_rx_write_pos[slot];
  for (uint16_t i = 0U; i < len; ++i)
  {
    huart->rx_dma_buf[pos] = bytes[i];
    pos++;
    if (pos == huart->rx_dma_size)
    {
      s_uart_rx_write_pos[slot] = 0U;
      huart->RxEventType = HAL_UART_RXEVENT_TC;
      HAL_UARTEx_RxEventCallback(huart, huart->rx_dma_size);
      pos = 0U;
    }
  }
  s_uart_rx_write_pos[slot] = pos;
  if (pos > 0U || event_type == HAL_UART_RXEVENT_IDLE)
  {
    huart->RxEventType = event_type;
    uint16_t reported_pos =
        (pos == 0U && event_type == HAL_UART_RXEVENT_IDLE) ? huart->rx_dma_size : pos;
    HAL_UARTEx_RxEventCallback(huart, reported_pos);
  }
}

void HostUartInjectRawRxEvent(UART_HandleTypeDef *huart, uint16_t rx_pos,
                              HAL_UART_RxEventTypeTypeDef event_type)
{
  if (huart == NULL)
  {
    return;
  }
  huart->RxEventType = event_type;
  HAL_UARTEx_RxEventCallback(huart, rx_pos);
}

void HostUartInjectError(UART_HandleTypeDef *huart, uint32_t error_code)
{
  if (huart == NULL)
  {
    return;
  }
  huart->ErrorCode = error_code;
  HAL_UART_ErrorCallback(huart);
}

/* ======================== FDCAN HAL Mock ======================== */

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *hfdcan,
                                         const FDCAN_FilterTypeDef *sFilterConfig)
{
  (void)sFilterConfig;
  return (hfdcan != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *hfdcan, uint32_t NonMatchingStd,
                                               uint32_t NonMatchingExt, uint32_t RejectRemoteStd,
                                               uint32_t RejectRemoteExt)
{
  (void)NonMatchingStd;
  (void)NonMatchingExt;
  (void)RejectRemoteStd;
  (void)RejectRemoteExt;
  return (hfdcan != NULL && hfdcan->State != HAL_FDCAN_STATE_BUSY) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *hfdcan)
{
  if (hfdcan == NULL)
  {
    return HAL_ERROR;
  }
  hfdcan->State = HAL_FDCAN_STATE_BUSY;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *hfdcan)
{
  if (hfdcan == NULL)
  {
    return HAL_ERROR;
  }
  hfdcan->State = HAL_FDCAN_STATE_READY;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *hfdcan, uint32_t ActiveITs,
                                                 uint32_t BufferIndexes)
{
  (void)ActiveITs;
  (void)BufferIndexes;
  return (hfdcan != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                const FDCAN_TxHeaderTypeDef *pTxHeader,
                                                const uint8_t *pTxData)
{
  int slot = HostFdcanSlot(hfdcan);
  if (slot < 0 || pTxHeader == NULL || pTxData == NULL)
  {
    return HAL_ERROR;
  }
  if (s_can_tx_busy[slot])
  {
    return HAL_BUSY;
  }
  if (s_can_tx_count >= kHostCanFifoCap)
  {
    return HAL_BUSY;
  }
  HostCanFrame *f = &s_can_tx_fifo[s_can_tx_tail];
  f->std_id = pTxHeader->Identifier;
  f->dlc = HostHalToDlc(pTxHeader->DataLength);
  memset(f->data, 0, sizeof(f->data));
  memcpy(f->data, pTxData, f->dlc);
  s_can_tx_tail = (s_can_tx_tail + 1U) % kHostCanFifoCap;
  s_can_tx_count++;
  return HAL_OK;
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo)
{
  (void)RxFifo;
  int slot = HostFdcanSlot(hfdcan);
  return (slot >= 0) ? s_can_rx_count[slot] : 0U;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo,
                                         FDCAN_RxHeaderTypeDef *pRxHeader, uint8_t *pRxData)
{
  (void)RxFifo;
  int slot = HostFdcanSlot(hfdcan);
  if (slot < 0 || pRxHeader == NULL || pRxData == NULL || s_can_rx_count[slot] == 0U)
  {
    return HAL_ERROR;
  }
  HostCanFrame *f = &s_can_rx_fifo[slot][s_can_rx_head[slot]];
  pRxHeader->Identifier = f->std_id;
  pRxHeader->IdType = FDCAN_STANDARD_ID;
  pRxHeader->DataLength = HostDlcToHal(f->dlc);
  memcpy(pRxData, f->data, 8U);
  s_can_rx_head[slot] = (s_can_rx_head[slot] + 1U) % kHostCanFifoCap;
  s_can_rx_count[slot]--;
  return HAL_OK;
}

void HostFdcanSetTxBusy(FDCAN_HandleTypeDef *hfdcan, bool busy)
{
  int slot = HostFdcanSlot(hfdcan);
  if (slot >= 0)
  {
    s_can_tx_busy[slot] = busy;
  }
}

bool HostFdcanPushRx(FDCAN_HandleTypeDef *hfdcan, uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
  int slot = HostFdcanSlot(hfdcan);
  if (slot < 0 || dlc > 8U || (dlc > 0U && data == NULL) || s_can_rx_count[slot] >= kHostCanFifoCap)
  {
    return false;
  }
  HostCanFrame *f = &s_can_rx_fifo[slot][s_can_rx_tail[slot]];
  f->std_id = std_id;
  f->dlc = dlc;
  memset(f->data, 0, sizeof(f->data));
  if (dlc > 0U)
  {
    memcpy(f->data, data, dlc);
  }
  s_can_rx_tail[slot] = (s_can_rx_tail[slot] + 1U) % kHostCanFifoCap;
  s_can_rx_count[slot]++;
  return true;
}

void HostFdcanFireRxIrq(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
  HAL_FDCAN_RxFifo0Callback(hfdcan, its);
}

void HostFdcanTriggerBusOff(FDCAN_HandleTypeDef *hfdcan)
{
  if (hfdcan != NULL && hfdcan->Instance != NULL)
  {
    hfdcan->Instance->CCCR |= FDCAN_CCCR_INIT;
    HAL_FDCAN_ErrorStatusCallback(hfdcan, FDCAN_IT_BUS_OFF);
  }
}

uint32_t HostFdcanGetTxCount(void)
{
  return s_can_tx_count;
}

bool HostFdcanPopTx(HostCanFrame *out)
{
  if (out == NULL || s_can_tx_count == 0U)
  {
    return false;
  }
  *out = s_can_tx_fifo[s_can_tx_head];
  s_can_tx_head = (s_can_tx_head + 1U) % kHostCanFifoCap;
  s_can_tx_count--;
  return true;
}

void HostFdcanClearTx(void)
{
  s_can_tx_head = 0U;
  s_can_tx_tail = 0U;
  s_can_tx_count = 0U;
}

/* ======================== SPI HAL Mock ======================== */

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
  (void)Timeout;
  if (hspi == NULL || pTxData == NULL || pRxData == NULL || Size == 0U)
  {
    return HAL_ERROR;
  }
  memset(pRxData, 0, Size);
  if (s_spi_mock_fn != NULL)
  {
    s_spi_mock_fn(pTxData, pRxData, Size, s_spi_mock_ctx);
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *hspi, uint8_t *pTxData,
                                              uint8_t *pRxData, uint16_t Size)
{
  if (hspi == NULL || pTxData == NULL || pRxData == NULL || Size == 0U || Size > 64U)
  {
    return HAL_ERROR;
  }
  if (hspi->State != HAL_SPI_STATE_READY)
  {
    return HAL_BUSY;
  }
  memcpy(s_spi_pending_tx, pTxData, Size);
  s_spi_pending_rx = pRxData;
  s_spi_pending_len = Size;
  hspi->State = HAL_SPI_STATE_BUSY_TX_RX;
  if (!s_spi_async_hold)
  {
    HostSpiCompleteAsync(hspi);
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return HAL_ERROR;
  }
  hspi->State = HAL_SPI_STATE_READY;
  s_spi_pending_rx = NULL;
  s_spi_pending_len = 0U;
  return HAL_OK;
}

void HostSpiSetMock(HostSpiMockFn fn, void *ctx)
{
  s_spi_mock_fn = fn;
  s_spi_mock_ctx = ctx;
}

void HostSpiSetAsyncMode(bool hold_until_complete)
{
  s_spi_async_hold = hold_until_complete;
}

void HostSpiCompleteAsync(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL || hspi->State != HAL_SPI_STATE_BUSY_TX_RX)
  {
    return;
  }
  if (s_spi_pending_rx != NULL && s_spi_pending_len > 0U)
  {
    memset(s_spi_pending_rx, 0, s_spi_pending_len);
    if (s_spi_mock_fn != NULL)
    {
      s_spi_mock_fn(s_spi_pending_tx, s_spi_pending_rx, s_spi_pending_len, s_spi_mock_ctx);
    }
  }
  hspi->State = HAL_SPI_STATE_READY;
  HAL_SPI_TxRxCpltCallback(hspi);
}

void HostSpiTriggerError(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return;
  }
  HAL_SPI_ErrorCallback(hspi);
}

/* ======================== TIM & IWDG HAL Mock ======================== */

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
  if (htim == NULL || htim->Instance == NULL)
  {
    return HAL_ERROR;
  }
  if (Channel == TIM_CHANNEL_4)
  {
    htim->Instance->CCER |= TIM_CCER_CC4E;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel)
{
  if (htim == NULL || htim->Instance == NULL)
  {
    return HAL_ERROR;
  }
  if (Channel == TIM_CHANNEL_4)
  {
    htim->Instance->CCER &= ~TIM_CCER_CC4E;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *hiwdg)
{
  if (hiwdg == NULL || hiwdg->Instance == NULL)
  {
    return HAL_ERROR;
  }
  s_iwdg_last_prescaler = hiwdg->Init.Prescaler;
  s_iwdg_last_reload = hiwdg->Init.Reload;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *hiwdg)
{
  if (hiwdg == NULL || hiwdg->Instance == NULL)
  {
    return HAL_ERROR;
  }
  s_iwdg_feed_count++;
  return HAL_OK;
}

uint32_t HostIwdgGetFeedCount(void)
{
  return s_iwdg_feed_count;
}

uint32_t HostIwdgGetLastPrescaler(void)
{
  return s_iwdg_last_prescaler;
}

uint32_t HostIwdgGetLastReload(void)
{
  return s_iwdg_last_reload;
}

/* ======================== Native FreeRTOS Stubs ======================== */

TickType_t xTaskGetTickCount(void)
{
  return (TickType_t)s_tick_ms;
}

BaseType_t xTaskDelayUntil(TickType_t *pxPreviousWakeTime, TickType_t xTimeIncrement)
{
  if (pxPreviousWakeTime != NULL)
  {
    *pxPreviousWakeTime += xTimeIncrement;
  }
  s_tick_ms += xTimeIncrement;
  return pdTRUE;
}

uint32_t ulTaskNotifyTake(BaseType_t xClearCountOnExit, TickType_t xTicksToWait)
{
  (void)xClearCountOnExit;
  (void)xTicksToWait;
  return 1U;
}

void vTaskNotifyGiveFromISR(TaskHandle_t xTaskToNotify, BaseType_t *pxHigherPriorityTaskWoken)
{
  (void)xTaskToNotify;
  s_task_notify_count++;
  if (pxHigherPriorityTaskWoken != NULL)
  {
    *pxHigherPriorityTaskWoken = pdFALSE;
  }
}

UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t xTask)
{
  (void)xTask;
  return 256U;
}

uint32_t HostGetTaskNotifyCount(void)
{
  return s_task_notify_count;
}

EventBits_t xEventGroupSetBits(EventGroupHandle_t xEventGroup, EventBits_t uxBitsToSet)
{
  (void)xEventGroup;
  return uxBitsToSet;
}

EventBits_t xEventGroupWaitBits(EventGroupHandle_t xEventGroup, EventBits_t uxBitsToWaitFor,
                                BaseType_t xClearOnExit, BaseType_t xWaitForAllBits,
                                TickType_t xTicksToWait)
{
  (void)xEventGroup;
  (void)xClearOnExit;
  (void)xWaitForAllBits;
  (void)xTicksToWait;
  return uxBitsToWaitFor;
}

__attribute__((weak)) void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  (void)huart;
  (void)Size;
}

__attribute__((weak)) void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  (void)huart;
}

__attribute__((weak)) void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                                                     uint32_t RxFifo0ITs)
{
  (void)hfdcan;
  (void)RxFifo0ITs;
}

__attribute__((weak)) void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                                         uint32_t ErrorStatusITs)
{
  (void)hfdcan;
  (void)ErrorStatusITs;
}

__attribute__((weak)) void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  (void)hspi;
}

__attribute__((weak)) void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  (void)hspi;
}
