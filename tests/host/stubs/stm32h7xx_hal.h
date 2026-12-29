#ifndef STM32H7XX_HAL_H
#define STM32H7XX_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define CLEAR_BIT(REG, BIT) ((REG) &= ~(BIT))

  typedef enum
  {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U,
  } HAL_StatusTypeDef;

  /* ======================== GPIO ======================== */

  typedef struct
  {
    volatile uint32_t MODER;
    volatile uint32_t BSRR;
    volatile uint32_t ODR;
    volatile uint32_t IDR;
  } GPIO_TypeDef;

  typedef enum
  {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET = 1U,
  } GPIO_PinState;

#define GPIO_PIN_0 ((uint16_t)0x0001U)
#define GPIO_PIN_1 ((uint16_t)0x0002U)
#define GPIO_PIN_3 ((uint16_t)0x0008U)
#define GPIO_PIN_10 ((uint16_t)0x0400U)
#define GPIO_PIN_12 ((uint16_t)0x1000U)
#define GPIO_PIN_13 ((uint16_t)0x2000U)
#define GPIO_PIN_14 ((uint16_t)0x4000U)
#define GPIO_PIN_15 ((uint16_t)0x8000U)
#define GPIO_BSRR_BR1 (1U << 17U)
#define GPIO_MODER_MODE1_Msk (3U << 2U)
#define GPIO_MODER_MODE1_0 (1U << 2U)

  /* ======================== Core / RCC / PWR / SCB / DWT ======================== */

  typedef struct
  {
    volatile uint32_t RSR;
    volatile uint32_t AHB4ENR;
    volatile uint32_t APB1LENR;
  } RCC_TypeDef;

#define RCC_RSR_RMVF (1U << 16U)
#define RCC_RSR_IWDG1RSTF (1U << 26U)
#define RCC_AHB4ENR_GPIOBEN (1U << 1U)
#define RCC_AHB4ENR_BKPRAMEN (1U << 28U)
#define RCC_APB1LENR_TIM3EN (1U << 1U)

  typedef struct
  {
    volatile uint32_t CR1;
  } PWR_TypeDef;

#define PWR_CR1_DBP (1U << 8U)

  typedef struct
  {
    volatile uint32_t SHCSR;
    volatile uint32_t CFSR;
    volatile uint32_t HFSR;
    volatile uint32_t BFAR;
    volatile uint32_t MMFAR;
  } SCB_Type;

#define SCB_SHCSR_MEMFAULTENA_Msk (1U << 16U)
#define SCB_SHCSR_BUSFAULTENA_Msk (1U << 17U)
#define SCB_SHCSR_USGFAULTENA_Msk (1U << 18U)

  typedef struct
  {
    volatile uint32_t DEMCR;
  } CoreDebug_Type;

#define CoreDebug_DEMCR_TRCENA_Msk (1U << 24U)

  typedef struct
  {
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
  } DWT_Type;

#define DWT_CTRL_CYCCNTENA_Msk (1U << 0U)

  extern RCC_TypeDef g_host_rcc;
  extern PWR_TypeDef g_host_pwr;
  extern SCB_Type g_host_scb;
  extern CoreDebug_Type g_host_coredebug;
  extern DWT_Type g_host_dwt;
  extern GPIO_TypeDef g_host_gpioa;
  extern GPIO_TypeDef g_host_gpiob;
  extern GPIO_TypeDef g_host_gpioc;
  extern GPIO_TypeDef g_host_gpioe;
  extern uint32_t SystemCoreClock;

#define RCC (&g_host_rcc)
#define PWR (&g_host_pwr)
#define SCB (&g_host_scb)
#define CoreDebug (&g_host_coredebug)
#define DWT (&g_host_dwt)
#define GPIOA (&g_host_gpioa)
#define GPIOB (&g_host_gpiob)
#define GPIOC (&g_host_gpioc)
#define GPIOE (&g_host_gpioe)

#define __HAL_RCC_BKPRAM_CLK_ENABLE() (RCC->AHB4ENR |= RCC_AHB4ENR_BKPRAMEN)
#define __HAL_DBGMCU_FREEZE_IWDG1() ((void)0)

  void HAL_PWR_EnableBkUpAccess(void);
  HAL_StatusTypeDef HAL_PWREx_EnableBkUpReg(void);

  /* ======================== DMA & UART ======================== */

  typedef enum
  {
    HAL_DMA_STATE_RESET = 0x00U,
    HAL_DMA_STATE_READY = 0x01U,
    HAL_DMA_STATE_BUSY = 0x02U,
  } HAL_DMA_StateTypeDef;

  typedef struct
  {
    volatile HAL_DMA_StateTypeDef State;
  } DMA_HandleTypeDef;

  typedef struct
  {
    volatile uint32_t CR3;
    volatile uint32_t ICR;
  } USART_TypeDef;

#define USART_CR3_DEM (1U << 14U)

  typedef enum
  {
    HAL_UART_STATE_RESET = 0x00U,
    HAL_UART_STATE_READY = 0x20U,
    HAL_UART_STATE_BUSY_TX = 0x21U,
  } HAL_UART_StateTypeDef;

  typedef enum
  {
    HAL_UART_RXEVENT_TC = 0x00U,
    HAL_UART_RXEVENT_HT = 0x01U,
    HAL_UART_RXEVENT_IDLE = 0x02U,
  } HAL_UART_RxEventTypeTypeDef;

#define HAL_UART_ERROR_NONE 0x00U
#define HAL_UART_ERROR_PE 0x01U
#define HAL_UART_ERROR_NE 0x02U
#define HAL_UART_ERROR_FE 0x04U
#define HAL_UART_ERROR_ORE 0x08U
#define HAL_UART_ERROR_DMA 0x10U

#define UART_CLEAR_PEF 0x01U
#define UART_CLEAR_FEF 0x02U
#define UART_CLEAR_NEF 0x04U
#define UART_CLEAR_OREF 0x08U

#define __HAL_UART_CLEAR_FLAG(huart, flag)                                                         \
  do                                                                                               \
  {                                                                                                \
    if ((huart)->Instance != NULL)                                                                 \
    {                                                                                              \
      (huart)->Instance->ICR |= (flag);                                                            \
    }                                                                                              \
  } while (0)

  typedef struct
  {
    uint32_t BaudRate;
  } UART_InitTypeDef;

  typedef struct
  {
    USART_TypeDef *Instance;
    UART_InitTypeDef Init;
    DMA_HandleTypeDef *hdmatx;
    DMA_HandleTypeDef *hdmarx;
    volatile HAL_UART_StateTypeDef gState;
    volatile uint32_t ErrorCode;
    volatile HAL_UART_RxEventTypeTypeDef RxEventType;
    uint8_t *rx_dma_buf;
    uint16_t rx_dma_size;
  } UART_HandleTypeDef;

  HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
  HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart);
  HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);
  HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart);
  HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData,
                                                 uint16_t Size);
  HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData,
                                          uint16_t Size);
  HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(const UART_HandleTypeDef *huart);
  void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
  void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

  /* ======================== FDCAN ======================== */

  typedef struct
  {
    volatile uint32_t CCCR;
    volatile uint32_t TXBCR;
  } FDCAN_GlobalTypeDef;

#define FDCAN_CCCR_INIT (1U << 0U)
#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_FILTER_MASK 0U
#define FDCAN_FILTER_TO_RXFIFO0 0U
#define FDCAN_ACCEPT_IN_RX_FIFO0 0U
#define FDCAN_REJECT 1U
#define FDCAN_FILTER_REMOTE 0U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_NO_TX_EVENTS 0U
#define FDCAN_RX_FIFO0 0U

#define FDCAN_DLC_BYTES_0 0x00000000U
#define FDCAN_DLC_BYTES_1 0x00010000U
#define FDCAN_DLC_BYTES_2 0x00020000U
#define FDCAN_DLC_BYTES_3 0x00030000U
#define FDCAN_DLC_BYTES_4 0x00040000U
#define FDCAN_DLC_BYTES_5 0x00050000U
#define FDCAN_DLC_BYTES_6 0x00060000U
#define FDCAN_DLC_BYTES_7 0x00070000U
#define FDCAN_DLC_BYTES_8 0x00080000U

#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE (1U << 0U)
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST (1U << 3U)
#define FDCAN_IT_ERROR_PASSIVE (1U << 22U)
#define FDCAN_IT_BUS_OFF (1U << 25U)

  typedef enum
  {
    HAL_FDCAN_STATE_RESET = 0U,
    HAL_FDCAN_STATE_READY = 1U,
    HAL_FDCAN_STATE_BUSY = 2U,
  } HAL_FDCAN_StateTypeDef;

  typedef struct
  {
    uint32_t IdType;
    uint32_t FilterIndex;
    uint32_t FilterType;
    uint32_t FilterConfig;
    uint32_t FilterID1;
    uint32_t FilterID2;
  } FDCAN_FilterTypeDef;

  typedef struct
  {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
  } FDCAN_TxHeaderTypeDef;

  typedef struct
  {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t DataLength;
  } FDCAN_RxHeaderTypeDef;

  typedef struct
  {
    FDCAN_GlobalTypeDef *Instance;
    volatile HAL_FDCAN_StateTypeDef State;
  } FDCAN_HandleTypeDef;

  HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *hfdcan,
                                           const FDCAN_FilterTypeDef *sFilterConfig);
  HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *hfdcan,
                                                 uint32_t NonMatchingStd, uint32_t NonMatchingExt,
                                                 uint32_t RejectRemoteStd,
                                                 uint32_t RejectRemoteExt);
  HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *hfdcan);
  HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *hfdcan);
  HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *hfdcan, uint32_t ActiveITs,
                                                   uint32_t BufferIndexes);
  HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                  const FDCAN_TxHeaderTypeDef *pTxHeader,
                                                  const uint8_t *pTxData);
  uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo);
  HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo,
                                           FDCAN_RxHeaderTypeDef *pRxHeader, uint8_t *pRxData);
  void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
  void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs);

  /* ======================== SPI ======================== */

  typedef enum
  {
    HAL_SPI_STATE_RESET = 0U,
    HAL_SPI_STATE_READY = 1U,
    HAL_SPI_STATE_BUSY_TX_RX = 2U,
  } HAL_SPI_StateTypeDef;

  typedef struct
  {
    uint32_t Instance;
    volatile HAL_SPI_StateTypeDef State;
  } SPI_HandleTypeDef;

  HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData,
                                            uint8_t *pRxData, uint16_t Size, uint32_t Timeout);
  HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *hspi, uint8_t *pTxData,
                                                uint8_t *pRxData, uint16_t Size);
  HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi);
  void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);
  void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);

  /* ======================== TIM (PWM) ======================== */

  typedef struct
  {
    volatile uint32_t ARR;
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
    volatile uint32_t CCER;
  } TIM_TypeDef;

  extern TIM_TypeDef g_host_tim3;
#define TIM3 (&g_host_tim3)
#define TIM_CCER_CC4E (1U << 12U)

#define TIM_CHANNEL_1 0x00U
#define TIM_CHANNEL_2 0x04U
#define TIM_CHANNEL_3 0x08U
#define TIM_CHANNEL_4 0x0CU

  typedef struct
  {
    TIM_TypeDef *Instance;
  } TIM_HandleTypeDef;

  static inline uint32_t __HAL_TIM_GET_AUTORELOAD(const TIM_HandleTypeDef *htim)
  {
    return (htim != NULL && htim->Instance != NULL) ? htim->Instance->ARR : 0U;
  }

  static inline void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t ccr)
  {
    if (htim == NULL || htim->Instance == NULL)
    {
      return;
    }
    switch (channel)
    {
    case TIM_CHANNEL_1:
      htim->Instance->CCR1 = ccr;
      break;
    case TIM_CHANNEL_2:
      htim->Instance->CCR2 = ccr;
      break;
    case TIM_CHANNEL_3:
      htim->Instance->CCR3 = ccr;
      break;
    case TIM_CHANNEL_4:
      htim->Instance->CCR4 = ccr;
      break;
    default:
      break;
    }
  }

  HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
  HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel);

  /* ======================== IWDG ======================== */

  typedef struct
  {
    uint32_t dummy;
  } IWDG_TypeDef;

  extern IWDG_TypeDef g_host_iwdg1;
#define IWDG1 (&g_host_iwdg1)

#define IWDG_PRESCALER_32 32U
#define IWDG_PRESCALER_64 64U
#define IWDG_PRESCALER_128 128U
#define IWDG_WINDOW_DISABLE 0x0FFFU

  typedef struct
  {
    uint32_t Prescaler;
    uint32_t Reload;
    uint32_t Window;
  } IWDG_InitTypeDef;

  typedef struct
  {
    IWDG_TypeDef *Instance;
    IWDG_InitTypeDef Init;
  } IWDG_HandleTypeDef;

  HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef *hiwdg);
  HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *hiwdg);

  /* ======================== HAL Core & GPIO ======================== */

  uint32_t HAL_GetTick(void);
  void HAL_Delay(uint32_t delay_ms);
  void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
  GPIO_PinState HAL_GPIO_ReadPin(const GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);

  /* ======================== CMSIS Barrier & BASEPRI Stubs ======================== */

  uint32_t __get_BASEPRI(void);
  void __set_BASEPRI(uint32_t basepri);
  void __disable_irq(void);
  void __enable_irq(void);

  static inline void __DMB(void)
  {
    __asm volatile("" ::: "memory");
  }

  static inline void __DSB(void)
  {
    __asm volatile("" ::: "memory");
  }

  static inline void __ISB(void)
  {
    __asm volatile("" ::: "memory");
  }

  /* ======================== Host Test Harness API ======================== */

  typedef struct
  {
    uint32_t std_id;
    uint8_t dlc;
    uint8_t data[8];
  } HostCanFrame;

  typedef void (*HostSpiMockFn)(const uint8_t *tx, uint8_t *rx, uint16_t len, void *ctx);

  void HostResetEnv(void);
  void HostSetTick(uint32_t tick_ms);
  void HostAdvanceTick(uint32_t delta_ms);
  void HostSetCycles(uint32_t cycles);
  void HostAdvanceCycles(uint32_t delta_cycles);
  uint32_t HostGetBasepri(void);
  uint32_t HostGetBasepriLockCount(void);

  void HostUartSetTxBusy(UART_HandleTypeDef *huart, bool busy);
  void HostUartGetLastTx(const uint8_t **data, uint16_t *len);
  uint32_t HostUartGetTxCount(void);
  void HostUartInjectRxBytes(UART_HandleTypeDef *huart, const uint8_t *bytes, uint16_t len,
                             HAL_UART_RxEventTypeTypeDef event_type);
  void HostUartInjectRawRxEvent(UART_HandleTypeDef *huart, uint16_t rx_pos,
                                HAL_UART_RxEventTypeTypeDef event_type);
  void HostUartInjectError(UART_HandleTypeDef *huart, uint32_t error_code);

  void HostFdcanSetTxBusy(FDCAN_HandleTypeDef *hfdcan, bool busy);
  bool HostFdcanPushRx(FDCAN_HandleTypeDef *hfdcan, uint32_t std_id, const uint8_t *data,
                       uint8_t dlc);
  void HostFdcanFireRxIrq(FDCAN_HandleTypeDef *hfdcan, uint32_t its);
  void HostFdcanTriggerBusOff(FDCAN_HandleTypeDef *hfdcan);
  uint32_t HostFdcanGetTxCount(void);
  bool HostFdcanPopTx(HostCanFrame *out);
  void HostFdcanClearTx(void);

  void HostSpiSetMock(HostSpiMockFn fn, void *ctx);
  void HostSpiSetAsyncMode(bool hold_until_complete);
  void HostSpiCompleteAsync(SPI_HandleTypeDef *hspi);
  void HostSpiTriggerError(SPI_HandleTypeDef *hspi);

  uint32_t HostIwdgGetFeedCount(void);
  uint32_t HostIwdgGetLastPrescaler(void);
  uint32_t HostIwdgGetLastReload(void);

#ifdef __cplusplus
}
#endif

#endif // STM32H7XX_HAL_H
