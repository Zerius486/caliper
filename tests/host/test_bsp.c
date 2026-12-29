#include "alg_ringbuf.h"
#include "board_config.h"
#include "bsp_board.h"
#include "bsp_critical.h"
#include "bsp_fdcan.h"
#include "bsp_iwdg.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

typedef struct
{
  uint8_t buf[1024];
  uint32_t total_len;
  uint32_t cb_count;
} UartCapture;

static void TestUartCaptureCb(const uint8_t *data, uint16_t len, void *ctx)
{
  UartCapture *cap = (UartCapture *)ctx;
  if (cap->total_len + len <= sizeof(cap->buf))
  {
    memcpy(&cap->buf[cap->total_len], data, len);
  }
  cap->total_len += len;
  cap->cb_count++;
}

typedef struct
{
  uint32_t last_id;
  uint8_t last_dlc;
  uint8_t last_data[8];
  uint32_t count;
} CanCapture;

static void TestCanCaptureCb(uint32_t std_id, const uint8_t *data, uint8_t dlc, void *ctx)
{
  CanCapture *cap = (CanCapture *)ctx;
  cap->last_id = std_id;
  cap->last_dlc = dlc;
  memcpy(cap->last_data, data, 8U);
  cap->count++;
}

static void TestRingBuf(void)
{
  uint8_t storage[16];
  AlgRingBuf rb;
  TEST_CHECK(!AlgRingBufInit(&rb, storage, 15U)); // 非 2 的幂次拒绝
  TEST_CHECK(AlgRingBufInit(&rb, storage, 16U));
  TEST_CHECK(AlgRingBufReadable(&rb) == 0U);
  TEST_CHECK(AlgRingBufWritable(&rb) == 16U);

  const uint8_t p1[10] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
  TEST_CHECK(AlgRingBufWrite(&rb, p1, 10U) == 10U);
  uint8_t out[16] = {0};
  TEST_CHECK(AlgRingBufRead(&rb, out, 6U) == 6U);
  TEST_CHECK(memcmp(out, p1, 6U) == 0);

  // 跨环回绕写入 12 B
  const uint8_t p2[12] = {10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21};
  TEST_CHECK(AlgRingBufWrite(&rb, p2, 12U) == 12U);
  TEST_CHECK(AlgRingBufReadable(&rb) == 16U);
  TEST_CHECK(AlgRingBufWrite(&rb, p1, 2U) == 0U);
  TEST_CHECK(rb.drop_bytes == 2U);

  uint8_t peek_buf[8] = {0};
  TEST_CHECK(AlgRingBufPeek(&rb, 2U, peek_buf, 8U));
  TEST_CHECK(peek_buf[0] == 8U && peek_buf[1] == 9U && peek_buf[2] == 10U && peek_buf[7] == 15U);

  AlgRingBufSkip(&rb, 4U);
  TEST_CHECK(AlgRingBufRead(&rb, out, 12U) == 12U);
  TEST_CHECK(memcmp(out, p2, 12U) == 0);
  TEST_CHECK(AlgRingBufReadable(&rb) == 0U);
}

static void TestBspUart(void)
{
  HostResetEnv();

  UartCapture cap = {0};
  BspUartPort *u7 = BspUartInit(kBspUart7, &huart7, TestUartCaptureCb, &cap);
  TEST_CHECK(u7 != NULL);
  TEST_CHECK(!BspUartIsRs485(u7));
  TEST_CHECK(BspUartGetPort(kBspUart7) == u7);

  // RS485 检测（USART2 配置了 CR3.DEM）
  BspUartPort *u2 = BspUartInit(kBspUart2, &huart2, NULL, NULL);
  TEST_CHECK(u2 != NULL);
  TEST_CHECK(BspUartIsRs485(u2));
  TEST_CHECK(!BspUartSetBaudrate(u2, 115200U)); // 拒绝改写 RS485 波特率

  // 验证 Circular DMA + IDLE 512 B 重放缺陷修复：
  // 注入刚好 512 B（触发 TC 后紧随 IDLE 上报 rx_pos == 512）只能收到 512 B，绝不重放为 1024 B
  uint8_t chunk[512];
  for (uint16_t i = 0U; i < 512U; ++i)
  {
    chunk[i] = (uint8_t)(i & 0xFFU);
  }
  HostUartInjectRxBytes(&huart7, chunk, 512U, HAL_UART_RXEVENT_IDLE);
  TEST_CHECK(cap.total_len == 512U);
  TEST_CHECK(memcmp(cap.buf, chunk, 512U) == 0);

  // 额外单独注入伪 IDLE(512) 事件仍应被忽略
  HostUartInjectRawRxEvent(&huart7, 512U, HAL_UART_RXEVENT_IDLE);
  TEST_CHECK(cap.total_len == 512U);

  // DMA 错误标记非阻塞恢复（包括 TX DME 恢复）
  HostUartSetTxBusy(&huart7, true);
  uint8_t tx_sample[4] = {1, 2, 3, 4};
  TEST_CHECK(!BspUartTransmitTry(u7, tx_sample, 4U));
  HostUartInjectError(&huart7, HAL_UART_ERROR_ORE | HAL_UART_ERROR_DMA);
  TEST_CHECK(!BspUartTransmitReady(u7));
  BspUartServiceAll();
  TEST_CHECK(BspUartTransmitReady(u7));
  TEST_CHECK(BspUartTransmitTry(u7, tx_sample, 4U));

  BspUartStats stats = {0};
  TEST_CHECK(BspUartGetStats(u7, &stats));
  TEST_CHECK(stats.rx_bytes == 512U);
  TEST_CHECK(stats.tx_frames == 1U);
  TEST_CHECK(stats.tx_dropped == 1U);
  TEST_CHECK(stats.err_ore_count == 1U);
  TEST_CHECK(stats.err_dma_count == 1U);
  TEST_CHECK(HostGetBasepri() == 0U);
}

static void TestBspFdcan(void)
{
  HostResetEnv();

  BspFdcanBus *bus = BspFdcanInit(kBspFdcan1, &hfdcan1);
  TEST_CHECK(bus != NULL);
  TEST_CHECK(BspFdcanGetBus(kBspFdcan1) == bus);

  CanCapture cap_exact = {0};
  CanCapture cap_mask = {0};
  TEST_CHECK(BspFdcanRegisterRx(bus, 0x201U, 0x7FFU, TestCanCaptureCb, &cap_exact));
  TEST_CHECK(BspFdcanRegisterRx(bus, 0x200U, 0x7F0U, TestCanCaptureCb, &cap_mask));

  uint8_t rx_frame[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  TEST_CHECK(HostFdcanPushRx(&hfdcan1, 0x201U, rx_frame, 8U));
  TEST_CHECK(HostFdcanPushRx(&hfdcan1, 0x202U, rx_frame, 4U));
  HostFdcanFireRxIrq(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);

  TEST_CHECK(cap_exact.count == 1U && cap_exact.last_id == 0x201U && cap_exact.last_dlc == 8U);
  TEST_CHECK(cap_mask.count == 2U && cap_mask.last_id == 0x202U && cap_mask.last_dlc == 4U);
  TEST_CHECK(cap_mask.last_data[4] == 0U); // 短帧高位清零

  // 验证 Bus-Off 立即清 TXBCR、拒发帧与 100 ms 退避恢复
  HostSetTick(100U);
  HostFdcanTriggerBusOff(&hfdcan1);
  TEST_CHECK(hfdcan1.Instance->TXBCR == 0xFFFFFFFFU);
  TEST_CHECK(!BspFdcanTransmit(bus, 0x200U, rx_frame, 8U));

  BspFdcanServiceRecovery(bus, 150U); // 仅过 50 ms 不得恢复
  TEST_CHECK(!BspFdcanTransmit(bus, 0x200U, rx_frame, 8U));

  BspFdcanServiceRecovery(bus, 200U); // 满 100 ms 退出 INIT 并清 TXBCR
  TEST_CHECK((hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT) == 0U);
  TEST_CHECK(BspFdcanTransmit(bus, 0x200U, rx_frame, 8U));

  BspFdcanStats stats = {0};
  TEST_CHECK(BspFdcanGetStats(bus, &stats));
  TEST_CHECK(stats.bus_off_count == 1U && !stats.bus_off_active);
  TEST_CHECK(stats.tx_ok_count == 1U && stats.tx_dropped_count == 2U);
  TEST_CHECK(BspFdcanUnregisterRx(bus, TestCanCaptureCb, &cap_exact));
  TEST_CHECK(HostGetBasepri() == 0U);
}

static bool s_spi_done_ok = false;
static uint32_t s_spi_done_count = 0U;

static void TestSpiDone(bool ok, void *ctx)
{
  (void)ctx;
  s_spi_done_ok = ok;
  s_spi_done_count++;
}

static void TestSpiEchoMock(const uint8_t *tx, uint8_t *rx, uint16_t len, void *ctx)
{
  (void)ctx;
  for (uint16_t i = 0U; i < len; ++i)
  {
    rx[i] = (uint8_t)(tx[i] ^ 0x5AU);
  }
}

static void TestBspSpiPwmIwdgBoard(void)
{
  HostResetEnv();

  // SPI blocking + async DMA + error recovery
  TEST_CHECK(BspSpiInit(&hspi2));
  HostSpiSetMock(TestSpiEchoMock, NULL);
  BspGpioPin cs = {.port = GPIOC, .pin = GPIO_PIN_0};
  uint8_t tx[4] = {0x01, 0x02, 0x03, 0x04};
  uint8_t rx[4] = {0};
  TEST_CHECK(BspSpiTransferBlocking(&hspi2, cs, tx, rx, 4U, 5U));
  TEST_CHECK(rx[0] == 0x5BU && rx[3] == 0x5EU);
  TEST_CHECK((GPIOC->ODR & GPIO_PIN_0) != 0U); // CS 拉高释放

  HostSpiSetAsyncMode(true);
  s_spi_done_count = 0U;
  memset(rx, 0, sizeof(rx));
  TEST_CHECK(BspSpiTransferAsync(&hspi2, cs, tx, rx, 4U, TestSpiDone, NULL));
  TEST_CHECK(BspSpiIsBusy(&hspi2));
  TEST_CHECK((GPIOC->ODR & GPIO_PIN_0) == 0U); // 传输中 CS 为低
  HostSpiCompleteAsync(&hspi2);
  TEST_CHECK(!BspSpiIsBusy(&hspi2));
  TEST_CHECK(s_spi_done_count == 1U && s_spi_done_ok);
  TEST_CHECK(rx[1] == 0x58U && (GPIOC->ODR & GPIO_PIN_0) != 0U);

  // SPI error releases CS immediately and defers HAL_SPI_Abort to task recovery
  TEST_CHECK(BspSpiTransferAsync(&hspi2, cs, tx, rx, 4U, TestSpiDone, NULL));
  HostSpiTriggerError(&hspi2);
  TEST_CHECK(s_spi_done_count == 2U && !s_spi_done_ok);
  TEST_CHECK((GPIOC->ODR & GPIO_PIN_0) != 0U);
  TEST_CHECK(!BspSpiTransferAsync(&hspi2, cs, tx, rx, 4U, TestSpiDone, NULL)); // recovery pending
  BspSpiServiceRecovery(&hspi2);
  TEST_CHECK(BspSpiTransferAsync(&hspi2, cs, tx, rx, 4U, TestSpiDone, NULL));
  HostSpiCompleteAsync(&hspi2);

  // PWM ARR+1 100% & NaN safe-zero
  BspPwmChannel pwm = {.htim = &htim3, .channel = TIM_CHANNEL_4};
  TEST_CHECK(BspPwmStart(&pwm));
  TEST_CHECK(BspPwmSetDuty(&pwm, 1.0f));
  TEST_CHECK(TIM3->CCR4 == TIM3->ARR + 1U);
  TEST_CHECK(!BspPwmSetDuty(&pwm, NAN));
  TEST_CHECK(TIM3->CCR4 == 0U);
  TEST_CHECK(BspPwmSetDuty(&pwm, 0.5f));
  TEST_CHECK(TIM3->CCR4 == 5000U);

  // Board 24V heater safe-off + BKPSRAM blackbox + IWDG prescaler
  RCC->APB1LENR |= RCC_APB1LENR_TIM3EN;
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
  RCC->RSR = RCC_RSR_IWDG1RSTF;
  BspBoardInit();
  TEST_CHECK(BspIwdgWasReset());
  BspBoardEmergencySafeOff();
  TEST_CHECK(TIM3->CCR4 == 0U && (TIM3->CCER & TIM_CCER_CC4E) == 0U);
  TEST_CHECK((GPIOB->BSRR & GPIO_BSRR_BR1) != 0U);

  HostSetTick(777U);
  BspBlackboxClear();
  BspBlackboxRecord rec = {0};
  TEST_CHECK(!BspBlackboxRead(&rec));
  BspBlackboxRecordFault(kBspFaultStackOverflow, "Gimbal");
  TEST_CHECK(BspBlackboxRead(&rec));
  TEST_CHECK(rec.fault_type == (uint32_t)kBspFaultStackOverflow && rec.tick_ms == 777U);
  TEST_CHECK(strcmp(rec.task_name, "Gimbal") == 0);

  TEST_CHECK(!BspIwdgInit(0U));
  TEST_CHECK(!BspIwdgInit(20000U));
  TEST_CHECK(BspIwdgInit(500U));
  TEST_CHECK(HostIwdgGetLastPrescaler() == IWDG_PRESCALER_32);
  TEST_CHECK(BspIwdgInit(10000U));
  TEST_CHECK(HostIwdgGetLastPrescaler() == IWDG_PRESCALER_128);
  BspIwdgFeed();
  TEST_CHECK(HostIwdgGetFeedCount() == 1U);

  // DWT timing & profile
  BspTimeInit();
  BspProfile prof;
  BspProfileReset(&prof);
  HostSetCycles(1000U);
  BspProfileBegin(&prof);
  HostAdvanceCycles(480U); // 1.0 us at 480 MHz
  uint32_t cyc = BspProfileEnd(&prof);
  TEST_CHECK(cyc == 480U);
  TEST_CHECK_NEAR(BspCyclesToUs(cyc), 1.0f, 1e-4);
  TEST_CHECK(HostGetBasepri() == 0U);
}

int main(void)
{
  TestRingBuf();
  TestBspUart();
  TestBspFdcan();
  TestBspSpiPwmIwdgBoard();
  printf("test_bsp passed.\n");
  return 0;
}
