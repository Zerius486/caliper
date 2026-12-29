#include "bringup_common.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bsp_iwdg.h"
#include "bsp_time.h"
#include "dev_peripheral.h"

enum
{
  kBringupStackWords = 1024U,
  kBringupTaskPriority = tskIDLE_PRIORITY + 4U,
};

static StackType_t s_bringup_stack[kBringupStackWords]
    __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_bringup_tcb __attribute__((section(".dtcmram"), aligned(8)));
static BringupContext s_bringup_ctx __attribute__((section(".dtcmram"), aligned(8)));

static void BringupTaskEntry(void *argument)
{
  (void)argument;
  const BringupAppSpec *spec = BringupGetSpec();
  uint32_t period_ms = (spec != NULL && spec->period_ms > 0U) ? spec->period_ms : 1U;
  int8_t dir = (spec != NULL && spec->motor_direction == -1) ? -1 : 1;

  PeripheralManagerInit();

  s_bringup_ctx.can_bus = BspFdcanInit(BRINGUP_CAN_ID, &BRINGUP_CAN_HANDLE);
  s_bringup_ctx.uart_port = BspUartInit(BRINGUP_UART_ID, &BRINGUP_UART_HANDLE, NULL, NULL);
  (void)SeriaLinkInit(&s_bringup_ctx.link, s_bringup_ctx.uart_port, BRINGUP_BAUDRATE);

  DmMotorConfig mcfg = {
      .name = (spec != NULL && spec->task_name != NULL) ? spec->task_name : "bringup_dm",
      .bus = s_bringup_ctx.can_bus,
      .type = BRINGUP_MOTOR_TYPE,
      .mode = kDmMotorModeMit,
      .tx_id = BRINGUP_MOTOR_TX_ID,
      .master_id = BRINGUP_MOTOR_RX_ID,
      .direction = dir,
      .timeout_ms = kPeripheralDefaultTimeoutMotorMs,
      .limits = NULL,
  };
  (void)DmMotorInit(&s_bringup_ctx.motor, &mcfg);
  (void)PeripheralManagerRegister(&s_bringup_ctx.motor.guard, false);

  BringupOnInit(&s_bringup_ctx);
  (void)BspIwdgInit(BRINGUP_IWDG_TIMEOUT_MS);

  TickType_t last_wake = xTaskGetTickCount();
  TickType_t period_ticks = pdMS_TO_TICKS(period_ms);
  if (period_ticks == 0U)
  {
    period_ticks = 1U;
  }

  for (;;)
  {
    uint32_t now_ms = BspGetTickMs();
    BspFdcanServiceAll(now_ms);
    BspUartServiceAll();
    PeripheralManagerUpdateAll(now_ms);

    BringupOnStep(&s_bringup_ctx, now_ms);

    BspIwdgFeed();
    (void)xTaskDelayUntil(&last_wake, period_ticks);
  }
}

void board_init(void)
{
  board_core_init();
  board_gpio_init();
  board_dma_init();
  BRINGUP_BOARD_CAN_INIT();
  BRINGUP_BOARD_UART_INIT();
}

void BoardRtosInit(void)
{
  const BringupAppSpec *spec = BringupGetSpec();
  const char *name = (spec != NULL && spec->task_name != NULL) ? spec->task_name : "Bringup";
  TaskHandle_t handle = xTaskCreateStatic(BringupTaskEntry, name, kBringupStackWords, NULL,
                                          kBringupTaskPriority, s_bringup_stack, &s_bringup_tcb);
  configASSERT(handle != NULL);
}
