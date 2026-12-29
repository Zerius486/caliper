#include "board_config.h"

#include "FreeRTOS.h"
#include "bsp_board.h"
#include "bsp_critical.h"
#include "bsp_time.h"
#include "task.h"

_Static_assert((uint32_t)kBspCriticalBasepri == (uint32_t)configMAX_SYSCALL_INTERRUPT_PRIORITY,
               "kBspCriticalBasepri must match FreeRTOS configMAX_SYSCALL_INTERRUPT_PRIORITY");

void BoardRtosInit(void);

static StackType_t s_idle_stack[configMINIMAL_STACK_SIZE]
    __attribute__((section(".dtcmram"), aligned(8)));
static StaticTask_t s_idle_tcb __attribute__((section(".dtcmram"), aligned(8)));

static void BoardHaltSafe(BspFaultType fault_type, const char *task_name)
{
  __disable_irq();
  BspBoardEmergencySafeOff();
  BspBlackboxRecordFault(fault_type, task_name);
  for (;;)
  {
  }
}

void BoardAssertFailed(const char *file, uint32_t line)
{
  (void)file;
  (void)line;
  BoardHaltSafe(kBspFaultAssert, NULL);
}

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb_buffer, StackType_t **stack_buffer,
                                   uint32_t *stack_size)
{
  *tcb_buffer = &s_idle_tcb;
  *stack_buffer = s_idle_stack;
  *stack_size = (uint32_t)configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
  (void)task;
  BoardHaltSafe(kBspFaultStackOverflow, task_name);
}

void vApplicationMallocFailedHook(void)
{
  BoardHaltSafe(kBspFaultMallocFailed, NULL);
}

void HardFault_Handler(void)
{
  BoardHaltSafe(kBspFaultHardFault, NULL);
}

void MemManage_Handler(void)
{
  BoardHaltSafe(kBspFaultMemManage, NULL);
}

void BusFault_Handler(void)
{
  BoardHaltSafe(kBspFaultBusFault, NULL);
}

void UsageFault_Handler(void)
{
  BoardHaltSafe(kBspFaultUsageFault, NULL);
}

void Error_Handler(void)
{
  BoardHaltSafe(kBspFaultHalError, NULL);
}

int main(void)
{
  board_init();
  BspBoardInit();
  BspTimeInit();

  BoardRtosInit();
  vTaskStartScheduler();

  BoardHaltSafe(kBspFaultSchedulerExit, NULL);
  return 0;
}
