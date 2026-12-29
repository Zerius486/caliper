#include "bsp_board.h"

#include <stddef.h>
#include <string.h>

#include "board_config.h"
#include "bsp_time.h"
#include "stm32h7xx_hal.h"

enum
{
  kBspBlackboxMagic = 0x434C5042U, // "CLPB"
};

static uint32_t s_boot_reset_flags = 0U;

static BspBlackboxRecord s_blackbox_record __attribute__((section(".bkpsram_log"), aligned(8)));

void BspBoardInit(void)
{
  // 捕获并清除 RCC 复位标志，避免下次热复位误读历史标志
  s_boot_reset_flags = RCC->RSR;
  RCC->RSR |= RCC_RSR_RMVF;

  // 使能 Backup Domain 与 4 KB BKPSRAM（热复位 / IWDG 复位后保持故障黑匣子）
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_BKPRAM_CLK_ENABLE();
  (void)HAL_PWREx_EnableBkUpReg();

  // 使能独立的 MemManage / BusFault / UsageFault 异常，便于精准定位 NULL 解引用与非法访存
  SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
}

void BspBoardSetPowerOut1(bool enable)
{
  HAL_GPIO_WritePin(POWER_OUT1_EN_GPIO_Port, POWER_OUT1_EN_Pin,
                    enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void BspBoardSetPowerOut2(bool enable)
{
  HAL_GPIO_WritePin(POWER_OUT2_EN_GPIO_Port, POWER_OUT2_EN_Pin,
                    enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void BspBoardSetPower5V(bool enable)
{
  HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool BspBoardReadUserKey(void)
{
  // DM-MC02 原理图 SW1 经 R61 上拉至 3V3，按下接地为低电平
  return HAL_GPIO_ReadPin(USER_KEY_GPIO_Port, USER_KEY_Pin) == GPIO_PIN_RESET;
}

void BspBoardEmergencySafeOff(void)
{
  // DM-MC02 原理图：PB01 (TIM3_CH4) 驱动 Q9 (CJ2310) 直接将 8 颗加热电阻接至 24V VCC_IN
  // 任意 Fault / Assert / 栈溢出时必须硬件级立即关断，防止 24V 持续加热烧毁 IMU
  if ((RCC->APB1LENR & RCC_APB1LENR_TIM3EN) != 0U)
  {
    TIM3->CCR4 = 0U;
    TIM3->CCER &= ~TIM_CCER_CC4E;
  }

  if ((RCC->AHB4ENR & RCC_AHB4ENR_GPIOBEN) != 0U)
  {
    GPIOB->BSRR = GPIO_BSRR_BR1;
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODE1_Msk) | GPIO_MODER_MODE1_0;
  }
}

uint32_t BspBoardGetBootResetFlags(void)
{
  return s_boot_reset_flags;
}

void BspBlackboxRecordFault(BspFaultType fault_type, const char *task_name)
{
  // 确保 BKPSRAM 时钟在极早期故障时也已使能
  PWR->CR1 |= PWR_CR1_DBP;
  RCC->AHB4ENR |= RCC_AHB4ENR_BKPRAMEN;
  __DSB();

  s_blackbox_record.magic = kBspBlackboxMagic;
  s_blackbox_record.fault_type = (uint32_t)fault_type;
  s_blackbox_record.reset_flags = s_boot_reset_flags;
  s_blackbox_record.cfsr = SCB->CFSR;
  s_blackbox_record.hfsr = SCB->HFSR;
  s_blackbox_record.bfar = SCB->BFAR;
  s_blackbox_record.mmfar = SCB->MMFAR;
  s_blackbox_record.tick_ms = BspGetTickMs();

  memset(s_blackbox_record.task_name, 0, sizeof(s_blackbox_record.task_name));
  if (task_name != NULL)
  {
    size_t max_len = sizeof(s_blackbox_record.task_name) - 1U;
    for (size_t i = 0U; i < max_len && task_name[i] != '\0'; ++i)
    {
      s_blackbox_record.task_name[i] = task_name[i];
    }
  }
  __DSB();
}

bool BspBlackboxRead(BspBlackboxRecord *out)
{
  if (out == NULL || s_blackbox_record.magic != kBspBlackboxMagic)
  {
    return false;
  }
  *out = s_blackbox_record;
  return true;
}

void BspBlackboxClear(void)
{
  s_blackbox_record.magic = 0U;
  __DSB();
}
