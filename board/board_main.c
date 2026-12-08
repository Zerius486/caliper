#include "board_config.h"
#include "cmsis_os2.h"

void BoardRtosInit(void);

static void MPU_Config(void)
{
  MPU_Region_InitTypeDef mpu_init = {0};

  HAL_MPU_Disable();

  /* RAM_D2 (0x30000000, 32KB) 设为 Normal Non-Cacheable，保障 DMA 与 D-Cache 一致性 */
  mpu_init.Enable = MPU_REGION_ENABLE;
  mpu_init.Number = MPU_REGION_NUMBER0;
  mpu_init.BaseAddress = 0x30000000U;
  mpu_init.Size = MPU_REGION_SIZE_32KB;
  mpu_init.SubRegionDisable = 0x00U;
  mpu_init.TypeExtField = MPU_TEX_LEVEL1;
  mpu_init.AccessPermission = MPU_REGION_FULL_ACCESS;
  mpu_init.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  mpu_init.IsShareable = MPU_ACCESS_SHAREABLE;
  mpu_init.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  mpu_init.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&mpu_init);

  /* 禁止外部 FMC / OCTOSPI 地址空间推测访问，防止 Cortex-M7 AXI 总线死锁 */
  mpu_init.Enable = MPU_REGION_ENABLE;
  mpu_init.Number = MPU_REGION_NUMBER1;
  mpu_init.BaseAddress = 0x60000000U;
  mpu_init.Size = MPU_REGION_SIZE_512MB;
  mpu_init.SubRegionDisable = 0x00U;
  mpu_init.TypeExtField = MPU_TEX_LEVEL0;
  mpu_init.AccessPermission = MPU_REGION_NO_ACCESS;
  mpu_init.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  mpu_init.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  mpu_init.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  mpu_init.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&mpu_init);

  mpu_init.Number = MPU_REGION_NUMBER2;
  mpu_init.BaseAddress = 0x80000000U;
  HAL_MPU_ConfigRegion(&mpu_init);

  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void board_pre_init(void)
{
  MPU_Config();
}

int main(void)
{
  board_init();

  osKernelInitialize();
  BoardRtosInit();
  osKernelStart();

  while (1)
  {
  }
}
