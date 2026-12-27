#include "board_config.h"
#include "cmsis_os2.h"

void BoardRtosInit(void);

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
