/**
 * @file bringup_common.h
 * @brief 单轴 Bring-up Demo 公共底座（最小 DMA/CAN/UART 硬件初始化、原生静态任务与 IWDG 守护）
 */

#ifndef BRINGUP_COMMON_H
#define BRINGUP_COMMON_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"
#include "dev_dm_motor.h"

#ifdef __cplusplus
extern "C"
{
#endif

#ifndef BRINGUP_CAN_ID
#define BRINGUP_CAN_ID kBspFdcan3
#endif
#ifndef BRINGUP_CAN_HANDLE
#define BRINGUP_CAN_HANDLE hfdcan3
#endif
#ifndef BRINGUP_UART_ID
#define BRINGUP_UART_ID kBspUart7
#endif
#ifndef BRINGUP_UART_HANDLE
#define BRINGUP_UART_HANDLE huart7
#endif
#ifndef BRINGUP_BOARD_CAN_INIT
#define BRINGUP_BOARD_CAN_INIT board_init_fdcan3
#endif
#ifndef BRINGUP_BOARD_UART_INIT
#define BRINGUP_BOARD_UART_INIT board_init_uart7
#endif
#ifndef BRINGUP_BAUDRATE
#define BRINGUP_BAUDRATE kSeriaDefaultBaudrate
#endif
#ifndef BRINGUP_MOTOR_TYPE
#define BRINGUP_MOTOR_TYPE kDmMotorTypeJ4310
#endif
#ifndef BRINGUP_MOTOR_TX_ID
#define BRINGUP_MOTOR_TX_ID 0x02U
#endif
#ifndef BRINGUP_MOTOR_RX_ID
#define BRINGUP_MOTOR_RX_ID 0x12U
#endif
#ifndef BRINGUP_IWDG_TIMEOUT_MS
#define BRINGUP_IWDG_TIMEOUT_MS 500U
#endif

  typedef struct
  {
    const char *task_name;
    uint32_t period_ms;
    int8_t motor_direction;
  } BringupAppSpec;

  typedef struct
  {
    BspFdcanBus *can_bus;
    BspUartPort *uart_port;
    DmMotor motor;
    SeriaLink link;
  } BringupContext;

  // 由具体 Demo 实现的三个回调接口
  const BringupAppSpec *BringupGetSpec(void);
  void BringupOnInit(BringupContext *ctx);
  void BringupOnStep(BringupContext *ctx, uint32_t now_ms);

  static inline float BringupSanitizeFloat(float v)
  {
    return isfinite(v) ? v : 0.0f;
  }

  static inline bool BringupInRange(float v, float lo, float hi)
  {
    return isfinite(v) && (v >= lo) && (v <= hi);
  }

#ifdef __cplusplus
}
#endif

#endif // BRINGUP_COMMON_H
