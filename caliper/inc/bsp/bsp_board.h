/**
 * @file bsp_board.h
 * @brief DM-MC02 板级电源开关、安全急断（24V 加热器）与 BKPSRAM 崩溃黑匣子
 */

#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kBspFaultNone = 0U,
    kBspFaultHardFault = 1U,
    kBspFaultMemManage = 2U,
    kBspFaultBusFault = 3U,
    kBspFaultUsageFault = 4U,
    kBspFaultStackOverflow = 5U,
    kBspFaultMallocFailed = 6U,
    kBspFaultAssert = 7U,
    kBspFaultHalError = 8U,
    kBspFaultSchedulerExit = 9U,
  } BspFaultType;

  /**
 * @brief 存放在 BKPSRAM (.bkpsram_log) 的故障黑匣子记录，热复位/IWDG 复位后不丢失
 */
  typedef struct
  {
    uint32_t magic;
    uint32_t fault_type;
    uint32_t reset_flags;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t bfar;
    uint32_t mmfar;
    uint32_t tick_ms;
    char task_name[16];
  } BspBlackboxRecord;

  /**
 * @brief 初始化板级诊断：捕获 RCC->RSR 复位原因、启用 BKPSRAM 与独立 Fault 异常
 */
  void BspBoardInit(void);

  /**
 * @brief 控制 DM-MC02 OUT1 可控 24V 输出（PC14，对应 CAN1 XT30 5A）
 */
  void BspBoardSetPowerOut1(bool enable);

  /**
 * @brief 控制 DM-MC02 OUT2 可控 24V 输出（PC13，对应 CAN2 XT30 5A）
 */
  void BspBoardSetPowerOut2(bool enable);

  /**
 * @brief 控制 DM-MC02 对外 5V 输出（PC15，对应 UART7/USART10/CAN3/舵机/扩展口 2A）
 */
  void BspBoardSetPower5V(bool enable);

  /**
 * @brief 读取板载用户按键（PA15，低有效；按下返回 true）
 */
  bool BspBoardReadUserKey(void);

  /**
 * @brief 故障紧急安全关断：立即切断 TIM3 CH4 / PB01（24V BMI088 加热 MOS）
 */
  void BspBoardEmergencySafeOff(void);

  /**
 * @brief 获取本次启动时缓存的 RCC->RSR 复位标志
 */
  uint32_t BspBoardGetBootResetFlags(void);

  /**
 * @brief 向 BKPSRAM 黑匣子写入本次异常上下文
 */
  void BspBlackboxRecordFault(BspFaultType fault_type, const char *task_name);

  /**
 * @brief 读取上次复位遗留的 BKPSRAM 黑匣子记录（无有效记录返回 false）
 */
  bool BspBlackboxRead(BspBlackboxRecord *out);

  /**
 * @brief 清除 BKPSRAM 黑匣子有效标记
 */
  void BspBlackboxClear(void);

#ifdef __cplusplus
}
#endif

#endif // BSP_BOARD_H
