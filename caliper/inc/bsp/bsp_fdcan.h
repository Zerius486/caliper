/**
 * @file bsp_fdcan.h
 * @brief FDCAN 总线抽象、标准帧 RX ID 分发表与限频 Bus-Off 自愈
 */

#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kBspFdcanMaxRxSlots = 16U,
  };

  typedef enum
  {
    kBspFdcan1 = 0U,
    kBspFdcan2 = 1U,
    kBspFdcan3 = 2U,
    kBspFdcanCount = 3U,
  } BspFdcanId;

  /**
 * @brief FDCAN 总线不透明句柄（外设驱动通过绑定总线指针实现自主收发）
 */
  typedef struct BspFdcanBus BspFdcanBus;

  /**
 * @brief FDCAN 接收分发回调（ISR 上下文，携带真实 DLC 与用户上下文）
 */
  typedef void (*BspFdcanRxCallback)(uint32_t std_id, const uint8_t *data, uint8_t dlc, void *ctx);

  /**
 * @brief FDCAN 总线诊断统计
 */
  typedef struct
  {
    uint32_t tx_ok_count;
    uint32_t tx_dropped_count;
    uint32_t rx_frame_count;
    uint32_t rx_lost_count;
    uint32_t bus_off_count;
    uint32_t error_passive_count;
    bool bus_off_active;
  } BspFdcanStats;

  /**
 * @brief 初始化并启动指定 FDCAN 总线（支持幂等重初始化）
 * @return 成功返回总线指针，失败返回 NULL
 */
  BspFdcanBus *BspFdcanInit(BspFdcanId id, FDCAN_HandleTypeDef *hfdcan);

  /**
 * @brief 获取已初始化的 FDCAN 总线指针（未初始化返回 NULL）
 */
  BspFdcanBus *BspFdcanGetBus(BspFdcanId id);

  /**
 * @brief 注册标准帧接收回调，满足 (rx_id & id_mask) == (std_id & id_mask) 时分发
 * @param id_mask 匹配掩码，精确匹配传 0x7FFU，接收全部帧传 0x000U
 */
  bool BspFdcanRegisterRx(BspFdcanBus *bus, uint32_t std_id, uint32_t id_mask,
                          BspFdcanRxCallback cb, void *ctx);

  /**
 * @brief 注销先前注册的标准帧接收回调
 */
  bool BspFdcanUnregisterRx(BspFdcanBus *bus, BspFdcanRxCallback cb, void *ctx);

  /**
 * @brief 发送标准 CAN 数据帧（校验 std_id <= 0x7FF 且 dlc <= 8，Bus-Off 期间拒发）
 */
  bool BspFdcanTransmit(BspFdcanBus *bus, uint32_t std_id, const uint8_t *data, uint8_t dlc);

  /**
 * @brief 在任务上下文执行限频 Bus-Off 恢复（100 ms 退避，避免总线短路引发中断风暴）
 */
  void BspFdcanServiceRecovery(BspFdcanBus *bus, uint32_t now_ms);

  /**
 * @brief 批量维护全部已初始化 FDCAN 总线的 Bus-Off 恢复
 */
  void BspFdcanServiceAll(uint32_t now_ms);

  /**
 * @brief 读取总线统计快照
 */
  bool BspFdcanGetStats(const BspFdcanBus *bus, BspFdcanStats *out);

#ifdef __cplusplus
}
#endif

#endif // BSP_FDCAN_H
