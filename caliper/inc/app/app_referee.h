/**
 * @file app_referee.h
 * @brief 裁判系统收发协议驱动（基于 AlgRingBuf、低优先级 CommTask 解包与 30Hz TX 限频队列）
 */

#ifndef APP_REFEREE_H
#define APP_REFEREE_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_ringbuf.h"
#include "app_referee_defs.h"
#include "bsp_uart.h"
#include "dev_peripheral.h"

#ifdef __cplusplus
extern "C"
{
#endif

  enum
  {
    kRefereeRxRingCapacity = 1024U, // 必须为 2 的幂次，115200 bps 下容纳 ~89 ms 满载字节流
    kRefereeTxQueueDepth = 4U,      // 30 Hz 限频发送队列深度
    kRefereeMinTxIntervalMs = 34U,  // <= 30 Hz 发包硬限制（34 ms）
  };

  typedef struct
  {
    uint16_t cmd_id;
    uint16_t data_length;
    uint8_t data[kRefereeCustomDataMaxLength];
  } RefereeTxItem;

  typedef struct
  {
    BspUartPort *rx_port;
    BspUartPort *tx_port;

    uint8_t rx_ring_buf[kRefereeRxRingCapacity];
    AlgRingBuf rx_ring;

    RefereeTxItem tx_queue[kRefereeTxQueueDepth];
    uint8_t tx_head;
    uint8_t tx_tail;
    uint8_t tx_count;
    uint8_t tx_sequence;
    uint32_t last_tx_ms;
    bool has_tx_sent;

    uint32_t received_frame_count;
    uint32_t dropped_frame_count;
    uint32_t tx_sent_count;
    uint32_t tx_drop_count;
    uint32_t valid_mask;
    PeripheralGuard guard;

    RefereeGameState game_state;
    RefereeGameResult game_result;
    RefereeGameRobotHp game_robot_hp;
    RefereeEventData event_data;
    RefereeWarning referee_warning;
    RefereeGameRobotState game_robot_state;
    RefereePowerHeatData power_heat_data;
    RefereeGameRobotPosition game_robot_position;
    RefereeBuff buff;
    RefereeRobotHurt robot_hurt;
    RefereeShootData shoot_data;
    RefereeProjectileAllowance projectile_allowance;
    RefereeRfidStatus rfid_status;
    RefereeGroundRobotPosition ground_robot_position;
    RefereeSentryInfo sentry_info;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
    RefereeDartInfo dart_info;
    RefereeDartClientCmd dart_client_cmd;
    RefereeRadarMarkData radar_mark_data;
    RefereeRadarInfo radar_info;
#endif
    RefereeInteractiveHeader interactive_header;
    RefereeInteractiveData interactive_data;
    RefereeMapCommand map_command;
    RefereeMapRobotData map_robot_data;
    RefereeMapData map_data;
    RefereeCustomInfo custom_info;
    RefereeCustomRobotData custom_robot_data;
    RefereeCustomRobotCmd custom_robot_cmd;
  } RefereeObject;

  extern RefereeObject g_referee;

  bool RefereeInit(RefereeObject *referee, BspUartPort *rx_port, BspUartPort *tx_port);
  void RefereeRxCallback(RefereeObject *referee, const uint8_t *rx_buffer, uint16_t rx_length);
  void RefereeUpdate(RefereeObject *referee);

  bool RefereePackFrame(uint8_t sequence, uint16_t cmd_id, const uint8_t *data,
                        uint16_t data_length, uint8_t *tx_buffer, uint16_t tx_buffer_length,
                        uint16_t *frame_length);
  bool RefereeSend(RefereeObject *referee, uint16_t cmd_id, const uint8_t *data,
                   uint16_t data_length);
  bool RefereeQueueTx(RefereeObject *referee, uint16_t cmd_id, const uint8_t *data,
                      uint16_t data_length);
  bool RefereeServiceTx(RefereeObject *referee, uint32_t now_ms);

  bool RefereeIsOnline(const RefereeObject *referee);

  // 跨线程原子快照读取接口
  bool RefereeGetGameState(const RefereeObject *referee, RefereeGameState *out);
  bool RefereeGetGameResult(const RefereeObject *referee, RefereeGameResult *out);
  bool RefereeGetGameRobotHp(const RefereeObject *referee, RefereeGameRobotHp *out);
  bool RefereeGetEventData(const RefereeObject *referee, RefereeEventData *out);
  bool RefereeGetWarning(const RefereeObject *referee, RefereeWarning *out);
  bool RefereeGetRobotState(const RefereeObject *referee, RefereeGameRobotState *out);
  bool RefereeGetPowerHeat(const RefereeObject *referee, RefereePowerHeatData *out);
  bool RefereeGetRobotPosition(const RefereeObject *referee, RefereeGameRobotPosition *out);
  bool RefereeGetBuff(const RefereeObject *referee, RefereeBuff *out);
  bool RefereeGetRobotHurt(const RefereeObject *referee, RefereeRobotHurt *out);
  bool RefereeGetShootData(const RefereeObject *referee, RefereeShootData *out);
  bool RefereeGetProjectileAllowance(const RefereeObject *referee, RefereeProjectileAllowance *out);
  bool RefereeGetRfidStatus(const RefereeObject *referee, RefereeRfidStatus *out);
  bool RefereeGetGroundRobotPosition(const RefereeObject *referee, RefereeGroundRobotPosition *out);
  bool RefereeGetSentryInfo(const RefereeObject *referee, RefereeSentryInfo *out);
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  bool RefereeGetDartInfo(const RefereeObject *referee, RefereeDartInfo *out);
  bool RefereeGetDartClientCmd(const RefereeObject *referee, RefereeDartClientCmd *out);
  bool RefereeGetRadarMarkData(const RefereeObject *referee, RefereeRadarMarkData *out);
  bool RefereeGetRadarInfo(const RefereeObject *referee, RefereeRadarInfo *out);
#endif
  bool RefereeGetInteractiveData(const RefereeObject *referee, RefereeInteractiveHeader *header_out,
                                 RefereeInteractiveData *data_out);
  bool RefereeGetMapCommand(const RefereeObject *referee, RefereeMapCommand *out);
  bool RefereeGetMapRobotData(const RefereeObject *referee, RefereeMapRobotData *out);
  bool RefereeGetMapData(const RefereeObject *referee, RefereeMapData *out);
  bool RefereeGetCustomInfo(const RefereeObject *referee, RefereeCustomInfo *out);
  bool RefereeGetCustomRobotData(const RefereeObject *referee, RefereeCustomRobotData *out);
  bool RefereeGetCustomRobotCmd(const RefereeObject *referee, RefereeCustomRobotCmd *out);

#ifdef __cplusplus
}
#endif

#endif // APP_REFEREE_H
