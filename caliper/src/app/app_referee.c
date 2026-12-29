#include "app_referee.h"

#include <stddef.h>
#include <string.h>

#include "alg_crc.h"
#include "app_task.h"
#include "bsp_critical.h"
#include "bsp_time.h"

_Static_assert(sizeof(RefereeFrameHeader) == 5U, "RefereeFrameHeader size mismatch");
_Static_assert(sizeof(RefereeGameState) == 11U, "RefereeGameState size mismatch");
_Static_assert(sizeof(RefereeGameResult) == 1U, "RefereeGameResult size mismatch");
_Static_assert(sizeof(RefereeGameRobotHp) == 24U, "RefereeGameRobotHp size mismatch");
_Static_assert(sizeof(RefereeEventData) == 8U, "RefereeEventData size mismatch");
_Static_assert(sizeof(RefereeWarning) == 3U, "RefereeWarning size mismatch");
_Static_assert(sizeof(RefereeGameRobotState) == 17U, "RefereeGameRobotState size mismatch");
_Static_assert(sizeof(RefereePowerHeatData) == 14U, "RefereePowerHeatData size mismatch");
_Static_assert(sizeof(RefereeGameRobotPosition) == 12U, "RefereeGameRobotPosition size mismatch");
_Static_assert(sizeof(RefereeBuff) == 7U, "RefereeBuff size mismatch");
_Static_assert(sizeof(RefereeRobotHurt) == 7U, "RefereeRobotHurt size mismatch");
_Static_assert(sizeof(RefereeShootData) == 7U, "RefereeShootData size mismatch");
_Static_assert(sizeof(RefereeProjectileAllowance) == 8U,
               "RefereeProjectileAllowance size mismatch");
_Static_assert(sizeof(RefereeRfidStatus) == 6U, "RefereeRfidStatus size mismatch");
_Static_assert(sizeof(RefereeGroundRobotPosition) == 40U,
               "RefereeGroundRobotPosition size mismatch");
_Static_assert(sizeof(RefereeSentryInfo) == 14U, "RefereeSentryInfo size mismatch");
_Static_assert(sizeof(RefereeInteractiveHeader) == 6U, "RefereeInteractiveHeader size mismatch");
_Static_assert(sizeof(RefereeInteractionLayerDelete) == 2U,
               "RefereeInteractionLayerDelete size mismatch");
_Static_assert(sizeof(RefereeGraphicDataStruct) == 15U, "RefereeGraphicDataStruct size mismatch");
_Static_assert(sizeof(RefereeInteractionFigure2) == 30U, "RefereeInteractionFigure2 size mismatch");
_Static_assert(sizeof(RefereeInteractionFigure5) == 75U, "RefereeInteractionFigure5 size mismatch");
_Static_assert(sizeof(RefereeInteractionFigure7) == 105U,
               "RefereeInteractionFigure7 size mismatch");
_Static_assert(sizeof(RefereeInteractionCharacter) == 45U,
               "RefereeInteractionCharacter size mismatch");
_Static_assert(sizeof(RefereeSentryCmd) == 4U, "RefereeSentryCmd size mismatch");
_Static_assert(sizeof(RefereeRadarCmd) == 13U, "RefereeRadarCmd size mismatch");
_Static_assert(sizeof(RefereeMapCommand) == 12U, "RefereeMapCommand size mismatch");
_Static_assert(sizeof(RefereeMapRobotData) == 48U, "RefereeMapRobotData size mismatch");
_Static_assert(sizeof(RefereeMapData) == 105U, "RefereeMapData size mismatch");
_Static_assert(sizeof(RefereeCustomInfo) == 34U, "RefereeCustomInfo size mismatch");
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
_Static_assert(sizeof(RefereeDartInfo) == 3U, "RefereeDartInfo size mismatch");
_Static_assert(sizeof(RefereeDartClientCmd) == 6U, "RefereeDartClientCmd size mismatch");
_Static_assert(sizeof(RefereeRadarMarkData) == 2U, "RefereeRadarMarkData size mismatch");
_Static_assert(sizeof(RefereeRadarInfo) == 8U, "RefereeRadarInfo size mismatch");
#endif

RefereeObject g_referee = {0};

static uint16_t RefereeFrameDataLength(const uint8_t *frame)
{
  return (uint16_t)((uint16_t)frame[1] | ((uint16_t)frame[2] << 8));
}

static uint16_t RefereeFrameCommandId(const uint8_t *frame)
{
  return (uint16_t)((uint16_t)frame[5] | ((uint16_t)frame[6] << 8));
}

static void RefereeUartRxThunk(const uint8_t *data, uint16_t len, void *ctx)
{
  RefereeRxCallback((RefereeObject *)ctx, data, len);
}

static void RefereeCopyData(void *destination, uint16_t destination_size, const uint8_t *source,
                            uint16_t data_length)
{
  if (destination == NULL || source == NULL || data_length < destination_size)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  memcpy(destination, source, destination_size);
  BspExitCritical(saved);
}

static bool RefereeReadSnapshot(const RefereeObject *referee, const void *src, void *dst,
                                size_t size)
{
  if (referee == NULL || src == NULL || dst == NULL || size == 0U)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  memcpy(dst, src, size);
  BspExitCritical(saved);
  return true;
}

bool RefereeInit(RefereeObject *referee, BspUartPort *rx_port, BspUartPort *tx_port)
{
  if (referee == NULL)
  {
    return false;
  }
  if ((rx_port != NULL && BspUartIsRs485(rx_port)) || (tx_port != NULL && BspUartIsRs485(tx_port)))
  {
    return false;
  }

  memset(referee, 0, sizeof(*referee));
  referee->rx_port = rx_port;
  referee->tx_port = tx_port;
  (void)AlgRingBufInit(&referee->rx_ring, referee->rx_ring_buf,
                       (uint32_t)sizeof(referee->rx_ring_buf));
  PeripheralGuardInit(&referee->guard, "referee", kPeripheralTypeReferee,
                      kPeripheralDefaultTimeoutRefereeMs, referee, NULL);
  (void)PeripheralManagerRegister(&referee->guard, false);

  if (rx_port != NULL)
  {
    (void)BspUartSetBaudrate(rx_port, kRefereeBaudrate);
    (void)BspUartSetRxCallback(rx_port, RefereeUartRxThunk, referee);
  }
  if (tx_port != NULL && tx_port != rx_port)
  {
    (void)BspUartSetBaudrate(tx_port, kRefereeBaudrate);
  }
  return true;
}

void RefereeRxCallback(RefereeObject *referee, const uint8_t *rx_buffer, uint16_t rx_length)
{
  if (referee == NULL || rx_buffer == NULL || rx_length == 0U)
  {
    return;
  }
  (void)AlgRingBufWrite(&referee->rx_ring, rx_buffer, rx_length);
  AppTaskNotifyCommFromISR();
}

static void RefereeDispatchFrame(RefereeObject *referee, uint16_t cmd_id, const uint8_t *data,
                                 uint16_t data_length)
{
  switch ((RefereeCommandId)cmd_id)
  {
  case kRefereeCmdGameState:
    RefereeCopyData(&referee->game_state, sizeof(referee->game_state), data, data_length);
    break;
  case kRefereeCmdGameResult:
    RefereeCopyData(&referee->game_result, sizeof(referee->game_result), data, data_length);
    break;
  case kRefereeCmdGameRobotHp:
    RefereeCopyData(&referee->game_robot_hp, sizeof(referee->game_robot_hp), data, data_length);
    break;
  case kRefereeCmdEventData:
    RefereeCopyData(&referee->event_data, sizeof(referee->event_data), data, data_length);
    break;
  case kRefereeCmdRefereeWarning:
    RefereeCopyData(&referee->referee_warning, sizeof(referee->referee_warning), data, data_length);
    break;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  case kRefereeCmdDartInfo:
    RefereeCopyData(&referee->dart_info, sizeof(referee->dart_info), data, data_length);
    break;
#endif
  case kRefereeCmdGameRobotState:
    RefereeCopyData(&referee->game_robot_state, sizeof(referee->game_robot_state), data,
                    data_length);
    break;
  case kRefereeCmdPowerHeatData:
    RefereeCopyData(&referee->power_heat_data, sizeof(referee->power_heat_data), data, data_length);
    break;
  case kRefereeCmdGameRobotPosition:
    RefereeCopyData(&referee->game_robot_position, sizeof(referee->game_robot_position), data,
                    data_length);
    break;
  case kRefereeCmdBuff:
    RefereeCopyData(&referee->buff, sizeof(referee->buff), data, data_length);
    break;
  case kRefereeCmdRobotHurt:
    RefereeCopyData(&referee->robot_hurt, sizeof(referee->robot_hurt), data, data_length);
    break;
  case kRefereeCmdShootData:
    RefereeCopyData(&referee->shoot_data, sizeof(referee->shoot_data), data, data_length);
    break;
  case kRefereeCmdProjectileAllowance:
    RefereeCopyData(&referee->projectile_allowance, sizeof(referee->projectile_allowance), data,
                    data_length);
    break;
  case kRefereeCmdRfidStatus:
    RefereeCopyData(&referee->rfid_status, sizeof(referee->rfid_status), data, data_length);
    break;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  case kRefereeCmdDartClientCmd:
    RefereeCopyData(&referee->dart_client_cmd, sizeof(referee->dart_client_cmd), data, data_length);
    break;
#endif
  case kRefereeCmdGroundRobotPosition:
    RefereeCopyData(&referee->ground_robot_position, sizeof(referee->ground_robot_position), data,
                    data_length);
    break;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  case kRefereeCmdRadarMarkData:
    RefereeCopyData(&referee->radar_mark_data, sizeof(referee->radar_mark_data), data, data_length);
    break;
#endif
  case kRefereeCmdSentryInfo:
    RefereeCopyData(&referee->sentry_info, sizeof(referee->sentry_info), data, data_length);
    break;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  case kRefereeCmdRadarInfo:
    RefereeCopyData(&referee->radar_info, sizeof(referee->radar_info), data, data_length);
    break;
#endif
  case kRefereeCmdStudentInteractive:
    if (data_length >= sizeof(referee->interactive_header))
    {
      uint16_t payload_len = (uint16_t)(data_length - sizeof(referee->interactive_header));
      if (payload_len > kRefereeMaxInteractiveDataLength)
      {
        payload_len = kRefereeMaxInteractiveDataLength;
      }
      uint32_t saved = BspEnterCritical();
      memcpy(&referee->interactive_header, data, sizeof(referee->interactive_header));
      memcpy(referee->interactive_data.data, &data[sizeof(referee->interactive_header)],
             payload_len);
      referee->interactive_data.length = payload_len;
      BspExitCritical(saved);
    }
    break;
  case kRefereeCmdMapCommand:
    RefereeCopyData(&referee->map_command, sizeof(referee->map_command), data, data_length);
    break;
  case kRefereeCmdMapRobotData:
    RefereeCopyData(&referee->map_robot_data, sizeof(referee->map_robot_data), data, data_length);
    break;
  case kRefereeCmdMapData:
    RefereeCopyData(&referee->map_data, sizeof(referee->map_data), data, data_length);
    break;
  case kRefereeCmdCustomInfo:
    RefereeCopyData(&referee->custom_info, sizeof(referee->custom_info), data, data_length);
    break;
  case kRefereeCmdCustomRobotData:
  {
    uint16_t copy_len =
        (data_length > kRefereeCustomDataMaxLength) ? kRefereeCustomDataMaxLength : data_length;
    uint32_t saved = BspEnterCritical();
    memcpy(referee->custom_robot_data.data, data, copy_len);
    referee->custom_robot_data.length = copy_len;
    BspExitCritical(saved);
    break;
  }
  case kRefereeCmdCustomRobotCmd:
  {
    uint16_t copy_len =
        (data_length > kRefereeCustomCmdMaxLength) ? kRefereeCustomCmdMaxLength : data_length;
    uint32_t saved = BspEnterCritical();
    memcpy(referee->custom_robot_cmd.data, data, copy_len);
    referee->custom_robot_cmd.length = copy_len;
    BspExitCritical(saved);
    break;
  }
  default:
    break;
  }
}

void RefereeUpdate(RefereeObject *referee)
{
  if (referee == NULL)
  {
    return;
  }

  uint8_t frame[kRefereeMaxFrameLength];
  while (AlgRingBufReadable(&referee->rx_ring) >= kRefereeHeaderLength)
  {
    uint8_t sof = 0U;
    if (!AlgRingBufPeekByte(&referee->rx_ring, 0U, &sof) || sof != kRefereeSof)
    {
      AlgRingBufSkip(&referee->rx_ring, 1U);
      continue;
    }

    if (!AlgRingBufPeek(&referee->rx_ring, 0U, frame, kRefereeHeaderLength))
    {
      break;
    }
    if (!CheckCrc8(frame, kRefereeHeaderLength))
    {
      AlgRingBufSkip(&referee->rx_ring, 1U);
      continue;
    }

    uint16_t data_length = RefereeFrameDataLength(frame);
    uint32_t frame_length = (uint32_t)data_length + kRefereeFrameMinLength;
    if (frame_length < kRefereeFrameMinLength || frame_length > kRefereeMaxFrameLength)
    {
      referee->dropped_frame_count++;
      AlgRingBufSkip(&referee->rx_ring, 1U);
      continue;
    }

    if (AlgRingBufReadable(&referee->rx_ring) < frame_length)
    {
      break;
    }

    (void)AlgRingBufPeek(&referee->rx_ring, 0U, frame, frame_length);
    if (!CheckCrc16(frame, (uint16_t)frame_length))
    {
      referee->dropped_frame_count++;
      AlgRingBufSkip(&referee->rx_ring, 1U);
      continue;
    }

    AlgRingBufSkip(&referee->rx_ring, frame_length);
    referee->received_frame_count++;
    PeripheralGuardFeed(&referee->guard, BspGetTickMs());

    uint16_t cmd_id = RefereeFrameCommandId(frame);
    RefereeDispatchFrame(referee, cmd_id, &frame[kRefereeDataOffset], data_length);
  }
}

bool RefereePackFrame(uint8_t sequence, uint16_t cmd_id, const uint8_t *data, uint16_t data_length,
                      uint8_t *tx_buffer, uint16_t tx_buffer_length, uint16_t *frame_length)
{
  if (tx_buffer == NULL || frame_length == NULL || (data == NULL && data_length > 0U))
  {
    return false;
  }
  uint32_t total = (uint32_t)data_length + kRefereeFrameMinLength;
  if (total > tx_buffer_length || total > kRefereeMaxFrameLength)
  {
    return false;
  }

  tx_buffer[0] = kRefereeSof;
  tx_buffer[1] = (uint8_t)(data_length & 0xFFU);
  tx_buffer[2] = (uint8_t)(data_length >> 8);
  tx_buffer[3] = sequence;
  tx_buffer[4] = GetCrc8(tx_buffer, kRefereeHeaderLength - 1U);
  tx_buffer[5] = (uint8_t)(cmd_id & 0xFFU);
  tx_buffer[6] = (uint8_t)(cmd_id >> 8);
  if (data_length > 0U)
  {
    memcpy(&tx_buffer[kRefereeDataOffset], data, data_length);
  }
  uint16_t crc16 = GetCrc16(tx_buffer, (uint16_t)(total - kRefereeTailLength));
  tx_buffer[total - 2U] = (uint8_t)(crc16 & 0xFFU);
  tx_buffer[total - 1U] = (uint8_t)(crc16 >> 8);
  *frame_length = (uint16_t)total;
  return true;
}

bool RefereeSend(RefereeObject *referee, uint16_t cmd_id, const uint8_t *data, uint16_t data_length)
{
  if (referee == NULL || referee->tx_port == NULL)
  {
    return false;
  }
  uint8_t tx_frame[kRefereeMaxFrameLength];
  uint16_t frame_length = 0U;
  uint8_t seq = referee->tx_sequence;
  if (!RefereePackFrame(seq, cmd_id, data, data_length, tx_frame, (uint16_t)sizeof(tx_frame),
                        &frame_length))
  {
    return false;
  }
  if (!BspUartTransmitTry(referee->tx_port, tx_frame, frame_length))
  {
    referee->tx_drop_count++;
    return false;
  }
  // 仅在 DMA 发送确认受理后递增包序号，避免串口忙时序号跳空
  referee->tx_sequence = (uint8_t)(seq + 1U);
  referee->tx_sent_count++;
  return true;
}

bool RefereeQueueTx(RefereeObject *referee, uint16_t cmd_id, const uint8_t *data,
                    uint16_t data_length)
{
  if (referee == NULL || (data == NULL && data_length > 0U) ||
      data_length > kRefereeCustomDataMaxLength)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  if (referee->tx_count >= kRefereeTxQueueDepth)
  {
    referee->tx_drop_count++;
    BspExitCritical(saved);
    return false;
  }
  RefereeTxItem *slot = &referee->tx_queue[referee->tx_tail];
  slot->cmd_id = cmd_id;
  slot->data_length = data_length;
  if (data_length > 0U)
  {
    memcpy(slot->data, data, data_length);
  }
  referee->tx_tail = (uint8_t)((referee->tx_tail + 1U) % kRefereeTxQueueDepth);
  referee->tx_count++;
  BspExitCritical(saved);
  return true;
}

bool RefereeServiceTx(RefereeObject *referee, uint32_t now_ms)
{
  if (referee == NULL || referee->tx_port == NULL)
  {
    return false;
  }
  if (referee->has_tx_sent && (uint32_t)(now_ms - referee->last_tx_ms) < kRefereeMinTxIntervalMs)
  {
    return false;
  }
  if (!BspUartTransmitReady(referee->tx_port))
  {
    return false;
  }

  RefereeTxItem item;
  uint32_t saved = BspEnterCritical();
  if (referee->tx_count == 0U)
  {
    BspExitCritical(saved);
    return false;
  }
  item = referee->tx_queue[referee->tx_head];
  referee->tx_head = (uint8_t)((referee->tx_head + 1U) % kRefereeTxQueueDepth);
  referee->tx_count--;
  BspExitCritical(saved);

  if (RefereeSend(referee, item.cmd_id, item.data, item.data_length))
  {
    referee->last_tx_ms = now_ms;
    referee->has_tx_sent = true;
    return true;
  }
  return false;
}

bool RefereeIsOnline(const RefereeObject *referee)
{
  return (referee != NULL) && PeripheralIsOnline(&referee->guard);
}

#define DEFINE_REFEREE_GETTER(fn_name, type_name, field_name)                                      \
  bool fn_name(const RefereeObject *referee, type_name *out)                                       \
  {                                                                                                \
    return RefereeReadSnapshot(referee, (referee != NULL) ? &referee->field_name : NULL, out,      \
                               sizeof(*out));                                                      \
  }

DEFINE_REFEREE_GETTER(RefereeGetGameState, RefereeGameState, game_state)
DEFINE_REFEREE_GETTER(RefereeGetGameResult, RefereeGameResult, game_result)
DEFINE_REFEREE_GETTER(RefereeGetGameRobotHp, RefereeGameRobotHp, game_robot_hp)
DEFINE_REFEREE_GETTER(RefereeGetEventData, RefereeEventData, event_data)
DEFINE_REFEREE_GETTER(RefereeGetWarning, RefereeWarning, referee_warning)
DEFINE_REFEREE_GETTER(RefereeGetRobotState, RefereeGameRobotState, game_robot_state)
DEFINE_REFEREE_GETTER(RefereeGetPowerHeat, RefereePowerHeatData, power_heat_data)
DEFINE_REFEREE_GETTER(RefereeGetRobotPosition, RefereeGameRobotPosition, game_robot_position)
DEFINE_REFEREE_GETTER(RefereeGetBuff, RefereeBuff, buff)
DEFINE_REFEREE_GETTER(RefereeGetRobotHurt, RefereeRobotHurt, robot_hurt)
DEFINE_REFEREE_GETTER(RefereeGetShootData, RefereeShootData, shoot_data)
DEFINE_REFEREE_GETTER(RefereeGetProjectileAllowance, RefereeProjectileAllowance,
                      projectile_allowance)
DEFINE_REFEREE_GETTER(RefereeGetRfidStatus, RefereeRfidStatus, rfid_status)
DEFINE_REFEREE_GETTER(RefereeGetGroundRobotPosition, RefereeGroundRobotPosition,
                      ground_robot_position)
DEFINE_REFEREE_GETTER(RefereeGetSentryInfo, RefereeSentryInfo, sentry_info)
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
DEFINE_REFEREE_GETTER(RefereeGetDartInfo, RefereeDartInfo, dart_info)
DEFINE_REFEREE_GETTER(RefereeGetDartClientCmd, RefereeDartClientCmd, dart_client_cmd)
DEFINE_REFEREE_GETTER(RefereeGetRadarMarkData, RefereeRadarMarkData, radar_mark_data)
DEFINE_REFEREE_GETTER(RefereeGetRadarInfo, RefereeRadarInfo, radar_info)
#endif
DEFINE_REFEREE_GETTER(RefereeGetMapCommand, RefereeMapCommand, map_command)
DEFINE_REFEREE_GETTER(RefereeGetMapRobotData, RefereeMapRobotData, map_robot_data)
DEFINE_REFEREE_GETTER(RefereeGetMapData, RefereeMapData, map_data)
DEFINE_REFEREE_GETTER(RefereeGetCustomInfo, RefereeCustomInfo, custom_info)
DEFINE_REFEREE_GETTER(RefereeGetCustomRobotData, RefereeCustomRobotData, custom_robot_data)
DEFINE_REFEREE_GETTER(RefereeGetCustomRobotCmd, RefereeCustomRobotCmd, custom_robot_cmd)

#undef DEFINE_REFEREE_GETTER

bool RefereeGetInteractiveData(const RefereeObject *referee, RefereeInteractiveHeader *header_out,
                               RefereeInteractiveData *data_out)
{
  if (referee == NULL || (header_out == NULL && data_out == NULL))
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  if (header_out != NULL)
  {
    *header_out = referee->interactive_header;
  }
  if (data_out != NULL)
  {
    *data_out = referee->interactive_data;
  }
  BspExitCritical(saved);
  return true;
}
