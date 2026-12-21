#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_crc.h"
#include "app_config.h"
#include "app_protocol.h"
#include "app_referee.h"
#include "bsp_stream.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

const AppCommunicationConfig g_app_communication_config = {0};

static bool NearF(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

static void ResetAll(void)
{
  HostResetEnv();
  PeripheralManagerReset();
}

static void TestStreamBufferAndCrc(void)
{
  uint8_t storage[8];
  StreamBuffer sb;
  StreamBufferInit(&sb, storage, sizeof(storage));
  assert(sb.length == 0U);

  const uint8_t d1[5] = {1U, 2U, 3U, 4U, 5U};
  StreamBufferAppend(&sb, d1, 5U);
  assert(sb.length == 5U);

  /* Overflow appends must clamp/shift safely without out-of-bounds */
  const uint8_t d2[6] = {6U, 7U, 8U, 9U, 10U, 11U};
  StreamBufferAppend(&sb, d2, 6U);
  assert(sb.length <= sb.capacity);

  StreamBufferConsume(&sb, 3U);
  assert(sb.length <= sb.capacity);
  StreamBufferConsume(&sb, 999U);
  assert(sb.length == 0U);

  /* CRC8 & CRC16 roundtrip + single-bit error detection */
  uint8_t buf8[6] = {0xA5U, 0x0CU, 0x00U, 0x03U, 0x00U, 0x00U};
  buf8[4] = GetCrc8(buf8, 4U);
  assert(CheckCrc8(buf8, 5U));
  buf8[2] ^= 0x01U;
  assert(!CheckCrc8(buf8, 5U));

  uint8_t buf16[10] = {0xAAU, 0xBBU, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0U, 0U};
  uint16_t crc16 = GetCrc16(buf16, 8U);
  buf16[8] = (uint8_t)(crc16 & 0xFFU);
  buf16[9] = (uint8_t)(crc16 >> 8);
  assert(CheckCrc16(buf16, 10U));
  buf16[5] ^= 0x80U;
  assert(!CheckCrc16(buf16, 10U));
}

static void BuildVisionRxFrame(uint8_t mode, float yaw, float yaw_vel,
                               float yaw_acc, float pitch, float pitch_vel,
                               float pitch_acc, uint8_t fire_rate_hz,
                               uint8_t out[sizeof(VisionToGimbal)])
{
  VisionToGimbal f = {0};
  f.head[0] = 'A';
  f.head[1] = 'B';
  f.mode = mode;
  f.yaw = yaw;
  f.yaw_velocity = yaw_vel;
  f.yaw_acceleration = yaw_acc;
  f.pitch = pitch;
  f.pitch_velocity = pitch_vel;
  f.pitch_acceleration = pitch_acc;
  f.fire_rate_hz = fire_rate_hz;
  uint16_t crc = GetCrc16((const uint8_t *)&f,
                          (uint16_t)(sizeof(VisionToGimbal) - sizeof(uint16_t)));
  f.crc16 = crc;
  memcpy(out, &f, sizeof(VisionToGimbal));
}

static void TestVisionProtocol(void)
{
  ResetAll();

  /* UART validation: rejects NULL and RS485 (Instance 2 / 3), accepts normal UART (10) */
  assert(!VisionProtocolInitWithUart(NULL));
  UART_HandleTypeDef rs485_u2 = {.Instance = 2U};
  UART_HandleTypeDef rs485_u3 = {.Instance = 3U};
  UART_HandleTypeDef vis_u10 = {.Instance = 10U};
  assert(!VisionProtocolInitWithUart(&rs485_u2));
  assert(!VisionProtocolInitWithUart(&rs485_u3));
  assert(VisionProtocolInitWithUart(&vis_u10));

  VisionToGimbal cmd = {0};
  assert(!VisionProtocolGetCommand(&cmd));

  /* Leading garbage + split packet + concatenated second packet */
  uint8_t f1[sizeof(VisionToGimbal)];
  uint8_t f2[sizeof(VisionToGimbal)];
  BuildVisionRxFrame(2U, 1.0f, 2.0f, 4.0f, 0.25f, -0.5f, 0.0f, 15U, f1);
  BuildVisionRxFrame(1U, 0.5f, 1.0f, 2.0f, -0.1f, 0.5f, 1.0f, 0U, f2);

  uint8_t stream_chunk1[4 + 12];
  stream_chunk1[0] = 0x11U;
  stream_chunk1[1] = 0x22U;
  stream_chunk1[2] = 'A';
  stream_chunk1[3] = 0x99U;
  memcpy(&stream_chunk1[4], f1, 12U);

  HostSetTick(100U);
  VisionProtocolRxCallback(stream_chunk1, sizeof(stream_chunk1));
  assert(!VisionProtocolGetCommand(&cmd)); /* f1 incomplete */

  uint8_t stream_chunk2[(sizeof(VisionToGimbal) - 12U) + sizeof(VisionToGimbal)];
  memcpy(stream_chunk2, &f1[12], sizeof(VisionToGimbal) - 12U);
  memcpy(&stream_chunk2[sizeof(VisionToGimbal) - 12U], f2, sizeof(VisionToGimbal));

  HostSetTick(105U);
  VisionProtocolRxCallback(stream_chunk2, sizeof(stream_chunk2));

  VisionProtocolStats stats = {0};
  VisionProtocolGetStats(&stats);
  assert(stats.rx_frame_count == 2U);
  assert(stats.crc_error_count == 0U);
  assert(stats.invalid_frame_count == 0U);

  /* Latest command is f2 */
  assert(VisionProtocolGetCommand(&cmd));
  assert(cmd.mode == 1U);
  assert(NearF(cmd.yaw, 0.5f, 1e-5f));

  /* Kinematics extrapolation clamped at max_extrapolate_s (10ms elapsed -> capped at 0.015s, or test 20ms capped at 0.01s) */
  HostSetTick(125U); /* dt = 20ms, capped at 0.010s */
  assert(VisionProtocolSampleCommand(&cmd, 0.010f));
  /* yaw = 0.5 + 1.0*0.01 + 0.5*2.0*0.0001 = 0.5101 */
  assert(NearF(cmd.yaw, 0.5101f, 1e-4f));
  assert(NearF(cmd.yaw_velocity, 1.02f, 1e-4f));

  /* Fire rate arbitration */
  VisionToGimbal fire_cmd = {.mode = 2U, .fire_rate_hz = 12U};
  assert(NearF(VisionProtocolGetFireFrequency(&fire_cmd, 20.0f), 12.0f, 1e-5f));
  assert(NearF(VisionProtocolGetFireFrequency(&fire_cmd, 8.0f), 8.0f, 1e-5f));
  fire_cmd.fire_rate_hz = 0U;
  assert(NearF(VisionProtocolGetFireFrequency(&fire_cmd, 18.0f), 18.0f, 1e-5f));
  fire_cmd.mode = 1U;
  assert(NearF(VisionProtocolGetFireFrequency(&fire_cmd, 18.0f), 0.0f, 1e-5f));

  /* Bad CRC & invalid NaN/range frames counted and ignored */
  uint8_t bad_crc[sizeof(VisionToGimbal)];
  memcpy(bad_crc, f1, sizeof(VisionToGimbal));
  bad_crc[10] ^= 0xFFU;
  VisionProtocolRxCallback(bad_crc, sizeof(bad_crc));

  uint8_t bad_nan[sizeof(VisionToGimbal)];
  BuildVisionRxFrame(1U, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, bad_nan);
  VisionProtocolRxCallback(bad_nan, sizeof(bad_nan));

  VisionProtocolGetStats(&stats);
  assert(stats.crc_error_count == 1U);
  assert(stats.invalid_frame_count == 1U);
  assert(stats.rx_frame_count == 2U);

  /* Timeout > 200ms triggers offline hook and clears command outputs */
  HostSetTick(350U);
  PeripheralManagerUpdateAll(350U);
  assert(g_vision_guard.state == kPeripheralStateOffline);
  assert(!VisionProtocolGetCommand(&cmd));
  assert(g_vision_to_gimbal.mode == 0U);
  assert(g_vision_to_gimbal.fire_rate_hz == 0U);
  assert(g_vision_to_gimbal.yaw_velocity == 0.0f);

  /* Transmit gimbal state and verify 43B packet + CRC16 */
  Euler e = {.roll = 0.0f, .pitch = -0.1f, .yaw = 0.3f};
  Quaternion q = EulerToQuaternion(e);
  VisionProtocolUpdateFromFluImu(1U, q, -0.2f, 0.4f, 25.5f, 42U);
  VisionProtocolTransmitGimbalState();

  const uint8_t *tx = NULL;
  uint16_t tx_len = 0U;
  HostGetLastUartTx(&tx, &tx_len);
  assert(tx_len == sizeof(GimbalToVision));
  assert(tx[0] == 'A' && tx[1] == 'B');
  assert(CheckCrc16(tx, tx_len));

  GimbalToVision sent;
  memcpy(&sent, tx, sizeof(sent));
  assert(sent.mode == 1U);
  assert(NearF(sent.yaw, 0.3f, 1e-4f));
  assert(NearF(sent.pitch, 0.1f, 1e-4f)); /* negated FLU pitch */
  assert(NearF(sent.pitch_velocity, 0.2f, 1e-4f));
  assert(NearF(sent.yaw_velocity, 0.4f, 1e-4f));
  assert(NearF(sent.bullet_speed, 25.5f, 1e-4f));
  assert(sent.bullet_count == 42U);
}

static void TestRefereeProtocol(void)
{
  ResetAll();

  UART_HandleTypeDef rs485_u2 = {.Instance = 2U};
  UART_HandleTypeDef ref_rx = {.Instance = 1U};
  UART_HandleTypeDef ref_tx = {.Instance = 1U};

  /* Rejects RS485 UART */
  RefereeInit(&g_referee, &rs485_u2, &ref_tx);
  assert(g_referee.rx_huart == NULL);

  RefereeInit(&g_referee, &ref_rx, &ref_tx);
  assert(g_referee.rx_huart == &ref_rx);

  /* Pack and feed 0x0001, 0x0201, 0x0202, 0x0207, 0x0101, 0x0209 (+ RMUC cmds) */
  RefereeGameState gs = {.game_type = 4U, .game_progress = 4U, .stage_remain_time = 123U, .sync_timestamp = 1700000000ULL};
  RefereeGameRobotState grs = {.robot_id = 3U, .robot_level = 2U, .current_hp = 200U, .maximum_hp = 250U, .chassis_power_limit = 80U, .bullet_speed_limit = 25.0f, .power_management_chassis_output = 1U};
  RefereePowerHeatData phd = {.buffer_energy = 45U, .shooter_17mm_barrel_heat = 60U, .shooter_42mm_barrel_heat = 0U};
  RefereeShootData sd = {.bullet_type = 1U, .shooter_number = 1U, .launching_frequency = 12U, .initial_speed = 24.3f};
  RefereeEventData ev = {0};
  RefereeRfidStatus rfid = {0};
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  ev.bits.supply_zone = 1U;
  ev.bits.large_rune = 2U;
  ev.bits.enemy_dart_hit_time = 180U;
  rfid.bits.supply_zone = 1U;
  rfid.bits.uc_zones_1_10 = 0x15U;
#else
  ev.bits.supply_zone = 1U;
  ev.bits.highland_r_buff = 2U;
  ev.bits.center_ctrl = 1U;
  rfid.bits.supply_zone = 1U;
  rfid.bits.highland_r = 1U;
  rfid.bits.center_ctrl = 1U;
#endif

  uint8_t stream_buf[512];
  uint16_t pos = 0U;
  uint16_t flen = 0U;

  /* Leading junk */
  stream_buf[pos++] = 0x00U;
  stream_buf[pos++] = 0xA5U;
  stream_buf[pos++] = 0xFFU;

  assert(RefereePackFrame(&g_referee, kRefereeCmdGameState, (const uint8_t *)&gs, sizeof(gs), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
  assert(RefereePackFrame(&g_referee, kRefereeCmdGameRobotState, (const uint8_t *)&grs, sizeof(grs), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
  assert(RefereePackFrame(&g_referee, kRefereeCmdPowerHeatData, (const uint8_t *)&phd, sizeof(phd), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
  assert(RefereePackFrame(&g_referee, kRefereeCmdShootData, (const uint8_t *)&sd, sizeof(sd), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
  assert(RefereePackFrame(&g_referee, kRefereeCmdEventData, (const uint8_t *)&ev, sizeof(ev), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
  assert(RefereePackFrame(&g_referee, kRefereeCmdRfidStatus, (const uint8_t *)&rfid, sizeof(rfid), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  RefereeDartInfo di = {.dart_remaining_time = 15U, .dart_info = 0x0042U};
  RefereeRadarMarkData rmd = {.mark_progress = 95U};
  assert(RefereePackFrame(&g_referee, kRefereeCmdDartInfo, (const uint8_t *)&di, sizeof(di), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
  assert(RefereePackFrame(&g_referee, kRefereeCmdRadarMarkData, (const uint8_t *)&rmd, sizeof(rmd), &stream_buf[pos], (uint16_t)(sizeof(stream_buf) - pos), &flen));
  pos = (uint16_t)(pos + flen);
#endif

  /* Split feed in two halves to test partial packet + concatenated packet */
  HostSetTick(50U);
  uint16_t half = pos / 2U;
  RefereeUartRxCallback(stream_buf, half);
  RefereeUartRxCallback(&stream_buf[half], (uint16_t)(pos - half));
  RefereeUpdate(&g_referee);

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  assert(g_referee.received_frame_count == 8U);
  assert(g_referee.dart_info.dart_remaining_time == 15U);
  assert(g_referee.radar_mark_data.mark_progress == 95U);
  assert(g_referee.event_data.bits.large_rune == 2U);
  assert(g_referee.event_data.bits.enemy_dart_hit_time == 180U);
  assert(g_referee.rfid_status.bits.uc_zones_1_10 == 0x15U);
#else
  assert(g_referee.received_frame_count == 6U);
  assert(g_referee.event_data.bits.highland_r_buff == 2U);
  assert(g_referee.event_data.bits.center_ctrl == 1U);
  assert(g_referee.rfid_status.bits.highland_r == 1U);
  assert(g_referee.rfid_status.bits.center_ctrl == 1U);
#endif

  assert(g_referee.game_state.stage_remain_time == 123U);
  assert(g_referee.game_robot_state.chassis_power_limit == 80U);
  assert(g_referee.game_robot_state.power_management_chassis_output == 1U);
  assert(g_referee.power_heat_data.buffer_energy == 45U);
  assert(g_referee.shoot_data.launching_frequency == 12U);
  assert(NearF(g_referee.shoot_data.initial_speed, 24.3f, 1e-4f));
  assert(g_referee.guard.state == kPeripheralStateDisabled);

  /* Verify atomic snapshot getters */
  RefereeGameState gs_snap = {0};
  RefereeGameRobotState grs_snap = {0};
  RefereePowerHeatData phd_snap = {0};
  RefereeShootData sd_snap = {0};
  RefereeEventData ev_snap = {0};
  RefereeRfidStatus rfid_snap = {0};
  assert(!RefereeGetGameState(NULL, &gs_snap));
  assert(!RefereeGetPowerHeat(&g_referee, NULL));
  assert(RefereeGetGameState(&g_referee, &gs_snap));
  assert(gs_snap.stage_remain_time == 123U);
  assert(RefereeGetRobotState(&g_referee, &grs_snap));
  assert(grs_snap.chassis_power_limit == 80U);
  assert(RefereeGetPowerHeat(&g_referee, &phd_snap));
  assert(phd_snap.buffer_energy == 45U);
  assert(RefereeGetShootData(&g_referee, &sd_snap));
  assert(sd_snap.launching_frequency == 12U);
  assert(RefereeGetEventData(&g_referee, &ev_snap));
  assert(ev_snap.bits.supply_zone == 1U);
  assert(RefereeGetRfidStatus(&g_referee, &rfid_snap));
  assert(rfid_snap.bits.supply_zone == 1U);
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  RefereeDartInfo di_snap = {0};
  RefereeRadarMarkData rmd_snap = {0};
  assert(RefereeGetDartInfo(&g_referee, &di_snap));
  assert(di_snap.dart_remaining_time == 15U);
  assert(RefereeGetRadarMarkData(&g_referee, &rmd_snap));
  assert(rmd_snap.mark_progress == 95U);
#endif

  /* Interactive header + payload compound snapshot */
  uint8_t inter_payload[sizeof(RefereeInteractiveHeader) + 4U] = {
      0x01U, 0x01U, 0x03U, 0x00U, 0x03U, 0x01U, 0xAAU, 0xBBU, 0xCCU, 0xDDU};
  uint8_t inter_frame[64];
  assert(RefereePackFrame(&g_referee, kRefereeCmdStudentInteractive,
                          inter_payload, sizeof(inter_payload), inter_frame,
                          sizeof(inter_frame), &flen));
  RefereeRxCallback(&g_referee, inter_frame, flen);
  RefereeUpdate(&g_referee);
  RefereeInteractiveHeader ih_snap = {0};
  RefereeInteractiveData id_snap = {0};
  assert(RefereeGetInteractiveData(&g_referee, &ih_snap, &id_snap));
  assert(ih_snap.data_cmd_id == 0x0101U);
  assert(id_snap.length == 4U && id_snap.data[0] == 0xAAU &&
         id_snap.data[3] == 0xDDU);

  /* Corrupt CRC16 frame is dropped */
  uint8_t bad_frame[32];
  assert(RefereePackFrame(&g_referee, kRefereeCmdGameState, (const uint8_t *)&gs, sizeof(gs), bad_frame, sizeof(bad_frame), &flen));
  bad_frame[flen - 1U] ^= 0x55U;
  uint32_t prev_dropped = g_referee.dropped_frame_count;
  RefereeRxCallback(&g_referee, bad_frame, flen);
  assert(g_referee.dropped_frame_count == prev_dropped + 1U);

  /* RefereeSend verifies UART TX payload, CRC8, CRC16, and tx_sequence increment */
  uint8_t seq_before = g_referee.tx_sequence;
  uint8_t payload[4] = {1U, 2U, 3U, 4U};
  assert(RefereeSend(&g_referee, kRefereeCmdStudentInteractive, payload, sizeof(payload)));
  const uint8_t *tx = NULL;
  uint16_t tx_len = 0U;
  HostGetLastUartTx(&tx, &tx_len);
  assert(tx_len == (uint16_t)(sizeof(payload) + kRefereeFrameMinLength));
  assert(tx[0] == kRefereeSof);
  assert(tx[3] == seq_before);
  assert(g_referee.tx_sequence == (uint8_t)(seq_before + 1U));
  assert(CheckCrc8(tx, kRefereeHeaderLength));
  assert(CheckCrc16(tx, tx_len));

  /* Timeout > 500ms transitions guard to Offline */
  HostSetTick(600U);
  PeripheralGuardUpdate(&g_referee.guard, 600U);
  assert(g_referee.guard.state == kPeripheralStateOffline);
}

int main(void)
{
  TestStreamBufferAndCrc();
  TestVisionProtocol();
  TestRefereeProtocol();
  return 0;
}
