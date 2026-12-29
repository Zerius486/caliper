#include "alg_attitude.h"
#include "alg_crc.h"
#include "app_protocol.h"
#include "app_referee.h"
#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "dev_peripheral.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

static void TestRefereeProtocol(void)
{
  HostResetEnv();
  PeripheralManagerReset();

  BspUartPort *u1 = BspUartInit(kBspUart1, &huart1, NULL, NULL);
  BspUartPort *u2 = BspUartInit(kBspUart2, &huart2, NULL, NULL); // RS485
  TEST_CHECK(u1 != NULL && u2 != NULL);

  RefereeObject ref;
  TEST_CHECK(!RefereeInit(&ref, u2, u1)); // 拒绝 RS485 串口
  TEST_CHECK(RefereeInit(&ref, u1, u1));

  // 打包两帧粘包数据：0x0202 PowerHeat + 0x0101 EventData（覆盖 RMUL/RMUC 双模式）
  RefereePowerHeatData ph = {.buffer_energy = 55U, .shooter_17mm_barrel_heat = 120U};
  RefereeEventData ev = {.raw = {.event_data = 0x00000001U, .event_data_2 = 0x05000000U}};
  uint8_t stream[128] = {0};
  uint16_t len1 = 0U, len2 = 0U;
  TEST_CHECK(RefereePackFrame(0U, kRefereeCmdPowerHeatData, (const uint8_t *)&ph,
                              (uint16_t)sizeof(ph), stream, sizeof(stream), &len1));
  TEST_CHECK(RefereePackFrame(1U, kRefereeCmdEventData, (const uint8_t *)&ev, (uint16_t)sizeof(ev),
                              &stream[len1], (uint16_t)(sizeof(stream) - len1), &len2));

  // 前置脏字节 + 半包拆分喂入
  uint8_t prefix[3] = {0xFFU, 0xA5U, 0x00U};
  HostSetTick(50U);
  RefereeRxCallback(&ref, prefix, 3U);
  RefereeRxCallback(&ref, stream, 7U);
  RefereeUpdate(&ref);
  TEST_CHECK(ref.received_frame_count == 0U);

  RefereeRxCallback(&ref, &stream[7], (uint16_t)(len1 + len2 - 7U));
  RefereeUpdate(&ref);
  TEST_CHECK(ref.received_frame_count == 2U);
  TEST_CHECK(RefereeIsOnline(&ref));

  RefereePowerHeatData ph_out = {0};
  TEST_CHECK(RefereeGetPowerHeat(&ref, &ph_out));
  TEST_CHECK(ph_out.buffer_energy == 55U && ph_out.shooter_17mm_barrel_heat == 120U);

  RefereeEventData ev_out = {0};
  TEST_CHECK(RefereeGetEventData(&ref, &ev_out));
  TEST_CHECK(ev_out.bits.supply_zone == 1U);

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  RefereeDartInfo dart = {.dart_remaining_time = 12U, .dart_info = 0x0005U};
  uint16_t dlen = 0U;
  TEST_CHECK(RefereePackFrame(2U, kRefereeCmdDartInfo, (const uint8_t *)&dart,
                              (uint16_t)sizeof(dart), stream, sizeof(stream), &dlen));
  RefereeRxCallback(&ref, stream, dlen);
  RefereeUpdate(&ref);
  RefereeDartInfo dart_out = {0};
  TEST_CHECK(RefereeGetDartInfo(&ref, &dart_out) && dart_out.dart_remaining_time == 12U);
#endif

  // 校验 TX 串口忙时不递增 tx_sequence
  HostUartSetTxBusy(&huart1, true);
  uint8_t dummy[4] = {1, 2, 3, 4};
  TEST_CHECK(!RefereeSend(&ref, kRefereeCmdStudentInteractive, dummy, 4U));
  TEST_CHECK(ref.tx_sequence == 0U);
  HostUartSetTxBusy(&huart1, false);

  // 校验 30 Hz TX 限频队列（34 ms 内只能发一帧）
  TEST_CHECK(RefereeQueueTx(&ref, kRefereeCmdStudentInteractive, dummy, 4U));
  TEST_CHECK(RefereeQueueTx(&ref, kRefereeCmdStudentInteractive, dummy, 4U));
  TEST_CHECK(RefereeServiceTx(&ref, 100U));
  TEST_CHECK(ref.tx_sequence == 1U);
  TEST_CHECK(!RefereeServiceTx(&ref, 120U)); // 仅过 20 ms 必须限频
  TEST_CHECK(RefereeServiceTx(&ref, 134U));  // 满 34 ms 放行
  TEST_CHECK(ref.tx_sequence == 2U);
  TEST_CHECK(HostGetBasepri() == 0U);
}

static void TestVisionProtocol(void)
{
  HostResetEnv();
  PeripheralManagerReset();
  BspTimeInit();

  BspUartPort *u2 = BspUartInit(kBspUart2, &huart2, NULL, NULL); // RS485
  BspUartPort *u10 = BspUartInit(kBspUart10, &huart10, NULL, NULL);
  TEST_CHECK(!VisionProtocolInit(u2));
  // 拒绝 RS485 后严禁静默回退发送
  VisionProtocolTransmitGimbalState();
  VisionProtocolStats stats = {0};
  VisionProtocolGetStats(&stats);
  TEST_CHECK(stats.tx_drop_count == 1U && stats.tx_frame_count == 0U);

  TEST_CHECK(VisionProtocolInit(u10));

  // 构造一帧合法视觉指令并验证 DWT 微秒级外推
  VisionToGimbal rx_cmd = {
      .head = {'A', 'B'},
      .mode = 2U,
      .yaw = 0.5f,
      .yaw_velocity = 2.0f,
      .yaw_acceleration = 10.0f,
      .pitch = 0.1f,
      .pitch_velocity = -1.0f,
      .pitch_acceleration = 0.0f,
      .fire_rate_hz = 12U,
  };
  uint8_t raw[sizeof(VisionToGimbal)];
  memcpy(raw, &rx_cmd, sizeof(raw));
  AppendCrc16(raw, (uint32_t)sizeof(raw));

  HostSetTick(100U);
  HostSetCycles(0U);
  VisionProtocolFeedBytes(raw, (uint16_t)sizeof(raw));

  // 前进 5 ms = 2,400,000 cycles @ 480 MHz
  HostSetTick(105U);
  HostAdvanceCycles(2400000U);
  VisionToGimbal sampled = {0};
  TEST_CHECK(VisionProtocolSampleCommand(&sampled, 0.015f));
  TEST_CHECK_NEAR(sampled.yaw, 0.5f + 2.0f * 0.005f + 0.5f * 10.0f * 2.5e-5f, 1e-4);
  TEST_CHECK_NEAR(VisionProtocolGetFireFrequency(&sampled, 20.0f), 12.0f, 1e-5);

  // 注入超出物理范围的 pitch (5.0 rad)，必须判为 invalid_frame
  rx_cmd.pitch = 5.0f;
  memcpy(raw, &rx_cmd, sizeof(raw));
  AppendCrc16(raw, (uint32_t)sizeof(raw));
  VisionProtocolFeedBytes(raw, (uint16_t)sizeof(raw));
  VisionProtocolGetStats(&stats);
  TEST_CHECK(stats.invalid_frame_count == 1U);

  // FLU IMU 欧拉角速度投影上行发送
  Quaternion q = EulerToQuaternion((Euler){.roll = 0.0f, .pitch = -0.3f, .yaw = 0.2f});
  float gyro[3] = {0.0f, -0.5f, 1.0f};
  VisionProtocolUpdateFromFluImu(1U, q, gyro, 25.0f, 7U);
  VisionProtocolTransmitGimbalState();
  VisionProtocolGetStats(&stats);
  TEST_CHECK(stats.tx_frame_count == 1U);
  TEST_CHECK(HostGetBasepri() == 0U);
}

static void TestSeriaLink(void)
{
  HostResetEnv();

  BspUartPort *u2 = BspUartInit(kBspUart2, &huart2, NULL, NULL);
  BspUartPort *u7 = BspUartInit(kBspUart7, &huart7, NULL, NULL);
  SeriaLink link;
  TEST_CHECK(!SeriaLinkInit(&link, u2, kSeriaDefaultBaudrate)); // 拒绝 RS485
  TEST_CHECK(SeriaLinkInit(&link, u7, kSeriaDefaultBaudrate));

  // 超长发送（> 512 B）必须提前拒绝且不得改写缓冲区头尾
  uint8_t oversized[600];
  memset(oversized, 0x33, sizeof(oversized));
  TEST_CHECK(!SeriaLinkSendFrame(&link, oversized, (uint16_t)sizeof(oversized)));
  TEST_CHECK(oversized[0] == 0x33U && oversized[1] == 0x33U);

  // 正常发包自动填帧头与 Modbus CRC16
  uint8_t tx_buf[16] = {0};
  tx_buf[2] = 0x77U;
  TEST_CHECK(SeriaLinkSendFrame(&link, tx_buf, (uint16_t)sizeof(tx_buf)));
  TEST_CHECK(tx_buf[0] == 0xAAU && tx_buf[1] == 0x55U);
  TEST_CHECK(CheckCrc16Modbus(tx_buf, sizeof(tx_buf)));

  // 喂入坏 CRC + 合法下行指令（通过 UART DMA 注入触发自动绑定回调）
  SeriaRxCommand cmd = {
      .head = {0xAAU, 0x55U},
      .cmd = (uint8_t)kSeriaCmdSetParam,
      .param_id = 0x03U,
      .value = 1.25f,
  };
  uint8_t raw[sizeof(SeriaRxCommand)];
  memcpy(raw, &cmd, sizeof(raw));
  AppendCrc16Modbus(raw, sizeof(raw));

  uint8_t bad[sizeof(SeriaRxCommand)];
  memcpy(bad, raw, sizeof(bad));
  bad[4] ^= 0xFFU;

  HostUartInjectRxBytes(&huart7, bad, (uint16_t)sizeof(bad), HAL_UART_RXEVENT_IDLE);
  HostUartInjectRxBytes(&huart7, raw, (uint16_t)sizeof(raw), HAL_UART_RXEVENT_IDLE);

  SeriaRxCommand out = {0};
  TEST_CHECK(SeriaLinkPollCommand(&link, &out));
  TEST_CHECK(out.cmd == (uint8_t)kSeriaCmdSetParam && out.param_id == 0x03U);
  TEST_CHECK_NEAR(out.value, 1.25f, 1e-6);

  SeriaLinkStats st = {0};
  SeriaLinkGetStats(&link, &st);
  TEST_CHECK(st.rx_frame_count == 1U && st.rx_crc_error_count == 1U && st.tx_frame_count == 1U);
  TEST_CHECK(HostGetBasepri() == 0U);
}

int main(void)
{
  TestRefereeProtocol();
  TestVisionProtocol();
  TestSeriaLink();
  printf("test_protocols passed.\n");
  return 0;
}
