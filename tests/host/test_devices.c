#include "alg_conversion.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "bsp_spi.h"
#include "bsp_uart.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"
#include "dev_lk_motor.h"
#include "dev_peripheral.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

static void BuildDmRxFrame(uint8_t out[8], uint8_t motor_id, uint8_t err, uint16_t p_raw,
                           uint16_t v_raw, uint16_t t_raw, int8_t t_mos, int8_t t_rotor)
{
  out[0] = (uint8_t)(((err & 0x0FU) << 4U) | (motor_id & 0x0FU));
  out[1] = (uint8_t)(p_raw >> 8U);
  out[2] = (uint8_t)(p_raw & 0xFFU);
  out[3] = (uint8_t)(v_raw >> 4U);
  out[4] = (uint8_t)(((v_raw & 0x0FU) << 4U) | ((t_raw >> 8U) & 0x0FU));
  out[5] = (uint8_t)(t_raw & 0xFFU);
  out[6] = (uint8_t)t_mos;
  out[7] = (uint8_t)t_rotor;
}

static void TestDmMotor(void)
{
  HostResetEnv();
  PeripheralManagerReset();

  // 校验全部 5 款电机预设存在且合法
  const DmMotorType types[5] = {kDmMotorTypeJ4310, kDmMotorTypeJ4340, kDmMotorTypeJ6248P,
                                kDmMotorTypeJ8009P, kDmMotorTypeJ10010L};
  for (int i = 0; i < 5; ++i)
  {
    DmMotorLimits lim = {0};
    TEST_CHECK(DmMotorGetDefaultLimits(types[i], &lim));
    TEST_CHECK(lim.position_max > 0.0f && lim.velocity_max > 0.0f && lim.torque_max > 0.0f);
  }

  // 故障码覆盖 0x02..0x07（编码器/识别故障）与 >=0x08，仅 0x00/0x01 为正常
  TEST_CHECK(!DmMotorErrorIsFault(0x00U));
  TEST_CHECK(!DmMotorErrorIsFault(0x01U));
  for (uint8_t err = 0x02U; err <= 0x0FU; ++err)
  {
    TEST_CHECK(DmMotorErrorIsFault(err));
  }

  BspFdcanBus *bus = BspFdcanInit(kBspFdcan1, &hfdcan1);
  TEST_CHECK(bus != NULL);

  DmMotor motor = {0};
  DmMotorConfig cfg = {
      .name = "pitch_dm",
      .bus = bus,
      .type = kDmMotorTypeJ4310,
      .mode = kDmMotorModeMit,
      .tx_id = 0x02U,
      .master_id = 0x12U,
      .direction = 1,
      .timeout_ms = 50U,
      .limits = NULL,
  };
  TEST_CHECK(DmMotorInit(&motor, &cfg));
  TEST_CHECK(DmMotorTxId(&motor) == 0x02U);

  // 通过总线注入一帧失能态回帧（ERR == 0x00）
  uint8_t rx[8];
  BuildDmRxFrame(rx, 0x02U, 0x00U, 32768U, 2048U, 2048U, 30, 35);
  HostSetTick(10U);
  TEST_CHECK(HostFdcanPushRx(&hfdcan1, 0x12U, rx, 8U));
  HostFdcanFireRxIrq(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);

  MotorFeedback fb = {0};
  TEST_CHECK(DmMotorGetFeedback(&motor, &fb));
  TEST_CHECK(fb.angle_initialized && fb.rx_count == 1U);
  TEST_CHECK(fb.guard_state == kPeripheralStateDisabled);
  TEST_CHECK(!fb.is_enabled);

  // 下发 RequestEnable 发送 0xFC，但在未收到 ERR==0x01 回帧前绝不能假定 Enabled
  HostFdcanClearTx();
  TEST_CHECK(DmMotorRequestEnable(&motor));
  TEST_CHECK(!PeripheralIsEnabled(&motor.guard));
  HostCanFrame tx_f = {0};
  TEST_CHECK(HostFdcanPopTx(&tx_f) && tx_f.std_id == 0x02U && tx_f.data[7] == 0xFCU);

  // 收到 ERR==0x01 回帧后守护确认进入 Enabled
  BuildDmRxFrame(rx, 0x02U, 0x01U, 60000U, 2048U, 2048U, 31, 36);
  HostSetTick(12U);
  TEST_CHECK(HostFdcanPushRx(&hfdcan1, 0x12U, rx, 8U));
  HostFdcanFireRxIrq(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  TEST_CHECK(PeripheralIsEnabled(&motor.guard));

  // 跨 +PMAX -> -PMAX 多圈连续角展开验证
  BuildDmRxFrame(rx, 0x02U, 0x01U, 5000U, 2048U, 2048U, 31, 36);
  HostSetTick(13U);
  TEST_CHECK(HostFdcanPushRx(&hfdcan1, 0x12U, rx, 8U));
  HostFdcanFireRxIrq(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  TEST_CHECK(DmMotorGetFeedback(&motor, &fb));
  TEST_CHECK(fb.continuous_angle_rad > (double)motor.limits.position_max);

  // MIT 零力矩四舍五入编码无 0.5 LSB 零偏（t_u == 2048 -> 0x800）
  HostFdcanClearTx();
  TEST_CHECK(DmMotorSendMit(&motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
  TEST_CHECK(HostFdcanPopTx(&tx_f));
  uint16_t t_raw = (uint16_t)(((uint16_t)(tx_f.data[6] & 0x0FU) << 8U) | tx_f.data[7]);
  TEST_CHECK(t_raw == 2048U);

  // 注入 0x05 编码器故障，验证进入 Fault 且强制 MIT 发送零力矩
  BuildDmRxFrame(rx, 0x02U, 0x05U, 32768U, 2048U, 2048U, 31, 36);
  HostSetTick(14U);
  TEST_CHECK(HostFdcanPushRx(&hfdcan1, 0x12U, rx, 8U));
  HostFdcanFireRxIrq(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  TEST_CHECK(PeripheralIsFault(&motor.guard));
  HostFdcanClearTx();
  TEST_CHECK(DmMotorSendMit(&motor, 1.0f, 1.0f, 10.0f, 1.0f, 5.0f));
  TEST_CHECK(HostFdcanPopTx(&tx_f));
  uint16_t t_fault = (uint16_t)(((uint16_t)(tx_f.data[6] & 0x0FU) << 8U) | tx_f.data[7]);
  TEST_CHECK(t_fault == 2048U); // 故障态强发零力矩

  DmMotorDeinit(&motor);
  TEST_CHECK(HostGetBasepri() == 0U);
}

static void TestDjiAndLkMotors(void)
{
  HostResetEnv();
  PeripheralManagerReset();

  BspFdcanBus *bus = BspFdcanInit(kBspFdcan2, &hfdcan2);
  TEST_CHECK(bus != NULL);

  DjiMotor m1 = {0};
  DjiMotor m2 = {0};
  DjiMotorConfig c1 = {
      .name = "wheel1", .bus = bus, .type = kDjiMotorTypeM3508, .motor_id = 1U, .direction = 1};
  DjiMotorConfig c2 = {
      .name = "wheel2", .bus = bus, .type = kDjiMotorTypeM3508, .motor_id = 2U, .direction = -1};
  TEST_CHECK(DjiMotorInit(&m1, &c1));
  TEST_CHECK(DjiMotorInit(&m2, &c2));

  // 模拟编码器跨越 8191 -> 100 多圈展开
  uint8_t dji_rx[8] = {0x1F, 0xF0, 0x00, 0x64, 0x01, 0x00, 40U, 0U}; // enc=8176, rpm=100
  HostSetTick(10U);
  TEST_CHECK(HostFdcanPushRx(&hfdcan2, 0x201U, dji_rx, 8U));
  HostFdcanFireRxIrq(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);

  dji_rx[0] = 0x00;
  dji_rx[1] = 0x64; // enc=100
  HostSetTick(11U);
  TEST_CHECK(HostFdcanPushRx(&hfdcan2, 0x201U, dji_rx, 8U));
  HostFdcanFireRxIrq(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);

  MotorFeedback fb1 = {0};
  TEST_CHECK(DjiMotorGetFeedback(&m1, &fb1));
  TEST_CHECK(fb1.continuous_angle_rad > (double)ALG_TWO_PI_F);

  // 仅使能 m1，m2 离线：群发 0x200 中槽位 0 非零、槽位 1 必须为 0
  TEST_CHECK(DjiMotorEnable(&m1));
  TEST_CHECK(DjiMotorSetCurrent(&m1, 10.0f));
  TEST_CHECK(!DjiMotorSetCurrent(&m2, 10.0f)); // 离线拒设

  DjiMotor *group[2] = {&m1, &m2};
  HostFdcanClearTx();
  TEST_CHECK(DjiMotorGroupTransmit(bus, 0x200U, group, 2U));
  HostCanFrame tx_f = {0};
  TEST_CHECK(HostFdcanPopTx(&tx_f) && tx_f.std_id == 0x200U);
  int16_t raw0 = (int16_t)(((uint16_t)tx_f.data[0] << 8U) | tx_f.data[1]);
  int16_t raw1 = (int16_t)(((uint16_t)tx_f.data[2] << 8U) | tx_f.data[3]);
  TEST_CHECK(raw0 > 8000 && raw1 == 0);

  // LK 电机：校验非法命令码绝不喂狗，且 0x9A 错误标志触发 Fault
  LkMotor lk = {0};
  LkMotorConfig lcfg = {.name = "lk1", .bus = bus, .motor_id = 1U, .direction = 1};
  TEST_CHECK(LkMotorInit(&lk, &lcfg));

  uint8_t bad_cmd[8] = {0xFFU, 0, 0, 0, 0, 0, 0, 0};
  LkMotorProcessFrame(&lk, bad_cmd, 20U);
  TEST_CHECK(!PeripheralIsOnline(&lk.guard)); // 非法命令码不得喂狗

  uint8_t lk_ok[8] = {0xA1U, 35U, 0x10, 0x00, 0x00, 0x00, 0x00, 0x40};
  LkMotorProcessFrame(&lk, lk_ok, 21U);
  TEST_CHECK(PeripheralIsOnline(&lk.guard));
  TEST_CHECK(LkMotorEnable(&lk));
  TEST_CHECK(LkMotorSetCurrentUnits(&lk, 500));

  uint8_t lk_err[8] = {0x9AU, 40U, 0, 0, 0, 0, 0, 0x08U}; // 过温故障标志
  LkMotorProcessFrame(&lk, lk_err, 22U);
  TEST_CHECK(PeripheralIsFault(&lk.guard));
  LkMotor *lk_grp[1] = {&lk};
  uint8_t lk_tx[8] = {0xFF};
  TEST_CHECK(LkMotorPackGroup(lk_grp, 1U, lk_tx));
  TEST_CHECK(lk_tx[0] == 0U && lk_tx[1] == 0U); // Fault 态强制打包为 0

  DjiMotorDeinit(&m1);
  DjiMotorDeinit(&m2);
  LkMotorDeinit(&lk);
  TEST_CHECK(HostGetBasepri() == 0U);
}

typedef struct
{
  uint8_t accel_regs[128];
  uint8_t gyro_regs[128];
} MockBmi088Chip;

static void MockBmi088Spi(const uint8_t *tx, uint8_t *rx, uint16_t len, void *ctx)
{
  MockBmi088Chip *chip = (MockBmi088Chip *)ctx;
  bool is_accel = ((GPIOC->ODR & BMI088_ACCEL_CS_Pin) == 0U);
  uint8_t reg = (uint8_t)(tx[0] & 0x7FU);
  bool is_read = ((tx[0] & 0x80U) != 0U);

  if (is_accel)
  {
    if (is_read)
    {
      // Accel SPI 读含 1 字节 dummy byte，数据从 rx[2] 开始
      for (uint16_t i = 2U; i < len; ++i)
      {
        uint8_t addr = (uint8_t)((reg + (i - 2U)) & 0x7FU);
        rx[i] = chip->accel_regs[addr];
      }
    }
    else if (len >= 2U)
    {
      chip->accel_regs[reg] = tx[1];
    }
  }
  else
  {
    if (is_read)
    {
      for (uint16_t i = 1U; i < len; ++i)
      {
        uint8_t addr = (uint8_t)((reg + (i - 1U)) & 0x7FU);
        rx[i] = chip->gyro_regs[addr];
      }
    }
    else if (len >= 2U)
    {
      chip->gyro_regs[reg] = tx[1];
    }
  }
}

static void TestBmi088AndDt7(void)
{
  HostResetEnv();
  PeripheralManagerReset();

  // 1. BMI088 寄存器配置自检 + 0x80 无效温度过滤 + 连续错误迟滞与自动恢复 + 加热器单边防饱和
  MockBmi088Chip chip = {0};
  chip.accel_regs[0x00U] = 0x1EU; // ACC_CHIP_ID
  chip.gyro_regs[0x00U] = 0x0FU;  // GYRO_CHIP_ID
  // 静止水平 1g 在 +Z (6g 量程下 1g ≈ 5461 = 0x1555)
  chip.accel_regs[0x12U] = 0x00U;
  chip.accel_regs[0x13U] = 0x00U;
  chip.accel_regs[0x14U] = 0x00U;
  chip.accel_regs[0x15U] = 0x00U;
  chip.accel_regs[0x16U] = 0x55U;
  chip.accel_regs[0x17U] = 0x15U;
  // 先注入无效温度 MSB == 0x80
  chip.accel_regs[0x22U] = 0x80U;
  chip.accel_regs[0x23U] = 0x00U;

  TEST_CHECK(BspSpiInit(&hspi2));
  HostSpiSetMock(MockBmi088Spi, &chip);
  HostSpiSetAsyncMode(false);

  Bmi088Config bcfg;
  Bmi088ConfigInit(&bcfg);
  bcfg.hspi = &hspi2;
  bcfg.accel_cs = (BspGpioPin){.port = BMI088_ACCEL_CS_GPIO_Port, .pin = BMI088_ACCEL_CS_Pin};
  bcfg.gyro_cs = (BspGpioPin){.port = BMI088_GYRO_CS_GPIO_Port, .pin = BMI088_GYRO_CS_Pin};
  bcfg.temp_read_divider = 1U;
  bcfg.fault_threshold = 3U;
  bcfg.heater_pwm = (BspPwmChannel){.htim = &htim3, .channel = TIM_CHANNEL_4};
  bcfg.heater_target_c = 45.0f;

  Bmi088Sensor imu = {0};
  TEST_CHECK(Bmi088Init(&imu, &bcfg) == kBmi088Ok);
  TEST_CHECK(Bmi088PollSyncRead(&imu) == kBmi088Ok);

  Bmi088Sample samp = {0};
  TEST_CHECK(Bmi088GetSample(&imu, &samp));
  TEST_CHECK_NEAR(samp.accel_mps2[2], 9.80665f, 0.05);
  TEST_CHECK(!samp.temp_valid); // 0x80 无效温度必须被丢弃，加热输出保持 0
  TEST_CHECK(Bmi088ServiceHeater(&imu) == 0.0f);

  // 注入有效温度 35 °C（raw = (35-23)/0.125 = 96 -> MSB = 96>>3 = 12, LSB = 0）
  chip.accel_regs[0x22U] = 12U;
  chip.accel_regs[0x23U] = 0U;
  TEST_CHECK(Bmi088TriggerAsyncRead(&imu));
  TEST_CHECK(Bmi088GetSample(&imu, &samp));
  TEST_CHECK(samp.temp_valid);
  TEST_CHECK_NEAR(samp.temperature_c, 35.0f, 0.2);
  TEST_CHECK(Bmi088ServiceHeater(&imu) > 0.0f);

  // 2. DT7 18B 跨包分片重组 + mouse.l/r > 1 拦截 + key_mask
  BspUartPort *u5 = BspUartInit(kBspUart5, &huart5, NULL, NULL);
  TEST_CHECK(u5 != NULL);
  Dt7Receiver rc = {0};
  Dt7Config dcfg = {.name = "dt7", .uart = u5, .timeout_ms = 100U};
  TEST_CHECK(Dt7Init(&rc, &dcfg));

  // 构造一帧合法 18B DT7 数据（ch0..ch3 = 1024 中位, sw1=3, sw2=1, key_mask=kDt7KeyW|kDt7KeyShift）
  uint8_t dt7_frame[18] = {0};
  uint16_t c0 = 1024U, c1 = 1024U, c2 = 1024U, c3 = 1024U, wh = 1024U;
  dt7_frame[0] = (uint8_t)(c0 & 0xFFU);
  dt7_frame[1] = (uint8_t)(((c0 >> 8U) & 0x07U) | ((c1 & 0x1FU) << 3U));
  dt7_frame[2] = (uint8_t)(((c1 >> 5U) & 0x3FU) | ((c2 & 0x03U) << 6U));
  dt7_frame[3] = (uint8_t)((c2 >> 2U) & 0xFFU);
  dt7_frame[4] = (uint8_t)(((c2 >> 10U) & 0x01U) | ((c3 & 0x7FU) << 1U));
  dt7_frame[5] = (uint8_t)(((c3 >> 7U) & 0x0FU) | (kDt7SwDown << 4U) | (kDt7SwUp << 6U));
  dt7_frame[12] = 1U; // mouse.l = 1
  dt7_frame[13] = 0U; // mouse.r = 0
  uint16_t keys = (uint16_t)(kDt7KeyW | kDt7KeyShift);
  dt7_frame[14] = (uint8_t)(keys & 0xFFU);
  dt7_frame[15] = (uint8_t)(keys >> 8U);
  dt7_frame[16] = (uint8_t)(wh & 0xFFU);
  dt7_frame[17] = (uint8_t)(wh >> 8U);

  // 拆分为 7 B + 11 B 模拟 Circular DMA HT/TC 边界截断
  HostSetTick(100U);
  Dt7FeedBytes(&rc, dt7_frame, 7U, 100U);
  Dt7Snapshot dsnap = {0};
  TEST_CHECK(Dt7GetSnapshot(&rc, &dsnap) && dsnap.frame_count == 0U);
  Dt7FeedBytes(&rc, &dt7_frame[7], 11U, 101U);
  TEST_CHECK(Dt7GetSnapshot(&rc, &dsnap) && dsnap.frame_count == 1U);
  TEST_CHECK(dsnap.rocker.ch0 == 0 && dsnap.rocker.sw1 == kDt7SwUp &&
             dsnap.rocker.sw2 == kDt7SwDown);
  TEST_CHECK(Dt7KeyPressed(&dsnap, kDt7KeyW) && Dt7KeyPressed(&dsnap, kDt7KeyShift));

  // 注入 mouse.l == 2 非法脏帧，必须拦截不计数
  dt7_frame[12] = 2U;
  Dt7FeedBytes(&rc, dt7_frame, 18U, 115U);
  TEST_CHECK(Dt7GetSnapshot(&rc, &dsnap) && dsnap.frame_count == 1U);
  TEST_CHECK(HostGetBasepri() == 0U);
}

int main(void)
{
  TestDmMotor();
  TestDjiAndLkMotors();
  TestBmi088AndDt7();
  printf("test_devices passed.\n");
  return 0;
}
