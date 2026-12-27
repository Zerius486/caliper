/**
 * @file bringup_zero_demo.c
 * @brief 标准单轴 DM 电机零位角与机械行程测算 Bring-up Demo（基于 app_seria_link）
 * @note
 * - 仅发送 0xFD 失能查询帧，绝不发 0xFC 使能 / MIT 力矩 / 0xFE 写零点帧。
 * - 默认必带 dm_err_code 遥测通道与 DM_ERR 状态位。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

#ifndef BRINGUP_CAN_HANDLE
#define BRINGUP_CAN_HANDLE hfdcan3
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

static const float kRadToDeg = 57.2957795130823208768f;

enum
{
  kDemoLoopPeriodMs = 20U,     // 50 Hz 查询与遥测
  kDemoZeroSampleTarget = 25U, // 零位均值采样帧数（约 0.5 s）
};

typedef enum
{
  kZeroStatusOnline = (1U << 0),
  kZeroStatusZeroSet = (1U << 1),
  kZeroStatusSampling = (1U << 2),
  kZeroStatusSweepOk = (1U << 3),
  kZeroStatusDirInv = (1U << 4),
  kZeroStatusDmErr = (1U << 5),
  kZeroStatusLinkLost = (1U << 6),
  kZeroStatusDisOnly = (1U << 7),
} BringupZeroStatusBit;

typedef enum
{
  kZeroActionSampleZero = 0x01U,
  kZeroActionResetSweep = 0x02U,
  kZeroActionToggleDir = 0x03U,
  kZeroActionClearZero = 0x04U,
} BringupZeroActionId;

#pragma pack(push, 1)

// 54 B 上行帧：2B head + 50B payload + 2B CRC16-Modbus LE（必带 dm_err_code）
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupZeroStatusBit
  float raw_rad;        // CH2: 原始协议角 (rad)
  float raw_deg;        // CH3: 原始协议角 (deg)
  float zero_angle;     // CH4: 折算后 zero_angle (rad)
  float rel_rad;        // CH5: 相对零位角 (rad)
  float rel_deg;        // CH6: 相对零位角 (deg)
  float travel_min;     // CH7: 行程下限 (rad)
  float travel_max;     // CH8: 行程上限 (rad)
  float omega;          // CH9: 角速度 (rad/s)
  float dm_err_code;    // CH10: DM 原始错误码 (0..15)
  float temp_max;       // CH11: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH12: 累计接收帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupZeroTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupZeroTelemetryFrame) == 54U,
               "BringupZeroTelemetryFrame must be 54 bytes");

static DmMotor s_motor;
static SeriaLink s_link;
static volatile uint32_t s_rx_count = 0U;

static uint32_t s_last_rx_seen = 0U;
static bool s_ever_online = false;
static bool s_dir_inverted = false;

static bool s_zero_set = false;
static float s_zero_raw_rad = 0.0f;
static bool s_zero_sampling = false;
static uint32_t s_zero_sample_count = 0U;
static double s_zero_sample_sum = 0.0;

static bool s_sweep_inited = false;
static float s_raw_rel_min = 0.0f;
static float s_raw_rel_max = 0.0f;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupZero",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

static float SanitizeFloat(float v)
{
  return isfinite(v) ? v : 0.0f;
}

static void ZeroCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != BRINGUP_MOTOR_RX_ID || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_motor, rx_buffer);
  s_rx_count++;
}

static void ZeroUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void BringupZeroTask(void *argument)
{
  (void)argument;
  uint8_t tx_data[8];

  PeripheralManagerInit();
  DmMotorInit(&s_motor, BRINGUP_MOTOR_TYPE, kDmMotorModeMit,
              BRINGUP_MOTOR_TX_ID, BRINGUP_MOTOR_RX_ID);
  DmMotorSetDirection(&s_motor, 1);
  (void)PeripheralManagerRegister(&s_motor.guard, false);

  FdcanInit(&BRINGUP_CAN_HANDLE, ZeroCanRxCallback);
  (void)SeriaLinkInit(&s_link, &BRINGUP_UART_HANDLE, BRINGUP_BAUDRATE,
                      ZeroUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    // 纯 0xFD 失能查询：零输出、不写零点 Flash
    DmMotorPackDisable(&s_motor, tx_data);
    (void)FdcanTransmit(&BRINGUP_CAN_HANDLE, tx_data, 8U, BRINGUP_MOTOR_TX_ID);

    uint32_t rx_now = s_rx_count;
    bool has_new_rx = (rx_now != s_last_rx_seen);
    s_last_rx_seen = rx_now;

    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_motor, &snap);
    bool online = PeripheralIsOnline(&s_motor.guard) &&
                  snap.angle_initialized && (rx_now > 0U);
    bool dm_err = (snap.guard_state == kPeripheralStateFault) ||
                  (rx_now > 0U && DmMotorErrorIsFault(snap.error_code));

    if (online)
    {
      s_ever_online = true;
      if (s_zero_sampling && has_new_rx && isfinite(snap.raw_angle))
      {
        s_zero_sample_sum += (double)snap.raw_angle;
        s_zero_sample_count++;
        if (s_zero_sample_count >= kDemoZeroSampleTarget)
        {
          s_zero_raw_rad = (float)(s_zero_sample_sum /
                                   (double)s_zero_sample_count);
          s_zero_set = true;
          s_zero_sampling = false;
          s_raw_rel_min = 0.0f;
          s_raw_rel_max = 0.0f;
          s_sweep_inited = true;
        }
      }

      float raw_rel = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
      if (isfinite(raw_rel))
      {
        if (!s_sweep_inited)
        {
          s_raw_rel_min = raw_rel;
          s_raw_rel_max = raw_rel;
          s_sweep_inited = true;
        }
        else
        {
          if (raw_rel < s_raw_rel_min)
          {
            s_raw_rel_min = raw_rel;
          }
          if (raw_rel > s_raw_rel_max)
          {
            s_raw_rel_max = raw_rel;
          }
        }
      }
    }

    SeriaRxCommand cmd;
    while (SeriaLinkPollCommand(&s_link, &cmd))
    {
      if (cmd.cmd != (uint8_t)kSeriaCmdAction)
      {
        continue;
      }
      switch ((BringupZeroActionId)cmd.param_id)
      {
      case kZeroActionSampleZero:
        if (online)
        {
          s_zero_sampling = true;
          s_zero_sample_count = 0U;
          s_zero_sample_sum = 0.0;
        }
        break;
      case kZeroActionResetSweep:
        if (online && isfinite(snap.raw_angle))
        {
          float raw_rel = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
          s_raw_rel_min = raw_rel;
          s_raw_rel_max = raw_rel;
          s_sweep_inited = true;
        }
        else
        {
          s_raw_rel_min = 0.0f;
          s_raw_rel_max = 0.0f;
          s_sweep_inited = false;
        }
        break;
      case kZeroActionToggleDir:
        s_dir_inverted = !s_dir_inverted;
        break;
      case kZeroActionClearZero:
        s_zero_sampling = false;
        s_zero_sample_count = 0U;
        s_zero_sample_sum = 0.0;
        s_zero_set = false;
        s_zero_raw_rad = 0.0f;
        s_raw_rel_min = 0.0f;
        s_raw_rel_max = 0.0f;
        s_sweep_inited = false;
        break;
      default:
        break;
      }
    }

    uint16_t status = (uint16_t)kZeroStatusDisOnly;
    if (online)
    {
      status |= (uint16_t)kZeroStatusOnline;
    }
    if (s_zero_set)
    {
      status |= (uint16_t)kZeroStatusZeroSet;
    }
    if (s_zero_sampling)
    {
      status |= (uint16_t)kZeroStatusSampling;
    }
    if (s_sweep_inited)
    {
      status |= (uint16_t)kZeroStatusSweepOk;
    }
    if (s_dir_inverted)
    {
      status |= (uint16_t)kZeroStatusDirInv;
    }
    if (dm_err)
    {
      status |= (uint16_t)kZeroStatusDmErr;
    }
    if (s_ever_online && !online)
    {
      status |= (uint16_t)kZeroStatusLinkLost;
    }

    float dir_sign = s_dir_inverted ? -1.0f : 1.0f;
    float zero_raw = s_zero_set ? s_zero_raw_rad : 0.0f;
    float raw_rad = online ? snap.raw_angle : 0.0f;
    float rel_rad = online ? (dir_sign * (raw_rad - zero_raw)) : 0.0f;
    float travel_min =
        s_sweep_inited ? (s_dir_inverted ? -s_raw_rel_max : s_raw_rel_min)
                       : 0.0f;
    float travel_max =
        s_sweep_inited ? (s_dir_inverted ? -s_raw_rel_min : s_raw_rel_max)
                       : 0.0f;
    float temp_max =
        (rx_now > 0U) ? fmaxf(snap.temperature_mos, snap.temperature_rotor)
                      : 0.0f;

    BringupZeroTelemetryFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.t_ms = now_ms;
    frame.status_bits = status;
    frame.raw_rad = SanitizeFloat(raw_rad);
    frame.raw_deg = SanitizeFloat(raw_rad * kRadToDeg);
    frame.zero_angle = SanitizeFloat(dir_sign * zero_raw);
    frame.rel_rad = SanitizeFloat(rel_rad);
    frame.rel_deg = SanitizeFloat(rel_rad * kRadToDeg);
    frame.travel_min = SanitizeFloat(travel_min);
    frame.travel_max = SanitizeFloat(travel_max);
    frame.omega = SanitizeFloat(online ? (dir_sign * snap.omega) : 0.0f);
    frame.dm_err_code = (rx_now > 0U) ? (float)snap.error_code : 0.0f;
    frame.temp_max = SanitizeFloat(temp_max);
    frame.rx_count = rx_now;

    (void)SeriaLinkSendFrame(&s_link, (uint8_t *)&frame,
                             (uint16_t)sizeof(frame));
    osDelay(kDemoLoopPeriodMs);
  }
}

void board_init(void)
{
  board_core_init();
  board_gpio_init();
  BRINGUP_BOARD_CAN_INIT();
  BRINGUP_BOARD_UART_INIT();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupZeroTask, NULL, &s_task_attr);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
