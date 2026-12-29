#include "app_config.h"

#include <stddef.h>

#include "app_protocol.h"
#include "app_referee.h"
#include "board_config.h"
#include "bsp_spi.h"
#include "dev_peripheral.h"

const AppRobotConfig g_app_robot_config = {
    .board_role = kAppBoardSingle,
    .chassis_source = kAppControlRemote,
    .gimbal_source = kAppControlRemote,
    .shoot_source = kAppControlRemote,
};

const AppTaskConfig g_app_task_config = {
    .supervisor_period_ms = 5U,
    .gimbal_period_ms = 1U,
    .chassis_period_ms = 1U,
    .shoot_period_ms = 1U,
    .comm_max_wait_ms = 10U,
    .iwdg_timeout_ms = 500U,
    .heartbeat_timeout_ms = 100U,
};

const AppCommunicationConfig g_app_communication_config = {
    .enable_remote = false,
    .remote_uart_id = kBspUart5,
    .enable_referee = false,
    .referee_uart_id = kBspUart1,
    .enable_seria = false,
    .seria_uart_id = kBspUart7,
    .enable_vision = true,
    .vision_uart_id = kBspUart10,
    .enable_board_link = false,
    .board_link_can_id = kBspFdcan3,
};

const AppChassisConfig g_app_chassis_config = {
    .type = kSteerWheel,
    .params = {0.0f, 0.0f},
    .wheel_radius = 0.0f,
    .max_speed = 0.0f,
    .max_omega = 0.0f,
    .has_supercap = false,
};

const AppGimbalConfig g_app_gimbal_config = {
    .yaw_min = 0.0f,
    .yaw_max = 0.0f,
    .pitch_min = 0.0f,
    .pitch_max = 0.0f,
};

const AppShootConfig g_app_shoot_config = {
    .friction_omega = 0.0f,
    .feed_angle = 0.0f,
    .max_frequency = 0.0f,
};

static UART_HandleTypeDef *AppResolveUartHandle(BspUartId id)
{
  switch (id)
  {
  case kBspUart1:
    return &huart1;
  case kBspUart2:
    return &huart2;
  case kBspUart3:
    return &huart3;
  case kBspUart5:
    return &huart5;
  case kBspUart7:
    return &huart7;
  case kBspUart10:
    return &huart10;
  default:
    return NULL;
  }
}

static FDCAN_HandleTypeDef *AppResolveFdcanHandle(BspFdcanId id)
{
  switch (id)
  {
  case kBspFdcan1:
    return &hfdcan1;
  case kBspFdcan2:
    return &hfdcan2;
  case kBspFdcan3:
    return &hfdcan3;
  default:
    return NULL;
  }
}

void AppConfigInit(void)
{
  PeripheralManagerInit();
  (void)BspSpiInit(&hspi2);

  if (g_app_communication_config.enable_vision)
  {
    UART_HandleTypeDef *huart = AppResolveUartHandle(g_app_communication_config.vision_uart_id);
    BspUartPort *port = BspUartInit(g_app_communication_config.vision_uart_id, huart, NULL, NULL);
    (void)VisionProtocolInit(port);
  }
  else
  {
    (void)VisionProtocolInit(NULL);
  }

  if (g_app_communication_config.enable_referee)
  {
    UART_HandleTypeDef *huart = AppResolveUartHandle(g_app_communication_config.referee_uart_id);
    BspUartPort *port = BspUartInit(g_app_communication_config.referee_uart_id, huart, NULL, NULL);
    (void)RefereeInit(&g_referee, port, port);
  }

  if (g_app_communication_config.enable_board_link)
  {
    FDCAN_HandleTypeDef *hfdcan =
        AppResolveFdcanHandle(g_app_communication_config.board_link_can_id);
    (void)BspFdcanInit(g_app_communication_config.board_link_can_id, hfdcan);
  }
}
