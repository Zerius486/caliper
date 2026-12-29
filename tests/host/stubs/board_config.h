#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define USER_KEY_Pin GPIO_PIN_15
#define USER_KEY_GPIO_Port GPIOA
#define BMI088_ACCEL_CS_Pin GPIO_PIN_0
#define BMI088_ACCEL_CS_GPIO_Port GPIOC
#define POWER_OUT2_EN_Pin GPIO_PIN_13
#define POWER_OUT2_EN_GPIO_Port GPIOC
#define POWER_OUT1_EN_Pin GPIO_PIN_14
#define POWER_OUT1_EN_GPIO_Port GPIOC
#define POWER_5V_EN_Pin GPIO_PIN_15
#define POWER_5V_EN_GPIO_Port GPIOC
#define BMI088_GYRO_CS_Pin GPIO_PIN_3
#define BMI088_GYRO_CS_GPIO_Port GPIOC
#define BMI088_ACCEL_INT_Pin GPIO_PIN_10
#define BMI088_ACCEL_INT_GPIO_Port GPIOE
#define BMI088_GYRO_INT_Pin GPIO_PIN_12
#define BMI088_GYRO_INT_GPIO_Port GPIOE

  extern UART_HandleTypeDef huart1;
  extern UART_HandleTypeDef huart2;
  extern UART_HandleTypeDef huart3;
  extern UART_HandleTypeDef huart5;
  extern UART_HandleTypeDef huart7;
  extern UART_HandleTypeDef huart10;
  extern SPI_HandleTypeDef hspi2;
  extern TIM_HandleTypeDef htim3;
  extern FDCAN_HandleTypeDef hfdcan1;
  extern FDCAN_HandleTypeDef hfdcan2;
  extern FDCAN_HandleTypeDef hfdcan3;

#ifdef __cplusplus
}
#endif

#endif // BOARD_CONFIG_H
