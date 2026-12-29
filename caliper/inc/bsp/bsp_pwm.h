/**
 * @file bsp_pwm.h
 * @brief 轻量化定时器 PWM 通道封装（支持真 100% 占空比与 NaN 防护）
 */

#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief PWM 通道句柄（零全局表开销）
 */
  typedef struct
  {
    TIM_HandleTypeDef *htim;
    uint32_t channel;
  } BspPwmChannel;

  /**
 * @brief 启动 PWM 通道输出并将初始占空比置 0
 */
  bool BspPwmStart(const BspPwmChannel *ch);

  /**
 * @brief 停止 PWM 通道输出并将比较值清零
 */
  void BspPwmStop(const BspPwmChannel *ch);

  /**
 * @brief 设置 PWM 占空比 [0.0, 1.0]（NaN/Inf 强制归零，1.0 写 ARR+1 实现无毛刺满占空）
 */
  bool BspPwmSetDuty(const BspPwmChannel *ch, float duty_ratio);

#ifdef __cplusplus
}
#endif

#endif // BSP_PWM_H
