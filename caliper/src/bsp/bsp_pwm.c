#include "bsp_pwm.h"

#include <math.h>
#include <stddef.h>

static bool BspPwmChannelValid(const BspPwmChannel *ch)
{
  return (ch != NULL && ch->htim != NULL && ch->htim->Instance != NULL);
}

bool BspPwmStart(const BspPwmChannel *ch)
{
  if (!BspPwmChannelValid(ch))
  {
    return false;
  }
  __HAL_TIM_SET_COMPARE(ch->htim, ch->channel, 0U);
  return HAL_TIM_PWM_Start(ch->htim, ch->channel) == HAL_OK;
}

void BspPwmStop(const BspPwmChannel *ch)
{
  if (!BspPwmChannelValid(ch))
  {
    return;
  }
  __HAL_TIM_SET_COMPARE(ch->htim, ch->channel, 0U);
  (void)HAL_TIM_PWM_Stop(ch->htim, ch->channel);
}

bool BspPwmSetDuty(const BspPwmChannel *ch, float duty_ratio)
{
  if (!BspPwmChannelValid(ch))
  {
    return false;
  }

  if (!isfinite(duty_ratio) || duty_ratio <= 0.0f)
  {
    __HAL_TIM_SET_COMPARE(ch->htim, ch->channel, 0U);
    return isfinite(duty_ratio);
  }

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(ch->htim);
  if (duty_ratio >= 1.0f)
  {
    // PWM Mode 1 下 CCR = ARR + 1 可消除每周期 1 tick 的掉零毛刺，实现真 100% 占空比
    __HAL_TIM_SET_COMPARE(ch->htim, ch->channel, arr + 1U);
    return true;
  }

  uint32_t ccr = (uint32_t)(((float)(arr + 1U) * duty_ratio) + 0.5f);
  if (ccr > arr)
  {
    ccr = arr;
  }
  __HAL_TIM_SET_COMPARE(ch->htim, ch->channel, ccr);
  return true;
}
