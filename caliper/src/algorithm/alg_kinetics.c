#include "alg_kinetics.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

static const float kHalfSqrt2 = 0.7071067811865475244f;

static bool ChassisTypeValid(ChassisType type)
{
  return type == kOmniWheel || type == kMecanumWheel || type == kSteerWheel;
}

static bool Array4Finite(const float arr[4])
{
  return arr != NULL && isfinite(arr[0]) && isfinite(arr[1]) && isfinite(arr[2]) &&
         isfinite(arr[3]);
}

bool ChassisInit(Chassis *chassis, ChassisType type)
{
  if (chassis == NULL || !ChassisTypeValid(type))
  {
    return false;
  }
  memset(chassis, 0, sizeof(*chassis));
  chassis->type = type;
  return true;
}

bool ChassisSetParams(Chassis *chassis, float lx, float ly)
{
  if (chassis == NULL || !isfinite(lx) || !isfinite(ly) || !(lx > 0.0f) || !(ly > 0.0f))
  {
    return false;
  }
  chassis->params.lx = lx;
  chassis->params.ly = ly;
  return true;
}

bool ChassisSetVelocity(Chassis *chassis, float vx, float vy, float omega)
{
  if (chassis == NULL || !isfinite(vx) || !isfinite(vy) || !isfinite(omega))
  {
    return false;
  }
  chassis->velocity.vx = vx;
  chassis->velocity.vy = vy;
  chassis->velocity.omega = omega;
  return true;
}

bool ChassisSetWheelAngleFeedback(Chassis *chassis, const float angle[4])
{
  if (chassis == NULL || !Array4Finite(angle))
  {
    return false;
  }
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    chassis->wheel_angle_feedback[i] = angle[i];
  }
  chassis->has_wheel_angle_feedback = true;
  return true;
}

void ChassisUpdateState(Chassis *chassis)
{
  if (chassis == NULL || !isfinite(chassis->velocity.vx) || !isfinite(chassis->velocity.vy) ||
      !isfinite(chassis->velocity.omega) || !isfinite(chassis->params.lx) ||
      !isfinite(chassis->params.ly))
  {
    return;
  }

  switch (chassis->type)
  {
  case kSteerWheel:
  {
    float omega_ly = chassis->velocity.omega * chassis->params.ly;
    float omega_lx = chassis->velocity.omega * chassis->params.lx;
    float vx[4] = {
        chassis->velocity.vx - omega_ly,
        chassis->velocity.vx - omega_ly,
        chassis->velocity.vx + omega_ly,
        chassis->velocity.vx + omega_ly,
    };
    float vy[4] = {
        chassis->velocity.vy + omega_lx,
        chassis->velocity.vy - omega_lx,
        chassis->velocity.vy - omega_lx,
        chassis->velocity.vy + omega_lx,
    };
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      float speed = sqrtf(vx[i] * vx[i] + vy[i] * vy[i]);
      if (!isfinite(speed))
      {
        speed = 0.0f;
      }
      chassis->state.wheel_speed[i] = speed;
      if (speed > kSteerWheelSpeedEpsilon)
      {
        float wheel_angle = atan2f(vy[i], vx[i]);
        float ref_angle = chassis->has_wheel_angle_feedback ? chassis->wheel_angle_feedback[i]
                                                            : chassis->state.wheel_angle[i];
        float err = MathWrapPi(wheel_angle - ref_angle);
        if (fabsf(err) > ALG_HALF_PI_F)
        {
          chassis->state.wheel_speed[i] = -speed;
          wheel_angle = MathWrapPi(wheel_angle + ALG_PI_F);
        }
        chassis->state.wheel_angle[i] = wheel_angle;
      }
    }
    break;
  }
  case kMecanumWheel:
  {
    float rot = chassis->velocity.omega * (chassis->params.lx + chassis->params.ly);
    chassis->state.wheel_speed[0] = chassis->velocity.vx - chassis->velocity.vy - rot;
    chassis->state.wheel_speed[1] = chassis->velocity.vx + chassis->velocity.vy - rot;
    chassis->state.wheel_speed[2] = chassis->velocity.vx - chassis->velocity.vy + rot;
    chassis->state.wheel_speed[3] = chassis->velocity.vx + chassis->velocity.vy + rot;
    break;
  }
  case kOmniWheel:
  {
    float rot = kHalfSqrt2 * chassis->velocity.omega * (chassis->params.lx + chassis->params.ly);
    float vx_proj = kHalfSqrt2 * chassis->velocity.vx;
    float vy_proj = kHalfSqrt2 * chassis->velocity.vy;
    chassis->state.wheel_speed[0] = -vx_proj + vy_proj + rot;
    chassis->state.wheel_speed[1] = -vx_proj - vy_proj + rot;
    chassis->state.wheel_speed[2] = vx_proj - vy_proj + rot;
    chassis->state.wheel_speed[3] = vx_proj + vy_proj + rot;
    break;
  }
  default:
    break;
  }
}

void ChassisDesaturate(ChassisState *state, float max_wheel_speed)
{
  if (state == NULL || !isfinite(max_wheel_speed) || !(max_wheel_speed > 0.0f))
  {
    return;
  }
  float peak = 0.0f;
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    float av = fabsf(state->wheel_speed[i]);
    if (isfinite(av) && av > peak)
    {
      peak = av;
    }
  }
  if (peak > max_wheel_speed)
  {
    float scale = max_wheel_speed / peak;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      state->wheel_speed[i] *= scale;
    }
  }
}

bool ChassisEstimateVelocity(const Chassis *chassis, const float wheel_speed[4],
                             const float wheel_angle[4], float gyro_omega, float gyro_weight,
                             ChassisVelocityEstimate *estimate)
{
  if (chassis == NULL || estimate == NULL || !Array4Finite(wheel_speed) ||
      !isfinite(chassis->params.lx) || !isfinite(chassis->params.ly) ||
      !(chassis->params.lx > 0.0f) || !(chassis->params.ly > 0.0f))
  {
    return false;
  }

  float w_g = 0.0f;
  float g_w = 0.0f;
  if (isfinite(gyro_weight) && gyro_weight > 0.0f && isfinite(gyro_omega))
  {
    w_g = gyro_weight;
    g_w = gyro_omega;
  }

  float lx = chassis->params.lx;
  float ly = chassis->params.ly;
  float vx = 0.0f;
  float vy = 0.0f;
  float omega = 0.0f;
  float res_sq = 0.0f;
  float res_count = 4.0f;

  if (chassis->type == kSteerWheel)
  {
    if (!Array4Finite(wheel_angle))
    {
      return false;
    }
    const float rx[4] = {lx, -lx, -lx, lx};
    const float ry[4] = {ly, ly, -ly, -ly};
    float wx[4];
    float wy[4];
    float sum_wx = 0.0f;
    float sum_wy = 0.0f;
    float sum_rot = 0.0f;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      wx[i] = wheel_speed[i] * cosf(wheel_angle[i]);
      wy[i] = wheel_speed[i] * sinf(wheel_angle[i]);
      sum_wx += wx[i];
      sum_wy += wy[i];
      sum_rot += (-ry[i] * wx[i] + rx[i] * wy[i]);
    }

    // 严格对角解析解：diag(4, 4, 4*(lx^2 + ly^2) + w_g)
    float denom_w = 4.0f * (lx * lx + ly * ly) + w_g;
    if (!(denom_w > 1.0e-9f))
    {
      return false;
    }
    vx = 0.25f * sum_wx;
    vy = 0.25f * sum_wy;
    omega = (sum_rot + w_g * g_w) / denom_w;

    for (uint8_t i = 0U; i < 4U; ++i)
    {
      float ex = (vx - ry[i] * omega) - wx[i];
      float ey = (vy + rx[i] * omega) - wy[i];
      res_sq += ex * ex + ey * ey;
    }
    res_count = 8.0f;
  }
  else if (chassis->type == kMecanumWheel)
  {
    float L = lx + ly;
    float denom_w = 4.0f * L * L + w_g;
    if (!(denom_w > 1.0e-9f))
    {
      return false;
    }
    float w0 = wheel_speed[0], w1 = wheel_speed[1], w2 = wheel_speed[2], w3 = wheel_speed[3];
    vx = 0.25f * (w0 + w1 + w2 + w3);
    vy = 0.25f * (-w0 + w1 - w2 + w3);
    omega = (L * (-w0 - w1 + w2 + w3) + w_g * g_w) / denom_w;

    float rot = omega * L;
    float r0 = (vx - vy - rot) - w0;
    float r1 = (vx + vy - rot) - w1;
    float r2 = (vx - vy + rot) - w2;
    float r3 = (vx + vy + rot) - w3;
    res_sq = r0 * r0 + r1 * r1 + r2 * r2 + r3 * r3;
  }
  else if (chassis->type == kOmniWheel)
  {
    float L = lx + ly;
    float denom_w = 2.0f * L * L + w_g;
    if (!(denom_w > 1.0e-9f))
    {
      return false;
    }
    float w0 = wheel_speed[0], w1 = wheel_speed[1], w2 = wheel_speed[2], w3 = wheel_speed[3];
    vx = (0.5f * kHalfSqrt2) * (-w0 - w1 + w2 + w3);
    vy = (0.5f * kHalfSqrt2) * (w0 - w1 - w2 + w3);
    omega = (kHalfSqrt2 * L * (w0 + w1 + w2 + w3) + w_g * g_w) / denom_w;

    float vp = kHalfSqrt2 * vx;
    float vq = kHalfSqrt2 * vy;
    float rot = kHalfSqrt2 * L * omega;
    float r0 = (-vp + vq + rot) - w0;
    float r1 = (-vp - vq + rot) - w1;
    float r2 = (vp - vq + rot) - w2;
    float r3 = (vp + vq + rot) - w3;
    res_sq = r0 * r0 + r1 * r1 + r2 * r2 + r3 * r3;
  }
  else
  {
    return false;
  }

  estimate->velocity.vx = vx;
  estimate->velocity.vy = vy;
  estimate->velocity.omega = omega;
  estimate->residual_rms = sqrtf(res_sq / res_count);
  return true;
}

void SteerSetpointReset(SteerSetpoint *setpoint, const float wheel_angle[4])
{
  if (setpoint == NULL)
  {
    return;
  }
  memset(setpoint, 0, sizeof(*setpoint));
  if (Array4Finite(wheel_angle))
  {
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      setpoint->wheels.wheel_angle[i] = MathWrapPi(wheel_angle[i]);
    }
    setpoint->initialized = true;
  }
}

bool SteerSetpointUpdate(SteerSetpoint *setpoint, Chassis *chassis, float max_wheel_accel,
                         float max_steer_rate, float switch_hysteresis, float dt)
{
  if (setpoint == NULL || chassis == NULL || chassis->type != kSteerWheel ||
      !isfinite(chassis->velocity.vx) || !isfinite(chassis->velocity.vy) ||
      !isfinite(chassis->velocity.omega) || !isfinite(chassis->params.lx) ||
      !isfinite(chassis->params.ly) || !isfinite(max_wheel_accel) || max_wheel_accel < 0.0f ||
      !isfinite(max_steer_rate) || max_steer_rate < 0.0f || !isfinite(switch_hysteresis) ||
      switch_hysteresis < 0.0f || !isfinite(dt) || !(dt > 0.0f))
  {
    return false;
  }

  if (!setpoint->initialized)
  {
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      setpoint->wheels.wheel_angle[i] =
          chassis->has_wheel_angle_feedback ? MathWrapPi(chassis->wheel_angle_feedback[i]) : 0.0f;
      setpoint->wheels.wheel_speed[i] = 0.0f;
    }
    setpoint->initialized = true;
  }

  // 直接复用当前底盘结构体计算目标，消除旧版 4 个 Chassis 栈拷贝（省 304 B 栈）
  Chassis target = *chassis;
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    target.wheel_angle_feedback[i] = setpoint->wheels.wheel_angle[i];
  }
  target.has_wheel_angle_feedback = true;
  ChassisUpdateState(&target);

  float max_dv = (max_wheel_accel > 0.0f) ? (max_wheel_accel * dt) : 0.0f;
  float max_da = (max_steer_rate > 0.0f) ? (max_steer_rate * dt) : 0.0f;

  // 含滞回的选向优化 + 同步步长限制
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    float want_v = target.state.wheel_speed[i];
    float want_a = target.state.wheel_angle[i];
    float cur_v = setpoint->wheels.wheel_speed[i];
    float cur_a = setpoint->wheels.wheel_angle[i];

    if (fabsf(want_v) > kSteerWheelSpeedEpsilon)
    {
      float delta = MathWrapPi(want_a - cur_a);
      if (fabsf(delta) > (ALG_HALF_PI_F + switch_hysteresis))
      {
        want_v = -want_v;
        want_a = MathWrapPi(want_a + ALG_PI_F);
        delta = MathWrapPi(want_a - cur_a);
      }
      if (max_da > 0.0f && fabsf(delta) > max_da)
      {
        cur_a = MathWrapPi(cur_a + MathSign(delta) * max_da);
      }
      else
      {
        cur_a = want_a;
      }
    }

    float dv = want_v - cur_v;
    if (max_dv > 0.0f && fabsf(dv) > max_dv)
    {
      cur_v += MathSign(dv) * max_dv;
    }
    else
    {
      cur_v = want_v;
    }

    setpoint->wheels.wheel_angle[i] = cur_a;
    setpoint->wheels.wheel_speed[i] = cur_v;
    chassis->state.wheel_angle[i] = cur_a;
    chassis->state.wheel_speed[i] = cur_v;
  }

  return true;
}

bool SteerSpeedCorrect(const ChassisState *target, const float actual_angle[4], float angle_scale,
                       float corrected_speed[4])
{
  if (target == NULL || !Array4Finite(actual_angle) || corrected_speed == NULL ||
      !isfinite(angle_scale) || angle_scale < 0.0f)
  {
    return false;
  }

  for (uint8_t i = 0U; i < 4U; ++i)
  {
    float v_t = target->wheel_speed[i];
    float a_t = target->wheel_angle[i];
    if (!isfinite(v_t) || !isfinite(a_t))
    {
      corrected_speed[i] = 0.0f;
      continue;
    }
    float err = fabsf(MathWrapPi(a_t - actual_angle[i]));
    float phase = fminf(angle_scale * err, ALG_HALF_PI_F);
    float c = fmaxf(cosf(phase), 0.0f);
    corrected_speed[i] = v_t * c * c * c;
  }
  return true;
}
