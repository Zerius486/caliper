#include "alg_trajectory.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const float kMinDurationS = 1.0e-3f;
static const float kDefaultReplanEps = 1.0e-4f;

void MotionRampReset(MotionRamp *ramp, float initial_value)
{
  if (ramp == NULL)
  {
    return;
  }
  ramp->value = isfinite(initial_value) ? initial_value : 0.0f;
  ramp->initialized = true;
}

float MotionRampUpdate(MotionRamp *ramp, float target, float rise_rate, float fall_rate, float dt)
{
  if (ramp == NULL)
  {
    return 0.0f;
  }
  if (!isfinite(ramp->value))
  {
    ramp->value = 0.0f;
  }
  if (!isfinite(target) || !isfinite(dt) || !(dt > 0.0f))
  {
    return ramp->value;
  }
  if (!ramp->initialized)
  {
    ramp->value = target;
    ramp->initialized = true;
    return ramp->value;
  }

  float diff = target - ramp->value;
  if (diff > 0.0f)
  {
    float rate = (isfinite(rise_rate) && rise_rate > 0.0f) ? rise_rate : 0.0f;
    if (rate > 0.0f)
    {
      float step = rate * dt;
      ramp->value = (diff > step) ? (ramp->value + step) : target;
    }
    else
    {
      ramp->value = target;
    }
  }
  else if (diff < 0.0f)
  {
    float rate = (isfinite(fall_rate) && fall_rate > 0.0f) ? fall_rate : 0.0f;
    if (rate > 0.0f)
    {
      float step = rate * dt;
      ramp->value = (-diff > step) ? (ramp->value - step) : target;
    }
    else
    {
      ramp->value = target;
    }
  }
  return ramp->value;
}

void MotionTrajectoryReset(MotionTrajectory *traj, float position, float velocity,
                           float acceleration)
{
  if (traj == NULL)
  {
    return;
  }
  float p = isfinite(position) ? position : 0.0f;
  float v = isfinite(velocity) ? velocity : 0.0f;
  float a = isfinite(acceleration) ? acceleration : 0.0f;
  float eps = (isfinite(traj->replan_eps) && traj->replan_eps > 0.0f) ? traj->replan_eps
                                                                      : kDefaultReplanEps;
  memset(traj, 0, sizeof(*traj));
  traj->position = p;
  traj->velocity = v;
  traj->acceleration = a;
  traj->start_position = p;
  traj->start_velocity = v;
  traj->start_acceleration = a;
  traj->target = p;
  traj->replan_eps = eps;
  traj->initialized = true;
}

float MotionTrajectoryUpdate(MotionTrajectory *traj, float target, float duration, float dt)
{
  if (traj == NULL)
  {
    return 0.0f;
  }
  if (!isfinite(target) || !isfinite(duration) || !isfinite(dt) || !(dt > 0.0f))
  {
    return isfinite(traj->position) ? traj->position : 0.0f;
  }

  if (!traj->initialized)
  {
    MotionTrajectoryReset(traj, target, 0.0f, 0.0f);
    return traj->position;
  }

  if (duration < kMinDurationS)
  {
    traj->position = target;
    traj->velocity = 0.0f;
    traj->acceleration = 0.0f;
    traj->target = target;
    traj->duration = 0.0f;
    traj->elapsed = 0.0f;
    return traj->position;
  }

  float eps = (isfinite(traj->replan_eps) && traj->replan_eps > 0.0f) ? traj->replan_eps
                                                                      : kDefaultReplanEps;
  if (fabsf(target - traj->target) > eps || fabsf(duration - traj->duration) > eps)
  {
    traj->start_position = traj->position;
    traj->start_velocity = traj->velocity;
    traj->start_acceleration = traj->acceleration;
    traj->target = target;
    traj->duration = duration;
    traj->elapsed = 0.0f;
  }

  traj->elapsed += dt;
  if (traj->elapsed >= traj->duration)
  {
    traj->position = traj->target;
    traj->velocity = 0.0f;
    traj->acceleration = 0.0f;
    traj->elapsed = traj->duration;
    return traj->position;
  }

  // 五次多项式 C^2 连续插值：起点 (p0, v0, a0) -> 终点 (pf, 0, 0)
  float t = traj->elapsed;
  float T = traj->duration;
  float inv_T = 1.0f / T;
  float s = t * inv_T;
  float s2 = s * s;
  float s3 = s2 * s;
  float s4 = s3 * s;
  float s5 = s4 * s;

  float p0 = traj->start_position;
  float v0 = traj->start_velocity * T;
  float a0 = traj->start_acceleration * T * T;
  float dp = traj->target - p0;

  float c0 = p0;
  float c1 = v0;
  float c2 = 0.5f * a0;
  float c3 = 10.0f * dp - 6.0f * v0 - 1.5f * a0;
  float c4 = -15.0f * dp + 8.0f * v0 + 1.5f * a0;
  float c5 = 6.0f * dp - 3.0f * v0 - 0.5f * a0;

  traj->position = c0 + c1 * s + c2 * s2 + c3 * s3 + c4 * s4 + c5 * s5;
  traj->velocity = (c1 + 2.0f * c2 * s + 3.0f * c3 * s2 + 4.0f * c4 * s3 + 5.0f * c5 * s4) * inv_T;
  traj->acceleration =
      (2.0f * c2 + 6.0f * c3 * s + 12.0f * c4 * s2 + 20.0f * c5 * s3) * inv_T * inv_T;
  return traj->position;
}
