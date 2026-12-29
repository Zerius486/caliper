/**
 * @file alg_trajectory.h
 * @brief 标量斜坡限速器与五次多项式连续轨迹规划器（从原 alg_motion 拆分）
 */

#ifndef ALG_TRAJECTORY_H
#define ALG_TRAJECTORY_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float value;
    bool initialized;
  } MotionRamp;

  typedef struct
  {
    float position;
    float velocity;
    float acceleration;
    float start_position;
    float start_velocity;
    float start_acceleration;
    float target;
    float duration;
    float elapsed;
    float replan_eps; // 目标变化死区（<= 0 默认 1e-4f），避免微抖动每拍重规划
    bool initialized;
  } MotionTrajectory;

  void MotionRampReset(MotionRamp *ramp, float initial_value);
  float MotionRampUpdate(MotionRamp *ramp, float target, float rise_rate, float fall_rate,
                         float dt);

  void MotionTrajectoryReset(MotionTrajectory *traj, float position, float velocity,
                             float acceleration);
  float MotionTrajectoryUpdate(MotionTrajectory *traj, float target, float duration, float dt);

#ifdef __cplusplus
}
#endif

#endif // ALG_TRAJECTORY_H
