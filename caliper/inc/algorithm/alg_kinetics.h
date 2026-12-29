/**
 * @file alg_kinetics.h
 * @brief 全向/麦轮/舵轮正逆运动学、轮速退饱和、舵轮协调规划与三次余弦速度修正
 */

#ifndef ALG_KINETICS_H
#define ALG_KINETICS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  static const float kSteerWheelSpeedEpsilon = 1.0e-3f;

  typedef enum
  {
    kOmniWheel = 0U,
    kMecanumWheel = 1U,
    kSteerWheel = 2U,
  } ChassisType;

  typedef struct
  {
    float vx;    // 车体前向速度（m/s）
    float vy;    // 车体左向速度（m/s）
    float omega; // 车体逆时针角速度（rad/s）
  } ChassisVelocity;

  typedef struct
  {
    float lx; // 前后半轮距（m，> 0）
    float ly; // 左右半轮距（m，> 0）
  } ChassisParams;

  typedef struct
  {
    float wheel_speed[4]; // 左前 / 左后 / 右后 / 右前（m/s）
    float wheel_angle[4]; // 舵轮目标转角（rad）
  } ChassisState;

  typedef struct
  {
    ChassisType type;
    ChassisVelocity velocity;
    ChassisParams params;
    ChassisState state;
    float wheel_angle_feedback[4];
    bool has_wheel_angle_feedback;
  } Chassis;

  typedef struct
  {
    ChassisState wheels;
    bool initialized;
  } SteerSetpoint;

  typedef struct
  {
    ChassisVelocity velocity;
    float residual_rms;
  } ChassisVelocityEstimate;

  bool ChassisInit(Chassis *chassis, ChassisType type);
  bool ChassisSetParams(Chassis *chassis, float lx, float ly);
  bool ChassisSetVelocity(Chassis *chassis, float vx, float vy, float omega);
  bool ChassisSetWheelAngleFeedback(Chassis *chassis, const float angle[4]);
  void ChassisUpdateState(Chassis *chassis);

  /**
 * @brief 轮速等比退饱和：当 max(|wheel_speed[i]|) > max_wheel_speed 时等比缩减，保持运动方向
 */
  void ChassisDesaturate(ChassisState *state, float max_wheel_speed);

  /**
 * @brief 闭式加权最小二乘底盘正运动学（严格对角解析解，零矩阵栈开销）
 * @param wheel_angle 仅舵轮使用，全向/麦轮可传 NULL
 * @param gyro_weight 陀螺仪角速度权重（<= 0 表示仅用轮速）
 */
  bool ChassisEstimateVelocity(const Chassis *chassis, const float wheel_speed[4],
                               const float wheel_angle[4], float gyro_omega, float gyro_weight,
                               ChassisVelocityEstimate *estimate);

  void SteerSetpointReset(SteerSetpoint *setpoint, const float wheel_angle[4]);
  bool SteerSetpointUpdate(SteerSetpoint *setpoint, Chassis *chassis, float max_wheel_accel,
                           float max_steer_rate, float switch_hysteresis, float dt);
  bool SteerSpeedCorrect(const ChassisState *target, const float actual_angle[4], float angle_scale,
                         float corrected_speed[4]);

#ifdef __cplusplus
}
#endif

#endif // ALG_KINETICS_H
