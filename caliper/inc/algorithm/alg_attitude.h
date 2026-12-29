/**
 * @file alg_attitude.h
 * @brief 四元数、ZYX 欧拉角、旋转矩阵与 SO(3) 指数/对数映射（合并原 alg_euler + alg_quaternion）
 */

#ifndef ALG_ATTITUDE_H
#define ALG_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float w;
    float x;
    float y;
    float z;
  } Quaternion;

  typedef struct
  {
    float roll;  // rad
    float pitch; // rad
    float yaw;   // rad
  } Euler;

  typedef struct
  {
    float roll_rate;  // rad/s
    float pitch_rate; // rad/s
    float yaw_rate;   // rad/s
  } EulerRate;

  Quaternion QuaternionIdentity(void);
  Quaternion QuaternionNormalize(Quaternion q);
  Quaternion QuaternionConjugate(Quaternion q);
  Quaternion QuaternionMultiply(Quaternion a, Quaternion b);
  void QuaternionRotateVec(Quaternion q, const float v_in[3], float v_out[3]);
  void QuaternionToRotMat(Quaternion q, float rot_out[9]);
  Euler QuaternionToEuler(Quaternion q);
  Quaternion EulerToQuaternion(Euler euler);

  /**
 * @brief SO(3) 指数映射：轴角增量 dtheta -> 单位四元数 exp([dtheta]_x)
 */
  Quaternion So3Exp(const float dtheta[3]);

  /**
 * @brief SO(3) 3x3 旋转矩阵指数映射：exp([dtheta]_x) -> row-major 3x3
 */
  void So3ExpMat3(const float dtheta[3], float rot_out[9]);

  /**
 * @brief 将机体系角速度 (wx, wy, wz) 投影为 ZYX 欧拉角速度（含 pitch 奇异角保护）
 */
  EulerRate BodyGyroToEulerRate(Euler euler, const float gyro_body[3]);

#ifdef __cplusplus
}
#endif

#endif // ALG_ATTITUDE_H
