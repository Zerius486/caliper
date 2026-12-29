/**
 * @file alg_chassis_kf.h
 * @brief 闭式 3 态 1D 与 6 态联合科里奥利耦合 2D 底盘轮速/惯导融合滤波器
 */

#ifndef ALG_CHASSIS_KF_H
#define ALG_CHASSIS_KF_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    float q_vel;        // 速度过程噪声谱密度（(m/s)^2 / s）
    float q_acc;        // 加速度过程噪声谱密度（(m/s^2)^2 / s）
    float q_bias;       // 零偏过程噪声谱密度（(m/s^2)^2 / s）
    float r_vel;        // 轮速观测噪声方差（(m/s)^2）
    float r_acc;        // 惯导加速度观测噪声方差（(m/s^2)^2）
    float slip_r_scale; // 打滑/腾空时轮速观测方差放大倍率（>= 1，0 默认 50）
  } ChassisSpeedKfConfig;

  /**
   * @brief 闭式 3 态 1D 滤波器：状态 x = [v, a, b_a]，零动态指针/矩阵开销
   */
  typedef struct
  {
    ChassisSpeedKfConfig cfg;
    float v;
    float a;
    float bias;
    // 3x3 对称协方差上三角（p00, p01, p02, p11, p12, p22）
    float p00;
    float p01;
    float p02;
    float p11;
    float p12;
    float p22;
    bool initialized;
  } ChassisSpeedKf1D;

  /**
   * @brief 6 态联合科里奥利耦合 2D 滤波器：状态 x = [vx, ax, bx, vy, ay, by]
   * @note 状态转移在体坐标系下以精确 Givens 旋转 R(-omega_z*dt) 推进 (v, a)，
   *       同时保持传感器固联零偏 (bx, by) 不随旋转耦合，彻底杜绝高速小陀螺瞬态泄漏至零偏；
   *       世界系位移采用梯形积分，抑制转向航迹漂移。
   */
  typedef struct
  {
    ChassisSpeedKfConfig cfg;
    float x[6];  // [vx, ax, bx, vy, ay, by]
    float p[36]; // 6x6 对称协方差矩阵
    float vx;
    float vy;
    float ax;
    float ay;
    float bx;
    float by;
    float world_px; // 世界系 X 位移（m）
    float world_py; // 世界系 Y 位移（m）
    float prev_world_vx;
    float prev_world_vy;
    bool has_prev_world_vel;
    bool initialized;
  } ChassisSpeedKf2D;

  void ChassisSpeedKfConfigInit(ChassisSpeedKfConfig *cfg);

  bool ChassisSpeedKf1DInit(ChassisSpeedKf1D *kf, const ChassisSpeedKfConfig *cfg);
  void ChassisSpeedKf1DReset(ChassisSpeedKf1D *kf, float init_v);
  bool ChassisSpeedKf1DUpdate(ChassisSpeedKf1D *kf, float wheel_v, float imu_accel, bool wheel_slip,
                              float dt);

  bool ChassisSpeedKf2DInit(ChassisSpeedKf2D *kf, const ChassisSpeedKfConfig *cfg);
  void ChassisSpeedKf2DReset(ChassisSpeedKf2D *kf, float vx, float vy, float world_px,
                             float world_py);
  bool ChassisSpeedKf2DUpdate(ChassisSpeedKf2D *kf, float wheel_vx, float wheel_vy, float imu_ax,
                              float imu_ay, float omega_z, float yaw_rad, bool wheel_slip,
                              float dt);

#ifdef __cplusplus
}
#endif

#endif // ALG_CHASSIS_KF_H
