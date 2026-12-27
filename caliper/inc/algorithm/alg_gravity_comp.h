#ifndef ALG_GRAVITY_COMP_H
#define ALG_GRAVITY_COMP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 弹簧/扭簧非线性弹性补偿模式
typedef enum
{
  kSpringCompNone = 0,          // 无弹性补偿
  kSpringCompLinearTorsion = 1, // 线性扭簧：tau0 + k1 * (angle - eq_angle)
  kSpringCompPolynomial = 2,    // 多项式扭簧：tau0 + k1*d + k2*d^2 + k3*d^3
  kSpringCompLinkage = 3,       // 连杆三角拉/压簧精确几何力矩
  kSpringCompLookupTable = 4,   // 外部只读查表线性插值（端值钳位）
} SpringCompMode;

typedef float (*SpringCompCustomFn)(float angle_rad, void *ctx);

// 含质心相位偏角与非线性弹性补偿的参数配置（纯 C11、调用方分配）
typedef struct
{
  // 重力项：2D 为 kg_gravity * cos(angle + com_phase_rad)
  bool enable_gravity;
  float kg_gravity;    // 重力力矩/电流幅值（Nm 或 A）
  float com_phase_rad; // 质心相对零位相位偏角 phi_CoM（rad）

  // 弹性补偿项
  SpringCompMode spring_mode;
  float spring_eq_angle_rad; // 平衡零角（线性/多项式使用）
  float spring_tau0;         // 预紧力矩偏置
  float spring_k1;           // 一次刚度系数
  float spring_k2;           // 二次系数（多项式）
  float spring_k3;           // 三次系数（多项式）

  // 连杆三角弹簧几何参数：L = sqrt(r1^2 + r2^2 - 2*r1*r2*cos(alpha)), alpha = angle + offset
  float linkage_r1;           // 连杆固定端半径（m）
  float linkage_r2;           // 连杆摆臂端半径（m）
  float linkage_angle_offset; // 几何夹角零位偏置（rad）
  float linkage_rest_length;  // 弹簧自由长度（m）
  float linkage_stiffness;    // 弹簧刚度（N/m）
  float linkage_preload;      // 弹簧预拉力（N）
  float linkage_torque_sign;  // 力矩符号（+1 或 -1，0 视为 +1）
  bool linkage_tension_only;  // true 时仅允许拉伸力（F >= 0）

  // 分段线性查表参数（调用方持有数组，需按角度严格递增）
  const float *lut_angles;
  const float *lut_torques;
  uint16_t lut_count;

  // 可选自定义非线性补偿钩子（非 NULL 时叠加到 spring_torque）
  SpringCompCustomFn custom_spring_fn;
  void *custom_spring_ctx;

  // 总输出对称限幅（<= 0 不限幅）
  float output_limit;
} GravityCompConfig;

// 补偿输出结果
typedef struct
{
  float gravity_torque; // 重力补偿分项
  float spring_torque;  // 弹簧/扭簧非线性补偿分项
  float total_torque;   // 合成并限幅后的总补偿量
} GravityCompOutput;

void GravityCompConfigInit(GravityCompConfig *config);
GravityCompOutput GravityCompCalculate(const GravityCompConfig *config,
                                       float joint_angle_rad);
GravityCompOutput GravityCompCalculate3D(const GravityCompConfig *config,
                                         float joint_angle_rad,
                                         float gravity_z_x, float gravity_z_z);

#ifdef __cplusplus
}
#endif

#endif // ALG_GRAVITY_COMP_H
