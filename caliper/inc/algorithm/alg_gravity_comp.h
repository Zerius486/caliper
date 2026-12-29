/**
 * @file alg_gravity_comp.h
 * @brief 含质心相位偏角（2D/3D）与非线性弹簧/扭簧/连杆/查表补偿模块
 */

#ifndef ALG_GRAVITY_COMP_H
#define ALG_GRAVITY_COMP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kSpringCompNone = 0U,
    kSpringCompLinearTorsion = 1U,
    kSpringCompPolynomial = 2U,
    kSpringCompLinkage = 3U,
    kSpringCompLookupTable = 4U,
  } SpringCompMode;

  typedef float (*SpringCompCustomFn)(float angle_rad, void *ctx);

  typedef struct
  {
    bool enable_gravity;
    float kg_gravity;
    float com_phase_rad;

    SpringCompMode spring_mode;
    float spring_eq_angle_rad;
    float spring_tau0;
    float spring_k1;
    float spring_k2;
    float spring_k3;

    float linkage_r1;
    float linkage_r2;
    float linkage_angle_offset;
    float linkage_rest_length;
    float linkage_stiffness;
    float linkage_preload;
    float linkage_torque_sign;
    bool linkage_tension_only;

    const float *lut_angles;
    const float *lut_torques;
    uint16_t lut_count;

    SpringCompCustomFn custom_spring_fn;
    void *custom_spring_ctx;

    float output_limit;
  } GravityCompConfig;

  typedef struct
  {
    float gravity_torque;
    float spring_torque;
    float total_torque;
  } GravityCompOutput;

  void GravityCompConfigInit(GravityCompConfig *config);
  GravityCompOutput GravityCompCalculate(const GravityCompConfig *config, float joint_angle_rad);
  GravityCompOutput GravityCompCalculate3D(const GravityCompConfig *config, float joint_angle_rad,
                                           float gravity_z_x, float gravity_z_z);

#ifdef __cplusplus
}
#endif

#endif // ALG_GRAVITY_COMP_H
