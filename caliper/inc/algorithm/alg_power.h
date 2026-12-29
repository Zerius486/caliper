/**
 * @file alg_power.h
 * @brief 多供电域功率预算、异构多级优先级分配与在线功率模型辨识
 */

#ifndef ALG_POWER_H
#define ALG_POWER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define POWER_MAX_MOTORS 12U
#define POWER_MAX_PRIORITY_LEVELS 4U

  typedef enum
  {
    kPowerSupplyChassis24V = 0, // 底盘 24V 供电域
    kPowerSupplyGimbal24V = 1,  // 云台 24V 供电域
    kPowerSupplyShooter24V = 2, // 发射机构 24V 供电域
    kPowerSupplyAuxiliary = 3,  // 独立/辅助供电域
  } PowerSupplyDomain;

  typedef enum
  {
    kPowerCommandCurrent = 0, // 电流域（A）
    kPowerCommandTorque = 1,  // 力矩域（N·m）
  } PowerCommandDomain;

  typedef enum
  {
    kPowerModeRefereeOnly = 0,   // 纯裁判系统缓冲能量闭环
    kPowerModeSupercapAssist = 1 // 超电辅助 + 裁判缓冲能量硬兜底
  } PowerControlMode;

  typedef enum
  {
    kPowerAllocProportional = 0, // 等比例缩放（保合外力方向）
    kPowerAllocKktWeighted = 1   // KKT 加权水漫分配
  } PowerAllocStrategy;

  // 单电机四项式功率模型：P = k_cu*u^2 + k_t*omega*u + k_iron*omega^2 + idle_loss
  typedef struct
  {
    float copper_loss;     // 铜损系数（W/A^2 或 W/(N·m)^2）
    float torque_constant; // 反电动势/转矩功率系数（W/(rad/s·A) 或 W/(rad/s·N·m)）
    float iron_loss;       // 铁损/机械阻尼系数（W/(rad/s)^2）
    float idle_loss;       // 静态待机损耗（W）
  } PowerMotorModel;

  typedef struct
  {
    PowerMotorModel model;
    float desired_command;
    float omega;
    float weight;
    PowerSupplyDomain supply_domain;
    PowerCommandDomain command_domain;
    uint8_t priority; // 0 最高，最大 POWER_MAX_PRIORITY_LEVELS - 1
  } PowerChannelInput;

  typedef struct
  {
    float allocated_commands[POWER_MAX_MOTORS];
    float channel_powers[POWER_MAX_MOTORS];
    float domain_total_power;
    float remaining_budget;
  } PowerMultiAllocResult;

  typedef struct
  {
    bool enabled;
    bool online;
    float energy_pct;
    bool fault;
    uint32_t now_ms;
  } PowerSupercapInput;

  typedef struct
  {
    PowerControlMode mode;
    float referee_buffer_target;  // 缓冲能量目标工作点（J，默认 40）
    float referee_buffer_danger;  // 缓冲能量危险线（J，默认 15）
    float referee_buffer_kp;      // 缓冲能量比例增益（W/J，默认 2.0）
    float min_power_ratio;        // 最低保底功率比例（默认 0.70）
    float supercap_energy_min;    // 超电最低允许放电能量（%，默认 15）
    float supercap_kp;            // 超电能量比例增益（W/%，默认 2.0）
    float boost_margin_watts;     // 超电健康时允许的额外超发上限（W，默认 60）
    uint32_t supercap_timeout_ms; // 超电通信超时与恢复消抖时间（ms，默认 200）
  } PowerBudgetConfig;

  typedef struct
  {
    PowerBudgetConfig config;
    float power_budget;
    uint32_t last_cap_tick;
    uint32_t cap_recovery_tick;
    bool has_cap_sample;
    bool cap_recovering;
    bool supercap_active;
    bool supercap_fault_latched;
    bool initialized;
  } PowerBudgetController;

  typedef struct
  {
    float theta[4]; // [idle_loss, k_cu, k_t, k_iron]
    float covariance[4][4];
    float forgetting;
    float min_theta[4];
    float max_theta[4];
    uint32_t sample_count;
    bool initialized;
  } PowerModelSysid;

  void PowerBudgetConfigInit(PowerBudgetConfig *config);
  bool PowerBudgetInit(PowerBudgetController *ctrl, const PowerBudgetConfig *config);
  void PowerBudgetReset(PowerBudgetController *ctrl);
  float PowerBudgetUpdateRefereeOnly(PowerBudgetController *ctrl, float referee_power_limit,
                                     float referee_buffer_energy);
  float PowerBudgetUpdateEx(PowerBudgetController *ctrl, float referee_power_limit,
                            float referee_buffer_energy, const PowerSupercapInput *supercap);
  float PowerBudgetUpdate(PowerBudgetController *ctrl, float referee_power_limit,
                          float referee_buffer_energy, bool cap_online, float cap_energy_pct,
                          bool cap_fault, uint32_t now_ms);

  float PowerEstimateMotor(const PowerMotorModel *model, float current, float omega);
  float PowerEstimateTotal(const PowerMotorModel *models, const float *currents,
                           const float *omegas, uint8_t count);
  float PowerAllocate(const PowerMotorModel *models, const float *desired_currents,
                      const float *omegas, const float *weights, uint8_t count, float budget,
                      PowerAllocStrategy strategy, float *allocated_currents);
  bool PowerAllocateByDomain(const PowerChannelInput *channels, uint8_t count,
                             PowerSupplyDomain target_domain, float domain_budget,
                             const PowerAllocStrategy *level_strategies,
                             const float *level_budget_caps, PowerMultiAllocResult *result);

  bool PowerSysidInit(PowerModelSysid *sysid, const PowerMotorModel *initial_sum, float forgetting);
  bool PowerSysidUpdate(PowerModelSysid *sysid, const float *currents, const float *omegas,
                        uint8_t count, float measured_power);

#ifdef __cplusplus
}
#endif

#endif // ALG_POWER_H
