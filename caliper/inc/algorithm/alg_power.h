#ifndef ALG_POWER_H
#define ALG_POWER_H

#include <stdbool.h>
#include <stdint.h>

#define POWER_MAX_MOTORS 12U
#define POWER_MAX_PRIORITY_LEVELS 4U

// 供电域枚举（解耦具体机构与裁判系统 24V 供电输出口）
typedef enum
{
  kPowerSupplyChassis24V = 0, // 底盘 24V 供电域
  kPowerSupplyGimbal24V = 1,  // 云台 24V 供电域
  kPowerSupplyShooter24V = 2, // 发射机构 24V 供电域
  kPowerSupplyAuxiliary = 3,  // 独立/辅助供电域
} PowerSupplyDomain;

// 电机控制输入量纲枚举（支持电流域与输出轴力矩域异构混编）
typedef enum
{
  kPowerCommandCurrent = 0, // 电流域（A，如 M3508 / GM6020 / M2006）
  kPowerCommandTorque = 1,  // 力矩域（Nm，如 DM4310 / J8009P MIT）
} PowerCommandDomain;

// 功率控制模式（针对初版自研超电设计渐进降级策略）
typedef enum
{
  kPowerModeRefereeOnly = 0,   // 纯裁判系统缓冲能量闭环（不依赖超电）
  kPowerModeSupercapAssist = 1 // 超电辅助 + 裁判缓冲能量硬兜底
} PowerControlMode;

// 功率分配策略
typedef enum
{
  kPowerAllocProportional = 0, // 解析等比例缩减（全向/麦轮保合外力方向）
  kPowerAllocKktWeighted = 1   // KKT 闭式加权分配（舵轮转向优先/抗打滑）
} PowerAllocStrategy;

// 单电机四项式功率模型：P = k_cu*u^2 + k_t*omega*u + k_iron*omega^2 + idle_loss
// 输入量 u 可为电流域（A）或输出轴力矩域（Nm）
typedef struct
{
  float copper_loss;     // 铜损系数 k_cu（W/A² 或 W/Nm²）
  float torque_constant; // 转矩/反电动势系数 k_t（W/(rad/s·A) 或 W/(rad/s·Nm)）
  float iron_loss;       // 铁损/机械阻尼系数 k_iron（W/(rad/s)²）
  float idle_loss;       // 静态待机损耗 P0（W）
} PowerMotorModel;

// 异构多级优先级功率分配单通道输入
typedef struct
{
  PowerMotorModel model;             // 该通道功率模型（与 command_domain 同量纲）
  float desired_command;             // 期望控制量（A 或 Nm）
  float omega;                       // 对应轴角速度（rad/s）
  float weight;                      // KKT 优先级内权重（<=0 按 1.0 处理）
  PowerSupplyDomain supply_domain;   // 归属供电域
  PowerCommandDomain command_domain; // 控制量量纲（电流/力矩）
  uint8_t priority;                  // 分配优先级（0 最高，最大 POWER_MAX_PRIORITY_LEVELS - 1）
} PowerChannelInput;

// 异构多级优先级功率分配结果
typedef struct
{
  float allocated_commands[POWER_MAX_MOTORS]; // 分配后各通道控制量（A 或 Nm）
  float channel_powers[POWER_MAX_MOTORS];     // 分配后各通道预估功率（W）
  float domain_total_power;                   // 目标供电域总预估功率（W）
  float remaining_budget;                     // 目标供电域剩余功率预算（W）
} PowerMultiAllocResult;

// 可选超电模块实时输入（传 NULL 表示无超电或纯裁判模式）
typedef struct
{
  bool enabled;     // 是否接入超电辅助
  bool online;      // 超电通信是否在线
  float energy_pct; // 超电剩余能量百分比（0~100）
  bool fault;       // 超电故障/保护标志
  uint32_t now_ms;  // 当前系统时间戳（ms）
} PowerSupercapInput;

// 能量预算控制器配置（支持裁判缓冲能量 + 自研超电双环兜底）
typedef struct
{
  PowerControlMode mode;       // 功率控制模式
  float referee_buffer_target; // 裁判系统缓冲能量目标工作点（J，默认 40J）
  float referee_buffer_danger; // 裁判系统缓冲能量危险线（J，默认 15J）
  float referee_buffer_kp;     // 缓冲能量比例增益（W/J，默认 2.0）
  float min_power_ratio;       // 最低保底功率占裁判上限比例（默认 0.70）
  float supercap_energy_target;// 超电剩余能量目标工作点（%，默认 50%）
  float supercap_energy_min;   // 超电最低允许放电能量（%，默认 15%）
  float supercap_kp;           // 超电能量比例增益（W/%，默认 2.0）
  float boost_margin_watts;    // 超电健康时允许的额外超发上限（W，默认 60W）
  uint32_t supercap_timeout_ms;// 超电通信超时判定（ms，默认 200ms）
} PowerBudgetConfig;

// 能量预算控制器运行时状态
typedef struct
{
  PowerBudgetConfig config;
  float power_budget;        // 本拍允许的底盘总电功率上限（W）
  uint32_t last_cap_tick;    // 最近一次收到有效超电数据的时间戳（ms）
  uint32_t cap_recovery_tick;// 超电故障/超时后连续恢复正常的起始时间戳（ms）
  bool has_cap_sample;       // 是否曾收到至少一帧有效超电报文
  bool cap_recovering;       // 是否处于超电恢复消抖窗口
  bool supercap_active;      // 当前周期超电是否实际参与辅助
  bool supercap_fault_latched; // 超电数据异常/掉线降级标志
  bool initialized;
} PowerBudgetController;

// 在线四参数功率模型辨识器（可选，仅在超电功率采样验证可靠后启用）
typedef struct
{
  float theta[4];        // [idle_loss, k_cu, k_t, k_iron]
  float covariance[4][4];
  float forgetting;      // 遗忘因子（如 0.995f）
  float min_theta[4];
  float max_theta[4];
  uint32_t sample_count;
  bool initialized;
} PowerModelSysid;

void PowerBudgetConfigInit(PowerBudgetConfig *config);
bool PowerBudgetInit(PowerBudgetController *ctrl,
                     const PowerBudgetConfig *config);
void PowerBudgetReset(PowerBudgetController *ctrl);
float PowerBudgetUpdateRefereeOnly(PowerBudgetController *ctrl,
                                   float referee_power_limit,
                                   float referee_buffer_energy);
float PowerBudgetUpdateEx(PowerBudgetController *ctrl,
                          float referee_power_limit,
                          float referee_buffer_energy,
                          const PowerSupercapInput *supercap);
float PowerBudgetUpdate(PowerBudgetController *ctrl, float referee_power_limit,
                        float referee_buffer_energy, bool cap_online,
                        float cap_energy_pct, bool cap_fault,
                        uint32_t now_ms);

float PowerEstimateMotor(const PowerMotorModel *model, float current,
                         float omega);
float PowerEstimateTotal(const PowerMotorModel *models, const float *currents,
                         const float *omegas, uint8_t count);
float PowerAllocate(const PowerMotorModel *models, const float *desired_currents,
                    const float *omegas, const float *weights, uint8_t count,
                    float budget, PowerAllocStrategy strategy,
                    float *allocated_currents);
bool PowerAllocateByDomain(const PowerChannelInput *channels, uint8_t count,
                           PowerSupplyDomain target_domain, float domain_budget,
                           const PowerAllocStrategy *level_strategies,
                           const float *level_budget_caps,
                           PowerMultiAllocResult *result);

bool PowerSysidInit(PowerModelSysid *sysid, const PowerMotorModel *initial_sum,
                    float forgetting);
bool PowerSysidUpdate(PowerModelSysid *sysid, const float *currents,
                      const float *omegas, uint8_t count, float measured_power);

#endif // ALG_POWER_H
