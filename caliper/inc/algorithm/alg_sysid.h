/**
 * @file alg_sysid.h
 * @brief 积分型递推机械系统辨识器（支持指数遗忘 RLS、SIFt-RLS 与重力基函数）
 */

#ifndef ALG_SYSID_H
#define ALG_SYSID_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define SYSID_MAX_CURRENT_DELAY 32U
#define SYSID_VALIDATION_WINDOWS 40U
#define SYSID_MAX_PARAMS 5U

  typedef enum
  {
    kSysidExponential = 0, // 指数遗忘 RLS
    kSysidSubspace,        // 信息子空间遗忘 RLS (SIFt-RLS)
  } SysidMethod;

  typedef enum
  {
    kSysidGravityNone = 0,   // 4 参数 [J, b, fc, bias]
    kSysidGravityCos = 1,    // 4 参数，以 cos(theta) 替代常数偏置
    kSysidGravityCosSin = 2, // 5 参数，同时辨识 cos/sin 幅值与零位角
  } SysidGravityMode;

  typedef enum
  {
    kSysidInsufficientSamples,
    kSysidInsufficientExcitation,
    kSysidInvalidModel,
    kSysidInconsistentModel,
    kSysidModelReady
  } SysidStatus;

  typedef struct
  {
    float sampling_time;           // 采样时间（s）
    float window_time;             // 积分窗口（s）
    float current_scale;           // 电流归一化尺度（A）
    float omega_scale;             // 角速度归一化尺度（rad/s）
    float memory_time;             // 递推记忆时间（s），0 表示不遗忘
    SysidMethod method;            // 辨识更新方法
    float minimum_speed;           // 滑动辨识最低速度（rad/s），0 使用尺度的 1%
    uint8_t current_delay_samples; // 电流历史配对延迟
    SysidGravityMode gravity_mode; // 重力回归基函数模式
  } SysidConfig;

  typedef struct
  {
    float inertia;            // 等效 J/Kt
    float viscous;            // 等效 b/Kt
    float friction;           // 库仑摩擦电流（A）
    float bias;               // 恒定负载偏置电流（A，重力模式为 0）
    float gravity_cos;        // 重力余弦分量电流（A）
    float gravity_sin;        // 重力正弦分量电流（A）
    float gravity_amplitude;  // 重力前馈幅值（A）
    float gravity_zero_angle; // 重力零位偏置角（rad）
    float fitness;            // 有效窗口拟合度
    uint32_t count;           // 有效积分窗口数
    float validation_fitness; // 相邻独立段交叉拟合度
    SysidStatus status;
    float velocity_rmse;    // 独立速度预测均方根误差（rad/s）
    float velocity_fitness; // 动态速度拟合度
  } SysidModel;

  typedef struct
  {
    double information[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];
    double output[SYSID_MAX_PARAMS];
    double energy;
    uint32_t count;
  } SysidStatistics;

  typedef struct
  {
    SysidConfig config;
    float coefficient[SYSID_MAX_PARAMS];
    float covariance[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];
    double information[SYSID_MAX_PARAMS][SYSID_MAX_PARAMS];
    float integral[4]; // [0]:∫i, [1]:∫ω, [2]:∫sign(ω), [3]:∫sin(θ)
    float integral_cos;
    float elapsed;
    float start_omega;
    float previous_omega;
    float previous_current;
    float previous_cos;
    float previous_sin;
    float excitation;
    uint32_t count;
    bool has_sample;
    SysidStatistics statistics;
    SysidStatistics block;
    SysidStatistics previous_block;
    float current_history[SYSID_MAX_CURRENT_DELAY + 1U];
    float validation_fitness;
    uint32_t rejected_windows;
    uint8_t history_index;
    uint8_t history_count;
    bool initialized;
    bool sliding_window;
    SysidStatus validation_status;
  } SysidObject;

  typedef struct
  {
    SysidConfig config;
    SysidModel model;
    float current_history[SYSID_MAX_CURRENT_DELAY + 1U];
    float predicted;
    float initial;
    float elapsed;
    float previous_current;
    double error;
    double energy;
    uint32_t samples;
    uint32_t segments;
    uint8_t history_index;
    uint8_t history_count;
    bool active;
  } SysidPrediction;

  bool SysidInit(SysidObject *sysid, const SysidConfig *config);
  bool SysidUpdate(SysidObject *sysid, float current, float omega);
  bool SysidUpdateWithAngle(SysidObject *sysid, float current, float omega, float angle);
  bool SysidGetModel(const SysidObject *sysid, SysidModel *model);
  void SysidResetWindow(SysidObject *sysid);
  bool SysidPredictionInit(SysidPrediction *prediction, const SysidConfig *config,
                           const SysidModel *model);
  bool SysidPredictionUpdate(SysidPrediction *prediction, float current, float omega);
  bool SysidPredictionUpdateWithAngle(SysidPrediction *prediction, float current, float omega,
                                      float angle);
  bool SysidPredictionGetResult(const SysidPrediction *prediction, SysidModel *model);

#ifdef __cplusplus
}
#endif

#endif // ALG_SYSID_H
