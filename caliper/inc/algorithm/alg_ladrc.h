#ifndef ALG_LADRC_H
#define ALG_LADRC_H

#include <stdbool.h>
#include <stdint.h>

// LADRC 阶次枚举（1阶用于速度环，2阶用于位置环）
typedef enum
{
  kLadrcOrder1st = 1, // 1阶被控对象：2阶线性扩张状态观测器 (LESO)
  kLadrcOrder2nd = 2, // 2阶被控对象：3阶线性扩张状态观测器 (LESO)
} LadrcOrder;

// LADRC 控制器配置结构体
typedef struct
{
  LadrcOrder order;    // 控制器阶次（1阶或2阶）
  float omega_0;       // 观测器带宽（rad/s，> 0）
  float omega_c;       // 控制器带宽（rad/s，> 0）
  float b0;            // 控制增益估计值（> 0）
  float sampling_time; // 离散步长 h（s，> 0）
  float output_max;    // 输出对称限幅幅值（> 0）
} LadrcConfig;

// LADRC 控制器对象结构体（ZOH 离散实现，纯 C11、调用方分配）
typedef struct
{
  bool is_enabled;     // 使能标志
  bool has_sample;     // 是否已完成首帧无扰初始化
  LadrcOrder order;    // 控制器阶次
  float omega_0;       // 观测器带宽（rad/s）
  float omega_c;       // 控制器带宽（rad/s）
  float b0;            // 控制增益估计值
  float inv_b0;        // 1 / b0
  float sampling_time; // 离散步长 h（s）
  float output_max;    // 输出对称限幅幅值

  // ZOH 离散 LESO 增益与 LSEF 反馈增益
  float l1;
  float l2;
  float l3;
  float kp;
  float kd;

  // 扩张状态观测器状态与内部缓存
  float z1;        // 估计输出 y_hat
  float z2;        // 1阶时为总扰动 f_hat；2阶时为导数 y_dot_hat
  float z3;        // 2阶时为总扰动 f_hat；1阶时为 0
  float u_prev;       // 上一拍实际执行控制量（不含扰动抵消前馈，保留参考加速度前馈）
  float ff_dist_prev; // 上一拍扰动抵消前馈（重力/摩擦等）
  float reference;    // 最近一次参考输入
  float feedback;     // 最近一次测量反馈
  float output;       // 最近一次最终控制输出
} LadrcObject;

void LadrcConfigInit(LadrcConfig *config, LadrcOrder order, float omega_0,
                     float omega_c, float b0, float sampling_time,
                     float output_max);
bool LadrcInit(LadrcObject *ladrc, const LadrcConfig *config);
void LadrcReset(LadrcObject *ladrc);
bool LadrcSetBandwidth(LadrcObject *ladrc, float omega_0, float omega_c);
bool LadrcSetB0(LadrcObject *ladrc, float b0);
bool LadrcSetSamplingTime(LadrcObject *ladrc, float sampling_time);
bool LadrcSetPeriodMs(LadrcObject *ladrc, uint32_t period_ms);
void LadrcPeriodCallback(void *context, uint32_t period_ms);
float LadrcCalculate(LadrcObject *ladrc, float reference, float feedback);
float LadrcCalculateWithFeedforward(LadrcObject *ladrc, float reference,
                                    float ref_velocity, float ff_output,
                                    float feedback);
float LadrcCalculateFull(LadrcObject *ladrc, float reference, float ref_dot,
                         float ref_ddot, float ff_disturbance, float feedback);
void LadrcTrackOutput(LadrcObject *ladrc, float executed_output);
void LadrcTrackTotalOutput(LadrcObject *ladrc, float executed_total_output);

#endif // ALG_LADRC_H
