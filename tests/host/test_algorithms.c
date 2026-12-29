#include "alg_attitude.h"
#include "alg_chassis_kf.h"
#include "alg_conversion.h"
#include "alg_crc.h"
#include "alg_dob.h"
#include "alg_feedforward.h"
#include "alg_filter.h"
#include "alg_gravity_comp.h"
#include "alg_imu_ahrs.h"
#include "alg_imu_eskf.h"
#include "alg_kf.h"
#include "alg_kinetics.h"
#include "alg_ladrc.h"
#include "alg_lever_arm.h"
#include "alg_matrix.h"
#include "alg_pid.h"
#include "alg_power.h"
#include "alg_sysid.h"
#include "alg_trajectory.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

static void TestCrcAndConversion(void)
{
  // 标准测试向量 "123456789" 的 CRC16-Modbus 必须精确等于 0x4B37
  const uint8_t msg[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_CHECK(GetCrc16Modbus(msg, 9U) == 0x4B37U);

  uint8_t frame[11];
  memcpy(frame, msg, 9U);
  AppendCrc16Modbus(frame, sizeof(frame));
  TEST_CHECK(CheckCrc16Modbus(frame, sizeof(frame)));
  frame[3] ^= 0x01U;
  TEST_CHECK(!CheckCrc16Modbus(frame, sizeof(frame)));

  // MathWrap2Pi 极小负数边界不得溢出到 2π
  float w = MathWrap2Pi(-1.0e-9f);
  TEST_CHECK(w >= 0.0f && w < ALG_TWO_PI_F);
  TEST_CHECK_NEAR(MathAngleDiff(ALG_PI_F - 0.1f, -ALG_PI_F + 0.1f), -0.2f, 1e-4);
  TEST_CHECK_NEAR(RadianToDegree(ALG_PI_F), 180.0f, 1e-4);
}

static void TestFiltersAndMatrix(void)
{
  // 真 2 阶 Butterworth 低通阶跃收敛至 1.0，零 NaN/发散
  BiquadObject lpf;
  TEST_CHECK(!BiquadInitButterworthLpf(&lpf, 500.0f, 1000.0f)); // fc >= fs/2 拒绝
  TEST_CHECK(BiquadInitButterworthLpf(&lpf, 20.0f, 1000.0f));
  float y = 0.0f;
  for (int i = 0; i < 400; ++i)
  {
    y = BiquadUpdate(&lpf, 1.0f);
  }
  TEST_CHECK_NEAR(y, 1.0f, 1e-3);

  // Notch 拒绝 Inf/NaN 与非法 Q
  BiquadObject notch;
  TEST_CHECK(!BiquadInitNotch(&notch, 100.0f, INFINITY, 1000.0f));
  TEST_CHECK(BiquadInitNotch(&notch, 100.0f, 5.0f, 1000.0f));
  float ny = 0.0f;
  for (int i = 0; i < 500; ++i)
  {
    float s = sinf(ALG_TWO_PI_F * 100.0f * (float)i * 0.001f);
    ny = BiquadUpdate(&notch, s);
  }
  TEST_CHECK(fabsf(ny) < 0.05f);

  // 5 点中值滤波：去除孤立脉冲毛刺 + 穷举全部 5! = 120 种排列校验 6 比较器网络无误
  MedianFilterObject mf;
  TEST_CHECK(MedianFilterInit(&mf));
  const float seq[5] = {1.0f, 1.1f, 99.0f, 0.9f, 1.05f};
  float m_out = 0.0f;
  for (int i = 0; i < 5; ++i)
  {
    m_out = MedianFilterUpdate(&mf, seq[i]);
  }
  TEST_CHECK_NEAR(m_out, 1.05f, 1e-5);

  const float vals[5] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f};
  for (int i0 = 0; i0 < 5; ++i0)
  {
    for (int i1 = 0; i1 < 5; ++i1)
    {
      if (i1 == i0)
      {
        continue;
      }
      for (int i2 = 0; i2 < 5; ++i2)
      {
        if (i2 == i0 || i2 == i1)
        {
          continue;
        }
        for (int i3 = 0; i3 < 5; ++i3)
        {
          if (i3 == i0 || i3 == i1 || i3 == i2)
          {
            continue;
          }
          int i4 = 10 - i0 - i1 - i2 - i3;
          MedianFilterReset(&mf);
          (void)MedianFilterUpdate(&mf, vals[i0]);
          (void)MedianFilterUpdate(&mf, vals[i1]);
          (void)MedianFilterUpdate(&mf, vals[i2]);
          (void)MedianFilterUpdate(&mf, vals[i3]);
          float med = MedianFilterUpdate(&mf, vals[i4]);
          TEST_CHECK_NEAR(med, 3.0f, 1e-6);
        }
      }
    }
  }

  // Fhan TD 平滑跟踪
  TdNlObject td;
  TEST_CHECK(TdNlInit(&td, 50.0f, 0.005f));
  for (int i = 0; i < 500; ++i)
  {
    TEST_CHECK(TdNlUpdate(&td, 1.0f, 0.001f));
  }
  TEST_CHECK_NEAR(td.x1, 1.0f, 1e-2);

  // 矩阵 3x3 Cholesky 与尺度无关奇异判定
  float sym3[9] = {4.0f, 1.0f, 0.5f, 1.0f, 3.0f, 0.2f, 0.5f, 0.2f, 2.0f};
  float inv3[9] = {0};
  TEST_CHECK(AlgMatrixCholeskyInverse3x3(sym3, inv3) == kAlgMatrixOk);
  float eye00 = sym3[0] * inv3[0] + sym3[1] * inv3[3] + sym3[2] * inv3[6];
  float eye01 = sym3[0] * inv3[1] + sym3[1] * inv3[4] + sym3[2] * inv3[7];
  TEST_CHECK_NEAR(eye00, 1.0f, 1e-5);
  TEST_CHECK_NEAR(eye01, 0.0f, 1e-5);

  float tiny_diag[4] = {1.0e-5f, 0.0f, 0.0f, 1.0e-5f};
  float tiny_inv[4] = {0};
  AlgMatrix m_in, m_inv;
  AlgMatrixInit(&m_in, 2U, 2U, tiny_diag);
  AlgMatrixInit(&m_inv, 2U, 2U, tiny_inv);
  TEST_CHECK(AlgMatrixInverse(&m_in, &m_inv) == kAlgMatrixOk);
  TEST_CHECK_NEAR(tiny_inv[0], 1.0e5f, 1.0);
}

static void TestAttitudeEskfAhrs(void)
{
  // 验证大俯仰角下 BodyGyroToEulerRate 正确耦合
  Euler e = {.roll = 0.0f, .pitch = 0.5f, .yaw = 0.0f};
  float gyro[3] = {0.0f, 0.0f, 1.0f};
  EulerRate er = BodyGyroToEulerRate(e, gyro);
  TEST_CHECK_NEAR(er.yaw_rate, 1.0f / cosf(0.5f), 1e-4);

  // ESKF 协方差严格对称 + 倾斜姿态收敛 + ZUPT 零偏收敛
  ImuEskfObject eskf;
  TEST_CHECK(ImuEskfInit(&eskf, 0.001f, 9.80665f, NULL, NULL));
  float target_roll = 0.25f;
  float accel[3] = {0.0f, 9.80665f * sinf(target_roll), 9.80665f * cosf(target_roll)};
  float gyro_biased[3] = {0.0f, 0.0f, 0.02f};
  for (int i = 0; i < 1500; ++i)
  {
    TEST_CHECK(ImuEskfUpdate(&eskf, accel, gyro_biased, 0.001f) == kAlgMatrixOk);
    if ((i % 10) == 0)
    {
      TEST_CHECK(ImuEskfUpdateZupt(&eskf, gyro_biased, 1.0e-4f) == kAlgMatrixOk);
    }
  }
  Euler est = {0};
  float bias[3] = {0};
  ImuEskfGetState(&eskf, NULL, &est, NULL, bias);
  TEST_CHECK_NEAR(est.roll, target_roll, 0.02);
  TEST_CHECK_NEAR(bias[2], 0.02f, 0.005);
  for (int r = 0; r < 6; ++r)
  {
    TEST_CHECK(eskf.p[r * 6 + r] > 0.0f);
    for (int c = r + 1; c < 6; ++c)
    {
      TEST_CHECK_NEAR(eskf.p[r * 6 + c], eskf.p[c * 6 + r], 1e-6);
    }
  }

  // ESKF 动态 dt 按 step_dt/dt 等比缩放 Q（水平静止下 Yaw 零偏方差不受重力观测更新影响）
  ImuEskfObject eskf_1ms, eskf_2ms;
  TEST_CHECK(ImuEskfInit(&eskf_1ms, 0.001f, 9.80665f, NULL, NULL));
  TEST_CHECK(ImuEskfInit(&eskf_2ms, 0.001f, 9.80665f, NULL, NULL));
  float p55_init = eskf_1ms.p[5 * 6 + 5];
  float level_accel[3] = {0.0f, 0.0f, 9.80665f};
  float zero_gyro[3] = {0.0f, 0.0f, 0.0f};
  TEST_CHECK(ImuEskfUpdate(&eskf_1ms, level_accel, zero_gyro, 0.001f) == kAlgMatrixOk);
  TEST_CHECK(ImuEskfUpdate(&eskf_2ms, level_accel, zero_gyro, 0.002f) == kAlgMatrixOk);
  float dp_1ms = eskf_1ms.p[5 * 6 + 5] - p55_init;
  float dp_2ms = eskf_2ms.p[5 * 6 + 5] - p55_init;
  TEST_CHECK(dp_1ms > 0.0f);
  TEST_CHECK_NEAR(dp_2ms, 2.0f * dp_1ms, 1e-9);

  // ESKF 旋转激励下由 dq 直接导出 F_aa=R(dq)^T，协方差保持严格对称正定
  float spin_gyro[3] = {0.5f, -0.3f, 1.2f};
  for (int i = 0; i < 50; ++i)
  {
    TEST_CHECK(ImuEskfUpdate(&eskf_2ms, level_accel, spin_gyro, 0.002f) == kAlgMatrixOk);
  }
  for (int r = 0; r < 6; ++r)
  {
    TEST_CHECK(eskf_2ms.p[r * 6 + r] > 0.0f);
    for (int c = r + 1; c < 6; ++c)
    {
      TEST_CHECK_NEAR(eskf_2ms.p[r * 6 + c], eskf_2ms.p[c * 6 + r], 1e-6);
    }
  }

  // AHRS 非阻塞在线标定与输出
  ImuAhrsConfig acfg;
  ImuAhrsConfigInit(&acfg, 0.001f);
  acfg.calibration_samples = 50U;
  ImuAhrs ahrs;
  TEST_CHECK(ImuAhrsInit(&ahrs, &acfg));
  float flat_accel[3] = {0.0f, 0.0f, 9.80665f};
  float bias_gyro[3] = {0.01f, -0.02f, 0.03f};
  for (int i = 0; i < 60; ++i)
  {
    TEST_CHECK(ImuAhrsUpdate(&ahrs, flat_accel, bias_gyro, 0.001f));
  }
  ImuAhrsOutput out = {0};
  TEST_CHECK(ImuAhrsGetOutput(&ahrs, &out));
  TEST_CHECK(out.calibrated);
  TEST_CHECK_NEAR(out.gyro_body[2], 0.0f, 0.005);
}

static void TestControllers(void)
{
  // PID: 直接 i_out 积分、无扰调参、环绕角、饱和标志与 NaN 防护
  PidConfig pcfg;
  PidConfigInit(&pcfg);
  pcfg.kp = 1.0f;
  pcfg.ki = 2.0f;
  pcfg.kd = 0.05f;
  pcfg.d_lpf_alpha = 0.3f;
  pcfg.sampling_time = 0.001f;
  pcfg.output_max = 3.0f;
  pcfg.integral_max = 2.0f;
  pcfg.angle_wrap_enabled = true;

  PidObject pid;
  TEST_CHECK(PidInit(&pid, &pcfg));
  float out = PidCalculate(&pid, ALG_PI_F - 0.05f, -ALG_PI_F + 0.05f);
  TEST_CHECK(isfinite(out));
  // 跨 ±π 缝隙误差经 [-π, π) 折叠后约为 -0.10（而非 +6.18）
  TEST_CHECK_NEAR(pid.error, -0.10f, 1e-3);

  // 触发内部饱和并检查 is_saturated
  (void)PidCalculate(&pid, 0.0f, 0.0f);
  pcfg.angle_wrap_enabled = false;
  TEST_CHECK(PidInit(&pid, &pcfg));
  out = PidCalculate(&pid, 10.0f, 0.0f);
  TEST_CHECK_NEAR(out, 3.0f, 1e-5);
  TEST_CHECK(pid.is_saturated);

  // ki 拖为 0 再拖回，integral_max 保持不变
  TEST_CHECK(PidSetGains(&pid, 1.0f, 0.0f, 0.0f));
  TEST_CHECK(PidSetGains(&pid, 1.0f, 4.0f, 0.0f));
  TEST_CHECK_NEAR(pid.integral_max, 2.0f, 1e-6);

  // NaN 输入清零饱和标志且安全输出 0
  TEST_CHECK(PidCalculate(&pid, NAN, 0.0f) == 0.0f);
  TEST_CHECK(!pid.is_saturated);

  // LADRC 2 阶环绕角与双语义前馈（ref_accel_ff 与 dist_ff）
  LadrcConfig lcfg;
  LadrcConfigInit(&lcfg, kLadrcOrder2nd, 0.001f);
  lcfg.omega_0 = 80.0f;
  lcfg.omega_c = 20.0f;
  lcfg.b0 = 10.0f;
  lcfg.output_max = 10.0f;
  lcfg.angle_wrap_enabled = true;
  LadrcObject ladrc;
  TEST_CHECK(LadrcInit(&ladrc, &lcfg));
  float u1 = LadrcCalculateFull(&ladrc, ALG_PI_F - 0.05f, -ALG_PI_F + 0.05f, 2.0f, 1.0f);
  TEST_CHECK(isfinite(u1));
  TEST_CHECK(LadrcSetDt(&ladrc, 0.002f));
  TEST_CHECK(LadrcSetB0(&ladrc, 12.0f));

  // LADRC 2 阶速度辅助降阶 ESO（LadrcCalculateWithVelocity）：抗常值未知扰动 + 环绕角 + 拒 1 阶
  LadrcConfig lcfg_1st;
  LadrcConfigInit(&lcfg_1st, kLadrcOrder1st, 0.001f);
  LadrcObject ladrc_1st;
  TEST_CHECK(LadrcInit(&ladrc_1st, &lcfg_1st));
  TEST_CHECK(LadrcCalculateWithVelocity(&ladrc_1st, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) == 0.0f);

  LadrcConfig vcfg;
  LadrcConfigInit(&vcfg, kLadrcOrder2nd, 0.001f);
  vcfg.omega_0 = 60.0f;
  vcfg.omega_c = 15.0f;
  vcfg.b0 = 10.0f;
  vcfg.output_max = 10.0f;
  vcfg.angle_wrap_enabled = false;
  LadrcObject vladrc;
  TEST_CHECK(LadrcInit(&vladrc, &vcfg));

  float y_pos = 0.0f;
  float y_vel = 0.0f;
  const float dist_true = -15.0f;
  for (int i = 0; i < 2000; ++i)
  {
    float u_cmd = LadrcCalculateWithVelocity(&vladrc, 1.0f, y_pos, 0.0f, y_vel, 0.0f, 0.0f);
    float acc = 10.0f * u_cmd + dist_true;
    y_pos += y_vel * 0.001f + 0.5f * acc * 0.001f * 0.001f;
    y_vel += acc * 0.001f;
  }
  TEST_CHECK_NEAR(y_pos, 1.0f, 1e-2);
  TEST_CHECK_NEAR(y_vel, 0.0f, 1e-2);
  TEST_CHECK_NEAR(vladrc.z3, dist_true, 0.1);

  // 环绕角跨 ±π 缝隙最短路径符号校验
  LadrcReset(&vladrc);
  LadrcSetAngleWrap(&vladrc, true);
  float u_wrap = LadrcCalculateWithVelocity(&vladrc, ALG_PI_F - 0.05f, -ALG_PI_F + 0.05f, 0.0f,
                                            0.0f, 0.0f, 0.0f);
  TEST_CHECK(u_wrap < 0.0f);

  // DOB + Feedforward + GravityComp
  DobConfig dcfg = {.j_motor = 1e-4f,
                    .j_load = 2e-3f,
                    .reduction_ratio = 1.0f,
                    .torque_constant = 0.5f,
                    .sampling_time = 0.001f,
                    .filter_cutoff_hz = 30.0f,
                    .max_compensation = 5.0f};
  DobObject dob;
  TEST_CHECK(DobInit(&dob, &dcfg));
  TEST_CHECK(isfinite(DobUpdate(&dob, 1.0f, 0.5f)));

  GimbalFeedforwardConfig fcfg;
  GimbalFeedforwardConfigInit(&fcfg);
  fcfg.ka_acc = 0.5f;
  fcfg.kc_coulomb = 0.2f;
  fcfg.output_ff_limit = 1.0f;
  GimbalFeedforward ff;
  TEST_CHECK(GimbalFeedforwardInit(&ff, &fcfg));
  GimbalFeedforwardOutput ffo = GimbalFeedforwardCalculate(&ff, 1.0f, 5.0f, 0.0f, 0.001f);
  TEST_CHECK(fabsf(ffo.output_ff) <= 1.0f + 1e-5f);
  TEST_CHECK_NEAR(ffo.accel_ff + ffo.dist_ff, ffo.output_ff, 1e-5); // 联合缩放守恒

  // GravityComp 二分 LUT + 3D 有限值校验
  const float lut_a[3] = {-0.5f, 0.0f, 0.5f};
  const float lut_t[3] = {-1.0f, 0.0f, 2.0f};
  GravityCompConfig gcfg;
  GravityCompConfigInit(&gcfg);
  gcfg.enable_gravity = true;
  gcfg.kg_gravity = 1.0f;
  gcfg.spring_mode = kSpringCompLookupTable;
  gcfg.lut_angles = lut_a;
  gcfg.lut_torques = lut_t;
  gcfg.lut_count = 3U;
  GravityCompOutput gout = GravityCompCalculate(&gcfg, 0.25f);
  TEST_CHECK_NEAR(gout.spring_torque, 1.0f, 1e-5);
  GravityCompOutput bad3d = GravityCompCalculate3D(&gcfg, 0.0f, NAN, 1.0f);
  TEST_CHECK(bad3d.gravity_torque == 0.0f);
}

static void TestKineticsChassisKfPowerSysid(void)
{
  // Kinetics: 正逆运动学精确往返 + 退饱和 + 舵轮速度修正
  Chassis chassis;
  TEST_CHECK(ChassisInit(&chassis, kMecanumWheel));
  TEST_CHECK(ChassisSetParams(&chassis, 0.2f, 0.2f));
  TEST_CHECK(ChassisSetVelocity(&chassis, 1.5f, -0.8f, 2.0f));
  ChassisUpdateState(&chassis);
  ChassisVelocityEstimate est = {0};
  TEST_CHECK(ChassisEstimateVelocity(&chassis, chassis.state.wheel_speed, NULL, 0.0f, 0.0f, &est));
  TEST_CHECK_NEAR(est.velocity.vx, 1.5f, 1e-4);
  TEST_CHECK_NEAR(est.velocity.vy, -0.8f, 1e-4);
  TEST_CHECK_NEAR(est.velocity.omega, 2.0f, 1e-4);
  ChassisDesaturate(&chassis.state, 1.0f);
  for (int i = 0; i < 4; ++i)
  {
    TEST_CHECK(fabsf(chassis.state.wheel_speed[i]) <= 1.0f + 1e-5f);
  }

  // 舵轮 4 轮时间同步协调（等比例 steer_sync、预转向降速 align_scale 与 ±90° 滞回防抖）
  Chassis steer_ch;
  TEST_CHECK(ChassisInit(&steer_ch, kSteerWheel));
  TEST_CHECK(ChassisSetParams(&steer_ch, 0.25f, 0.25f));
  SteerSetpoint ssp;
  const float zero_ang[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  SteerSetpointReset(&ssp, zero_ang);
  TEST_CHECK(ChassisSetVelocity(&steer_ch, 1.0f, 1.0f, 2.0f));

  // 先用理想目标算各轮总转向角（全为锐角，零翻转）
  Chassis ideal_steer = steer_ch;
  TEST_CHECK(ChassisSetWheelAngleFeedback(&ideal_steer, zero_ang));
  ChassisUpdateState(&ideal_steer);

  TEST_CHECK(SteerSetpointUpdate(&ssp, &steer_ch, 20.0f, 2.0f, 0.15f, 0.01f));
  float ref_ratio = -1.0f;
  float max_step = 0.0f;
  for (int i = 0; i < 4; ++i)
  {
    float total_da = MathWrapPi(ideal_steer.state.wheel_angle[i]);
    float applied_da = MathWrapPi(ssp.wheels.wheel_angle[i]);
    if (fabsf(applied_da) > max_step)
    {
      max_step = fabsf(applied_da);
    }
    if (fabsf(total_da) > 0.05f)
    {
      float ratio = applied_da / total_da;
      if (ref_ratio < 0.0f)
      {
        ref_ratio = ratio;
      }
      TEST_CHECK_NEAR(ratio, ref_ratio, 1e-4);
    }
    // 剩余舵角误差 > 0.25 rad 时，align_scale < 1 应抑制驱动速度增量
    TEST_CHECK(fabsf(ssp.wheels.wheel_speed[i]) <= 0.20f + 1e-4f);
  }
  TEST_CHECK_NEAR(max_step, 0.02f, 1e-5);

  // ±90° 滞回测试：当前正向 wheel_speed > 0 且角度为 0，93° 落在 90°+0.15 rad 内不得翻转，105° 才翻转
  SteerSetpointReset(&ssp, zero_ang);
  for (int i = 0; i < 4; ++i)
  {
    ssp.wheels.wheel_speed[i] = 1.0f;
  }
  float ang_93 = 93.0f * ALG_PI_F / 180.0f;
  TEST_CHECK(ChassisSetVelocity(&steer_ch, cosf(ang_93), sinf(ang_93), 0.0f));
  TEST_CHECK(SteerSetpointUpdate(&ssp, &steer_ch, 100.0f, 100.0f, 0.15f, 0.01f));
  TEST_CHECK(ssp.wheels.wheel_angle[0] > 0.0f);
  TEST_CHECK(ssp.wheels.wheel_speed[0] > 0.0f);

  SteerSetpointReset(&ssp, zero_ang);
  for (int i = 0; i < 4; ++i)
  {
    ssp.wheels.wheel_speed[i] = 1.0f;
  }
  float ang_105 = 105.0f * ALG_PI_F / 180.0f;
  TEST_CHECK(ChassisSetVelocity(&steer_ch, cosf(ang_105), sinf(ang_105), 0.0f));
  TEST_CHECK(SteerSetpointUpdate(&ssp, &steer_ch, 300.0f, 300.0f, 0.15f, 0.01f));
  TEST_CHECK(ssp.wheels.wheel_angle[0] < 0.0f);
  TEST_CHECK(ssp.wheels.wheel_speed[0] < 0.0f);

  // ChassisSpeedKf2D 6 态联合科里奥利融合：高速小陀螺(10 rad/s) + 固联加速度计零偏无泄漏 + 梯形里程计
  ChassisSpeedKfConfig kcfg;
  ChassisSpeedKfConfigInit(&kcfg);
  ChassisSpeedKf2D ckf;
  TEST_CHECK(ChassisSpeedKf2DInit(&ckf, &kcfg));
  const float world_vx_true = 1.5f;
  const float world_vy_true = -0.5f;
  const float omega_spin = 10.0f;
  const float bx_true = 0.35f;
  const float by_true = -0.25f;
  const float kf_dt = 0.002f;
  const int kf_steps = 1500; // 3.0 s，旋转约 4.8 圈
  float last_yaw = 0.0f;
  for (int i = 1; i <= kf_steps; ++i)
  {
    float t = (float)i * kf_dt;
    float yaw = omega_spin * t;
    last_yaw = yaw;
    float cy = cosf(yaw);
    float sy = sinf(yaw);
    float vb_x = cy * world_vx_true + sy * world_vy_true;
    float vb_y = -sy * world_vx_true + cy * world_vy_true;
    // 世界系匀速直线运动 => 体坐标系真实惯性加速度为 0，IMU 读数仅为体固联零偏
    TEST_CHECK(
        ChassisSpeedKf2DUpdate(&ckf, vb_x, vb_y, bx_true, by_true, omega_spin, yaw, false, kf_dt));
  }
  float est_wvx = cosf(last_yaw) * ckf.vx - sinf(last_yaw) * ckf.vy;
  float est_wvy = sinf(last_yaw) * ckf.vx + cosf(last_yaw) * ckf.vy;
  TEST_CHECK_NEAR(est_wvx, world_vx_true, 0.05);
  TEST_CHECK_NEAR(est_wvy, world_vy_true, 0.05);
  TEST_CHECK_NEAR(ckf.bx, bx_true, 0.05);
  TEST_CHECK_NEAR(ckf.by, by_true, 0.05);
  TEST_CHECK_NEAR(ckf.world_px, world_vx_true * (float)kf_steps * kf_dt, 0.15);
  TEST_CHECK_NEAR(ckf.world_py, world_vy_true * (float)kf_steps * kf_dt, 0.15);
  for (int r = 0; r < 6; ++r)
  {
    TEST_CHECK(ckf.p[r * 6 + r] > 0.0f);
    for (int c = r + 1; c < 6; ++c)
    {
      TEST_CHECK_NEAR(ckf.p[r * 6 + c], ckf.p[c * 6 + r], 1e-6);
    }
  }

  // 通用 KF: 拒绝 NaN 观测 & 支持 z==NULL 纯预测
  float ws[128];
  KfObject kf;
  TEST_CHECK(KfInit(&kf, 2U, 0U, 1U, ws, KfWorkspaceSize(2U, 0U, 1U)));
  float z_nan[1] = {NAN};
  TEST_CHECK(KfUpdate(&kf, z_nan) != kAlgMatrixOk);
  TEST_CHECK(KfStep(&kf, NULL, NULL) == kAlgMatrixOk); // 纯预测不报错

  // Power: 被动损耗预留保证同域高优先级不透支总预算
  PowerMotorModel m = {
      .copper_loss = 0.2f, .torque_constant = 0.3f, .iron_loss = 0.02f, .idle_loss = 5.0f};
  PowerChannelInput chs[2] = {
      {.model = m,
       .desired_command = 10.0f,
       .omega = 10.0f,
       .weight = 1.0f,
       .supply_domain = kPowerSupplyChassis24V,
       .command_domain = kPowerCommandTorque,
       .priority = 0U},
      {.model = m,
       .desired_command = 10.0f,
       .omega = 20.0f, // 被动损耗 = 0.02*400 + 5 = 13 W
       .weight = 1.0f,
       .supply_domain = kPowerSupplyChassis24V,
       .command_domain = kPowerCommandCurrent,
       .priority = 1U},
  };
  PowerMultiAllocResult pres;
  TEST_CHECK(PowerAllocateByDomain(chs, 2U, kPowerSupplyChassis24V, 35.0f, NULL, NULL, &pres));
  TEST_CHECK(pres.domain_total_power <= 35.0f + 0.05f);

  // 混象限（驱动 + 制动）等比例缩放保持方向一致且不超预算
  PowerMotorModel mods[2] = {m, m};
  float u_des[2] = {8.0f, -6.0f};
  float omegas[2] = {10.0f, 10.0f};
  float u_out[2] = {0};
  float p_tot = PowerAllocate(mods, u_des, omegas, NULL, 2U, 25.0f, kPowerAllocProportional, u_out);
  TEST_CHECK(p_tot <= 25.0f + 0.05f);
  TEST_CHECK_NEAR(u_out[0] / u_des[0], u_out[1] / u_des[1], 1e-4);

  // Sysid 4 参数与重力模式初始化及运行无 NaN
  SysidConfig scfg = {.sampling_time = 0.001f,
                      .window_time = 0.02f,
                      .current_scale = 10.0f,
                      .omega_scale = 10.0f,
                      .memory_time = 2.0f,
                      .method = kSysidSubspace,
                      .minimum_speed = 0.2f,
                      .current_delay_samples = 0U,
                      .gravity_mode = kSysidGravityCosSin};
  SysidObject sysid;
  TEST_CHECK(SysidInit(&sysid, &scfg));
  for (int i = 0; i < 100; ++i)
  {
    float t = (float)i * 0.001f;
    (void)SysidUpdateWithAngle(&sysid, 1.5f + 0.5f * sinf(10.0f * t), 3.0f + 0.5f * cosf(10.0f * t),
                               t);
  }
  TEST_CHECK(isfinite(sysid.coefficient[0]));
}

int main(void)
{
  TestCrcAndConversion();
  TestFiltersAndMatrix();
  TestAttitudeEskfAhrs();
  TestControllers();
  TestKineticsChassisKfPowerSysid();
  printf("test_algorithms passed.\n");
  return 0;
}
