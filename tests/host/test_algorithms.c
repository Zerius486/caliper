#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_crc.h"
#include "alg_dob.h"
#include "alg_euler.h"
#include "alg_feedforward.h"
#include "alg_gravity_comp.h"
#include "alg_imu_ekf.h"
#include "alg_imu_eskf.h"
#include "alg_kf.h"
#include "alg_kinetics.h"
#include "alg_lpf.h"
#include "alg_matrix.h"
#include "alg_median.h"
#include "alg_motion.h"
#include "alg_notch.h"
#include "alg_pid.h"
#include "alg_power.h"
#include "alg_quaternion.h"
#include "alg_sysid.h"
#include "alg_td_nl.h"
#include "stm32h7xx_hal.h"

static bool NearF(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

static void TestPidAndTd(void)
{
  PidConfig cfg = {
      .kp = 2.0f,
      .ki = 1.0f,
      .kd = 0.0f,
      .sampling_time = 0.01f,
      .is_derivativeonfeedback_enabled = true,
      .is_feedforward_enabled = false,
      .kff = 0.0f,
      .is_antiwindup_enabled = true,
      .output_max = 5.0f,
      .integral_max = 3.0f,
      .is_deadband_enabled = true,
      .deadband_threshold = 0.05f,
      .is_integralseparate_enabled = true,
      .integral_separate_threshold = 2.0f,
  };
  PidObject pid;
  PidInit(&pid, &cfg);

  /* Output deadband suppresses small PID output */
  float out_db = PidCalculate(&pid, 1.0f, 0.98f);
  assert(NearF(out_db, 0.0f, 1e-6f));
  PidReset(&pid);

  /* Large error (> integral_separate_threshold=2.0) clamps output, sets is_saturated, and skips integration */
  float out_sat = PidCalculate(&pid, 10.0f, 0.0f);
  assert(NearF(out_sat, 5.0f, 1e-5f));
  assert(pid.is_saturated);
  assert(pid.raw_output > 5.0f);
  assert(NearF(pid.error_sum, 0.0f, 1e-6f));

  /* Moderate error integrates and respects output tracking */
  float out_mid = PidCalculate(&pid, 1.0f, 0.0f);
  assert(out_mid > 2.0f);
  assert(!pid.is_saturated);
  assert(pid.error_sum > 0.0f);
  PidTrackOutput(&pid, -0.5f, 100.0f);

  assert(PidSetGains(&pid, 3.0f, 0.5f, 0.1f));
  assert(!PidSetGains(&pid, NAN, 0.0f, 0.0f));
  assert(NearF(PidCalculate(&pid, NAN, 0.0f), 0.0f, 1e-6f));
  assert(!pid.is_saturated);

  /* integral_max is integral output magnitude limit (independent of ki) and preserved across ki: 2 -> 0 -> 4 */
  PidConfig ilim_cfg = {
      .kp = 0.0f,
      .ki = 10.0f,
      .kd = 0.0f,
      .sampling_time = 0.05f,
      .is_antiwindup_enabled = true,
      .output_max = 20.0f,
      .integral_max = 2.0f,
  };
  PidObject pid_ilim;
  PidInit(&pid_ilim, &ilim_cfg);
  for (int i = 0; i < 20; ++i)
  {
    (void)PidCalculate(&pid_ilim, 1.0f, 0.0f);
  }
  assert(NearF(pid_ilim.ki * pid_ilim.error_sum, 2.0f, 1e-4f));
  assert(NearF(pid_ilim.output, 2.0f, 1e-4f));
  assert(PidSetGains(&pid_ilim, 1.0f, 2.0f, 0.0f));
  assert(NearF(pid_ilim.integral_max, 2.0f, 1e-6f));
  assert(PidSetGains(&pid_ilim, 1.0f, 0.0f, 0.0f));
  assert(NearF(pid_ilim.error_sum, 0.0f, 1e-6f));
  assert(NearF(pid_ilim.integral_max, 2.0f, 1e-6f));
  assert(PidSetGains(&pid_ilim, 1.0f, 4.0f, 0.0f));
  assert(NearF(pid_ilim.integral_max, 2.0f, 1e-6f));

  /* PidTrackOutput respects integral output bound */
  PidTrackOutput(&pid_ilim, 100.0f, 100.0f);
  assert(NearF(pid_ilim.ki * pid_ilim.error_sum, 2.0f, 1e-4f));

  PidReset(&pid);
  assert(NearF(pid.error_sum, 0.0f, 1e-6f));
  assert(NearF(pid.output, 0.0f, 1e-6f));
  assert(NearF(pid.raw_output, 0.0f, 1e-6f));
  assert(!pid.is_saturated);

  /* Nonlinear TD step convergence */
  TdNlObject td_nl;
  TdNlInit(&td_nl, 50.0f, 0.01f);
  for (int i = 0; i < 600; ++i)
  {
    TdNlUpdate(&td_nl, -1.5f, 0.002f);
  }
  assert(NearF(td_nl.x1, -1.5f, 1e-2f));
  assert(NearF(td_nl.x2, 0.0f, 1e-2f));
}

static void TestFilters(void)
{
  /* 1st and 2nd order LPF */
  Lpf1stObject lpf1;
  Lpf1stInit(&lpf1, 0.2f);
  float y1 = 0.0f;
  for (int i = 0; i < 200; ++i)
  {
    y1 = Lpf1stUpdate(&lpf1, 3.0f);
  }
  assert(NearF(y1, 3.0f, 1e-4f));

  Lpf2ndObject lpf2;
  Lpf2ndInit(&lpf2, 0.5f, 0.2f);
  float y2 = 0.0f;
  for (int i = 0; i < 200; ++i)
  {
    y2 = Lpf2ndUpdate(&lpf2, -2.0f);
  }
  assert(NearF(y2, -2.0f, 1e-3f));

  /* Notch filter attenuates f0=100Hz at fs=1000Hz while passing DC/low freq */
  NotchFilterObject notch;
  NotchFilterInit(&notch, 100.0f, 5.0f, 1000.0f);
  float dc_out = 0.0f;
  for (int i = 0; i < 300; ++i)
  {
    dc_out = NotchFilterProcess(&notch, 1.0f);
  }
  assert(NearF(dc_out, 1.0f, 1e-3f));

  NotchFilterInit(&notch, 100.0f, 5.0f, 1000.0f);
  float peak_notch = 0.0f;
  for (int i = 0; i < 600; ++i)
  {
    float s = sinf(2.0f * (float)M_PI * 100.0f * ((float)i / 1000.0f));
    float out = NotchFilterProcess(&notch, s);
    if (i >= 400)
    {
      peak_notch = fmaxf(peak_notch, fabsf(out));
    }
  }
  assert(peak_notch < 0.05f);

  /* Median filter rejects single-sample spike */
  MedianFilterObject med;
  MedianFilterInit(&med, 1.0f);
  assert(NearF(MedianFilterUpdate(&med, 1.0f), 1.0f, 1e-6f));
  assert(NearF(MedianFilterUpdate(&med, 100.0f), 1.0f, 1e-6f));
  assert(NearF(MedianFilterUpdate(&med, 1.0f), 1.0f, 1e-6f));
}

static void TestDobAndFeedforward(void)
{
  DobConfig dob_cfg = {
      .J_motor = 0.002f,
      .J_load = 0.008f,
      .reduction_ratio = 2.0f,
      .torque_constant = 0.5f,
      .sampling_time = 0.001f,
      .filter_cutoff_hz = 30.0f,
      .max_compensation = 4.0f,
  };
  DobObject dob;
  assert(DobInit(&dob, &dob_cfg));
  assert(!DobInit(&dob, NULL));

  /* Steady speed with constant 1.5 A current => estimated disturbance = 0.75 Nm => comp = 1.5 A */
  float comp = 0.0f;
  for (int i = 0; i < 200; ++i)
  {
    comp = DobUpdate(&dob, 1.5f, 5.0f);
  }
  assert(NearF(comp, 1.5f, 0.05f));

  /* Saturation limit check */
  for (int i = 0; i < 200; ++i)
  {
    comp = DobUpdate(&dob, 10.0f, 5.0f);
  }
  assert(NearF(comp, 4.0f, 1e-5f));
  DobReset(&dob);
  assert(NearF(dob.compensation_current, 0.0f, 1e-6f));

  /* GimbalFeedforward */
  GimbalFeedforwardConfig ff_cfg = {
      .enabled = true,
      .enable_velocity_ff = true,
      .enable_dynamic_ff = true,
      .enable_gravity_ff = true,
      .kv_vel = 0.9f,
      .ka_acc = 0.05f,
      .kv_viscous = 0.1f,
      .kc_coulomb = 0.2f,
      .coulomb_smooth_omega = 0.1f,
      .kg_gravity = 0.5f,
      .gravity_zero_angle = 0.0f,
      .omega_ff_limit = 10.0f,
      .acc_ff_limit = 50.0f,
      .output_ff_limit = 3.0f,
      .lpf_cutoff_hz = 0.0f,
  };
  GimbalFeedforward ff;
  GimbalFeedforwardInit(&ff, &ff_cfg);
  GimbalFeedforwardOutput out = GimbalFeedforwardCalculate(&ff, 2.0f, 10.0f, 0.0f, 0.001f);
  assert(NearF(out.omega_ff, 1.8f, 1e-4f));
  /* output_ff = 0.05*10 + 0.1*2 + 0.2*tanh(20) + 0.5*cos(0) ~= 1.4 */
  assert(NearF(out.accel_ff, 0.5f, 1e-4f));
  assert(NearF(out.dist_ff, 0.9f, 0.02f));
  assert(NearF(out.output_ff, 1.4f, 0.02f));

  GimbalFeedforwardSetEnabled(&ff, false);
  out = GimbalFeedforwardCalculate(&ff, 2.0f, 10.0f, 0.0f, 0.001f);
  assert(NearF(out.omega_ff, 0.0f, 1e-6f));
  assert(NearF(out.accel_ff, 0.0f, 1e-6f));
  assert(NearF(out.dist_ff, 0.0f, 1e-6f));
  assert(NearF(out.output_ff, 0.0f, 1e-6f));

  SysidModel ready_model = {.inertia = 0.02f,
                            .viscous = 0.03f,
                            .friction = 0.1f,
                            .gravity_amplitude = 0.8f,
                            .gravity_zero_angle = 0.25f,
                            .status = kSysidModelReady};
  assert(GimbalFeedforwardLoadSysidModel(&ff, &ready_model, 0.5f));
  assert(NearF(ff.config.ka_acc, 0.01f, 1e-5f));
  assert(NearF(ff.config.kv_viscous, 0.015f, 1e-5f));
  assert(NearF(ff.config.kc_coulomb, 0.05f, 1e-5f));
  assert(NearF(ff.config.kg_gravity, 0.4f, 1e-5f));
  assert(NearF(ff.config.gravity_zero_angle, 0.25f, 1e-5f));
}

static void TestAttitudeKfAndEkf(void)
{
  Euler e_in = {.roll = 0.2f, .pitch = -0.15f, .yaw = 0.7f};
  Quaternion q = EulerToQuaternion(e_in);
  q = QuaternionNormalize(q);
  float norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  assert(NearF(norm, 1.0f, 1e-5f));

  Euler e_out = QuaternionToEuler(q);
  assert(NearF(e_out.roll, e_in.roll, 1e-4f));
  assert(NearF(e_out.pitch, e_in.pitch, 1e-4f));
  assert(NearF(e_out.yaw, e_in.yaw, 1e-4f));

  /* 1D Kalman Filter converging to constant measurement 5.0 */
  KfObject kf;
  uint32_t ws_size = KfWorkspaceSize(1U, 0U, 1U);
  float ws[64];
  assert(ws_size <= 64U);
  assert(KfInit(&kf, 1U, 0U, 1U, ws, ws_size) == 0);
  kf.f_data[0] = 1.0f;
  kf.h_data[0] = 1.0f;
  kf.q_data[0] = 1.0e-4f;
  kf.r_data[0] = 0.01f;
  kf.p_data[0] = 1.0f;
  kf.xhat_data[0] = 0.0f;
  float z = 5.0f;
  for (int i = 0; i < 200; ++i)
  {
    assert(KfStep(&kf, NULL, &z) == kAlgMatrixOk);
  }
  assert(NearF(kf.xhat_data[0], 5.0f, 0.05f));
  assert(kf.p_data[0] > 0.0f);

  /* IMU EKF tilted roll tracking + ZUPT yaw bias observability */
  ImuEkfObject ekf;
  assert(ImuEkfInit(&ekf, 0.002f, 9.81f) == 0);
  float g[3] = {0.0f, 0.0f, 0.0f};
  float roll_true = 0.3f;
  float a[3] = {0.0f, 9.81f * sinf(roll_true), 9.81f * cosf(roll_true)};
  for (int i = 0; i < 1500; ++i)
  {
    assert(ImuEkfStep(&ekf, g, a) == kAlgMatrixOk);
  }
  float r = 0.0f, p = 0.0f, y = 0.0f;
  ImuEkfGetEuler(&ekf, &r, &p, &y);
  assert(isfinite(r) && isfinite(p) && isfinite(y));
  assert(NearF(r, roll_true, 0.05f));

  float g_bias_meas[3] = {0.01f, -0.02f, 0.05f};
  for (int i = 0; i < 200; ++i)
  {
    assert(ImuEkfUpdateZupt(&ekf, g_bias_meas, 1.0e-4f) == kAlgMatrixOk);
  }
  float ekf_bias[3] = {0};
  ImuEkfGetGyroBias(&ekf, ekf_bias);
  assert(NearF(ekf_bias[2], 0.05f, 0.005f));

  /* IMU ESKF: tilted roll/pitch convergence, singularity-free +-90 deg pitch, and ZUPT */
  ImuEskfObject eskf;
  assert(ImuEskfInit(&eskf, 0.002f, 9.81f) == 0);
  for (int i = 0; i < 1500; ++i)
  {
    assert(ImuEskfStep(&eskf, g, a) == kAlgMatrixOk);
  }
  float es_r = 0.0f, es_p = 0.0f, es_y = 0.0f;
  ImuEskfGetEuler(&eskf, &es_r, &es_p, &es_y);
  assert(isfinite(es_r) && isfinite(es_p) && isfinite(es_y));
  assert(NearF(es_r, roll_true, 0.05f));

  /* Pitch passing through +90 deg remains finite and unit-norm */
  ImuEskfSetEuler(&eskf, 0.0f, 1.45f, 0.0f);
  float g_pitch_up[3] = {0.0f, 0.5f, 0.0f};
  float a_vert[3] = {-9.81f, 0.0f, 0.0f};
  for (int i = 0; i < 250; ++i)
  {
    assert(ImuEskfStep(&eskf, g_pitch_up, a_vert) == kAlgMatrixOk);
    Quaternion sq = ImuEskfGetQuaternion(&eskf);
    assert(isfinite(sq.w) && isfinite(sq.x) && isfinite(sq.y) && isfinite(sq.z));
    assert(NearF(sq.w * sq.w + sq.x * sq.x + sq.y * sq.y + sq.z * sq.z, 1.0f,
                 1e-4f));
  }

  /* ESKF ZUPT yaw bias convergence */
  ImuEskfReset(&eskf);
  float a_level[3] = {0.0f, 0.0f, 9.81f};
  for (int i = 0; i < 200; ++i)
  {
    assert(ImuEskfStep(&eskf, g_bias_meas, a_level) == kAlgMatrixOk);
    assert(ImuEskfUpdateZupt(&eskf, g_bias_meas, 1.0e-4f) == kAlgMatrixOk);
  }
  float eskf_bias[3] = {0};
  ImuEskfGetGyroBias(&eskf, eskf_bias);
  assert(NearF(eskf_bias[0], 0.01f, 0.005f));
  assert(NearF(eskf_bias[1], -0.02f, 0.005f));
  assert(NearF(eskf_bias[2], 0.05f, 0.005f));
}

static void TestChassisKineticsAndMotion(void)
{
  /* Mecanum & Omni & Steer forward/inverse consistency */
  ChassisType types[3] = {kMecanumWheel, kOmniWheel, kSteerWheel};
  for (int t = 0; t < 3; ++t)
  {
    Chassis ch;
    ChassisInit(&ch, types[t]);
    ChassisSetParams(&ch, 0.2f, 0.2f);
    ChassisSetVelocity(&ch, 1.2f, -0.5f, 0.8f);
    ChassisUpdateState(&ch);

    ChassisVelocity est = {0};
    float residual = 0.0f;
    assert(ChassisEstimateVelocity(&ch, ch.state.wheel_speed,
                                   ch.state.wheel_angle, 0.8f, 0.5f, &est,
                                   &residual));
    assert(NearF(est.vx, 1.2f, 1e-3f));
    assert(NearF(est.vy, -0.5f, 1e-3f));
    assert(NearF(est.omega, 0.8f, 1e-3f));
    assert(residual < 1e-3f);
  }

  /* MotionRamp rate limiting */
  MotionRamp ramp = {.value = 0.0f};
  float v1 = MotionRampUpdate(&ramp, 10.0f, 2.0f, 4.0f, 0.1f);
  assert(NearF(v1, 0.2f, 1e-5f));
  float v2 = MotionRampUpdate(&ramp, -10.0f, 2.0f, 4.0f, 0.1f);
  assert(NearF(v2, -0.2f, 1e-5f));

  /* MotionTrajectory quintic convergence */
  MotionTrajectory traj;
  MotionTrajectoryReset(&traj, 0.0f, 0.5f);
  for (int i = 0; i < 100; ++i)
  {
    MotionTrajectoryUpdate(&traj, 2.0f, 0.01f);
  }
  assert(NearF(traj.position, 2.0f, 1e-4f));
  assert(NearF(traj.velocity, 0.0f, 1e-4f));
  assert(NearF(traj.acceleration, 0.0f, 1e-4f));

  /* SteerSpeedCorrect cosine cubic attenuation */
  ChassisState st = {.wheel_speed = {2.0f, 2.0f, 2.0f, 2.0f}, .wheel_angle = {0.0f, 0.0f, 0.0f, 0.0f}};
  float actual_ang[4] = {0.0f, (float)M_PI / 3.0f, (float)M_PI / 2.0f, 0.0f};
  float out_spd[4] = {0};
  SteerSpeedCorrect(&st, actual_ang, 1.0f, out_spd);
  assert(NearF(out_spd[0], 2.0f, 1e-4f));
  assert(NearF(out_spd[1], 2.0f * powf(0.5f, 3.0f), 1e-3f));
  assert(NearF(out_spd[2], 0.0f, 1e-4f));

  /* ChassisSpeedKf with valid & invalid wheel feedback */
  ChassisSpeedKfConfig kf_cfg;
  ChassisSpeedKfConfigInit(&kf_cfg, 0.002f);
  ChassisSpeedKf speed_kf;
  assert(ChassisSpeedKfInit(&speed_kf, &kf_cfg));
  for (int i = 0; i < 200; ++i)
  {
    float vel = ChassisSpeedKfUpdate(&speed_kf, 1.5f, 0.0f, true);
    assert(isfinite(vel));
  }
  assert(NearF(speed_kf.velocity, 1.5f, 0.1f));
  float airborne = ChassisSpeedKfUpdate(&speed_kf, 0.0f, 1.0f, false);
  assert(isfinite(airborne));
}

static void TestPowerControl(void)
{
  PowerBudgetConfig pc;
  PowerBudgetConfigInit(&pc);
  pc.mode = kPowerModeSupercapAssist;

  PowerBudgetController ctrl;
  assert(PowerBudgetInit(&ctrl, &pc));

  /* Healthy supercap + high buffer => boost > referee_limit */
  float b_boost = PowerBudgetUpdate(&ctrl, 80.0f, 60.0f, true, 90.0f, false, 100U);
  assert(ctrl.supercap_active);
  assert(b_boost > 80.0f);

  /* Supercap fault forces fallback from boosted budget to pure buffer_budget */
  float b_fault = PowerBudgetUpdate(&ctrl, 80.0f, 60.0f, true, 90.0f, true, 110U);
  assert(ctrl.supercap_fault_latched);
  assert(!ctrl.supercap_active);
  assert(b_fault < b_boost);
  float b_fault_target = PowerBudgetUpdate(&ctrl, 80.0f, 40.0f, false, 0.0f, false, 115U);
  assert(NearF(b_fault_target, 80.0f, 1e-3f));

  /* Low buffer drops budget near min_power */
  float b_low = PowerBudgetUpdate(&ctrl, 80.0f, 5.0f, false, 0.0f, false, 120U);
  assert(b_low < 80.0f);

  /* Optional supercap: RefereeOnly & UpdateEx(NULL) never activate supercap */
  float b_ref_only = PowerBudgetUpdateRefereeOnly(&ctrl, 80.0f, 60.0f);
  assert(!ctrl.supercap_active);
  float b_ex_null = PowerBudgetUpdateEx(&ctrl, 80.0f, 60.0f, NULL);
  assert(!ctrl.supercap_active);
  assert(NearF(b_ref_only, b_ex_null, 1e-5f));

  /* Heterogeneous multi-level priority allocation across supply & command domains */
  PowerMotorModel dm_model = {
      .copper_loss = 0.5f,
      .torque_constant = 1.0f,
      .iron_loss = 0.01f,
      .idle_loss = 1.0f,
  };
  PowerMotorModel wheel_model = {
      .copper_loss = 0.2f,
      .torque_constant = 0.3f,
      .iron_loss = 0.002f,
      .idle_loss = 1.0f,
  };
  PowerChannelInput channels[7] = {
      {dm_model, 3.0f, 2.0f, 1.0f, kPowerSupplyChassis24V, kPowerCommandTorque, 0U}, /* Yaw */
      {dm_model, 2.0f, 1.0f, 1.0f, kPowerSupplyChassis24V, kPowerCommandTorque, 0U}, /* Dial */
      {wheel_model, 10.0f, 10.0f, 1.0f, kPowerSupplyChassis24V, kPowerCommandCurrent, 1U},
      {wheel_model, 10.0f, 10.0f, 1.0f, kPowerSupplyChassis24V, kPowerCommandCurrent, 1U},
      {wheel_model, 10.0f, 10.0f, 1.0f, kPowerSupplyChassis24V, kPowerCommandCurrent, 1U},
      {wheel_model, 10.0f, 10.0f, 1.0f, kPowerSupplyChassis24V, kPowerCommandCurrent, 1U},
      {dm_model, 4.0f, 0.5f, 1.0f, kPowerSupplyGimbal24V, kPowerCommandTorque, 0U}, /* Pitch */
  };
  PowerMultiAllocResult multi_res;
  assert(PowerAllocateByDomain(channels, 7U, kPowerSupplyChassis24V, 80.0f,
                               NULL, NULL, &multi_res));
  /* Priority 0 Yaw & Dial on Chassis24V fit inside 80 W untouched */
  assert(NearF(multi_res.allocated_commands[0], 3.0f, 1e-4f));
  assert(NearF(multi_res.allocated_commands[1], 2.0f, 1e-4f));
  /* Priority 1 wheels are scaled down so total Chassis24V power stays <= 80 W */
  assert(multi_res.allocated_commands[2] < 10.0f);
  assert(multi_res.domain_total_power <= 80.0f + 1e-2f);
  /* Gimbal24V Pitch passes through untouched */
  assert(NearF(multi_res.allocated_commands[6], 4.0f, 1e-5f));

  /* PowerAllocate: proportional & KKT weighted */
  PowerMotorModel models[4];
  for (int i = 0; i < 4; ++i)
  {
    models[i].copper_loss = 0.2f;
    models[i].torque_constant = 0.3f;
    models[i].iron_loss = 0.002f;
    models[i].idle_loss = 1.0f;
  }
  float desired[4] = {12.0f, 12.0f, 12.0f, 12.0f};
  float omegas[4] = {10.0f, 10.0f, 10.0f, 10.0f};
  float weights[4] = {1.0f, 1.0f, 4.0f, 4.0f};
  float alloc[4] = {0};

  float budget = 60.0f;
  float p_prop = PowerAllocate(models, desired, omegas, NULL, 4U, budget,
                               kPowerAllocProportional, alloc);
  assert(p_prop <= budget + 1e-2f);
  assert(PowerEstimateTotal(models, alloc, omegas, 4U) <= budget + 1e-2f);

  float p_kkt = PowerAllocate(models, desired, omegas, weights, 4U, budget,
                              kPowerAllocKktWeighted, alloc);
  assert(p_kkt <= budget + 1e-2f);
  assert(PowerEstimateTotal(models, alloc, omegas, 4U) <= budget + 1e-2f);
  /* Higher-weighted channels receive >= current of lower-weighted channels */
  assert(fabsf(alloc[2]) >= fabsf(alloc[0]) - 1e-3f);

  /* Sufficient budget keeps desired currents untouched */
  PowerAllocate(models, desired, omegas, NULL, 4U, 1000.0f,
                kPowerAllocProportional, alloc);
  for (int i = 0; i < 4; ++i)
  {
    assert(NearF(alloc[i], desired[i], 1e-4f));
  }

  /* Mixed driving + braking quadrants strictly preserve force direction ratio */
  float desired_mix[4] = {15.0f, 10.0f, -8.0f, -4.0f};
  float omegas_mix[4] = {12.0f, 12.0f, 12.0f, 12.0f};
  float budget_mix = 45.0f;
  float p_mix = PowerAllocate(models, desired_mix, omegas_mix, NULL, 4U,
                              budget_mix, kPowerAllocProportional, alloc);
  assert(p_mix <= budget_mix + 1e-2f);
  assert(PowerEstimateTotal(models, alloc, omegas_mix, 4U) <= budget_mix + 1e-2f);
  float ratio0 = alloc[0] / desired_mix[0];
  assert(ratio0 > 0.0f && ratio0 < 1.0f);
  for (int i = 1; i < 4; ++i)
  {
    assert(NearF(alloc[i] / desired_mix[i], ratio0, 1e-4f));
  }
}

static void TestSysidAndPrediction(void)
{
  /* Simulate synthetic plant: J_eff * d(omega)/dt = i - b_eff * omega - fc * sign(omega) */
  const float j_true = 0.02f;
  const float b_true = 0.05f;
  const float fc_true = 0.20f;
  const float dt = 0.002f;

  SysidConfig cfg = {
      .sampling_time = dt,
      .window_time = 0.01f, /* 5 samples per window; 40 windows = 0.40s per block */
      .current_scale = 5.0f,
      .omega_scale = 20.0f,
      .memory_time = 0.0f, /* no forgetting for clean global fit */
      .method = kSysidExponential,
      .minimum_speed = 0.5f,
      .current_delay_samples = 0U,
  };
  SysidObject sysid;
  assert(SysidInit(&sysid, &cfg));

  SysidModel model_pred_init = {
      .inertia = j_true,
      .viscous = b_true,
      .friction = fc_true,
      .bias = 0.0f,
  };
  SysidPrediction pred;
  assert(SysidPredictionInit(&pred, &cfg, &model_pred_init));

  float omega = 0.0f;
  /* 1500 steps = 3.0s => each 0.40s validation block spans both positive & negative velocities */
  for (int k = 0; k < 1500; ++k)
  {
    float t = (float)k * dt;
    float cmd_i = 2.0f * sinf(2.0f * (float)M_PI * 2.5f * t) +
                  1.2f * sinf(2.0f * (float)M_PI * 6.0f * t);
    /* Sub-stepped plant integration for accurate continuous-time ground truth */
    const int substeps = 10;
    float sub_dt = dt / (float)substeps;
    for (int s = 0; s < substeps; ++s)
    {
      float dir = fminf(fmaxf(omega / (0.01f * cfg.omega_scale), -1.0f), 1.0f);
      float domega = (cmd_i - b_true * omega - fc_true * dir) / j_true;
      omega += domega * sub_dt;
    }

    (void)SysidUpdate(&sysid, cmd_i, omega);
    (void)SysidPredictionUpdate(&pred, cmd_i, omega);
  }

  SysidModel identified = {0};
  assert(SysidGetModel(&sysid, &identified));
  assert(identified.status == kSysidModelReady);
  assert(NearF(identified.inertia, j_true, 0.005f));
  assert(NearF(identified.viscous, b_true, 0.015f));
  assert(NearF(identified.friction, fc_true, 0.05f));
  assert(identified.fitness > 0.9f);

  SysidModel pred_res = {0};
  assert(SysidPredictionGetResult(&pred, &pred_res));
  assert(pred_res.velocity_fitness > 0.9f);
  assert(pred_res.velocity_rmse < 0.2f);

  /* Gravity basis identification: kSysidGravityCosSin with non-zero zero_angle */
  const float kg_true = 1.2f;
  const float theta0_true = 0.35f;
  SysidConfig gcfg = cfg;
  gcfg.gravity_mode = kSysidGravityCosSin;
  SysidObject gsysid;
  assert(SysidInit(&gsysid, &gcfg));
  float theta = -0.3f;
  omega = 0.0f;
  for (int k = 0; k < 2500; ++k)
  {
    float t = (float)k * dt;
    float grav = kg_true * cosf(theta + theta0_true);
    float cmd_i = grav + 1.8f * sinf(2.0f * (float)M_PI * 2.0f * t) +
                  1.0f * sinf(2.0f * (float)M_PI * 5.0f * t);
    const int substeps = 10;
    float sub_dt = dt / (float)substeps;
    for (int s = 0; s < substeps; ++s)
    {
      float dir = fminf(fmaxf(omega / (0.01f * gcfg.omega_scale), -1.0f), 1.0f);
      float g_cur = kg_true * cosf(theta + theta0_true);
      float domega = (cmd_i - g_cur - b_true * omega - fc_true * dir) / j_true;
      omega += domega * sub_dt;
      theta += omega * sub_dt;
    }
    (void)SysidUpdateWithAngle(&gsysid, cmd_i, omega, theta);
  }
  SysidModel gmodel = {0};
  assert(SysidGetModel(&gsysid, &gmodel));
  assert(gmodel.status == kSysidModelReady);
  assert(NearF(gmodel.inertia, j_true, 0.005f));
  assert(NearF(gmodel.gravity_amplitude, kg_true, 0.15f));
  assert(NearF(gmodel.gravity_zero_angle, theta0_true, 0.15f));

  SysidPrediction gpred;
  assert(SysidPredictionInit(&gpred, &gcfg, &gmodel));
  theta = -0.2f;
  omega = 0.0f;
  for (int k = 0; k < 1500; ++k)
  {
    float t = (float)k * dt;
    float grav = kg_true * cosf(theta + theta0_true);
    float cmd_i = grav + 1.8f * sinf(2.0f * (float)M_PI * 2.2f * t);
    const int substeps = 10;
    float sub_dt = dt / (float)substeps;
    for (int s = 0; s < substeps; ++s)
    {
      float dir = fminf(fmaxf(omega / (0.01f * gcfg.omega_scale), -1.0f), 1.0f);
      float g_cur = kg_true * cosf(theta + theta0_true);
      float domega = (cmd_i - g_cur - b_true * omega - fc_true * dir) / j_true;
      omega += domega * sub_dt;
      theta += omega * sub_dt;
    }
    (void)SysidPredictionUpdateWithAngle(&gpred, cmd_i, omega, theta);
  }
  SysidModel gpred_res = {0};
  assert(SysidPredictionGetResult(&gpred, &gpred_res));
  assert(gpred_res.velocity_fitness > 0.9f);
}

static void TestMatrix(void)
{
  float a_d[4] = {1.0f, 2.0f, 3.0f, 4.0f};
  float b_d[4] = {5.0f, 6.0f, 7.0f, 8.0f};
  float c_d[4] = {0};
  AlgMatrix a, b, c;
  AlgMatrixInit(&a, 2U, 2U, a_d);
  AlgMatrixInit(&b, 2U, 2U, b_d);
  AlgMatrixInit(&c, 2U, 2U, c_d);

  assert(AlgMatrixAdd(&a, &b, &c) == kAlgMatrixOk);
  assert(NearF(c_d[0], 6.0f, 1e-6f) && NearF(c_d[3], 12.0f, 1e-6f));
  assert(AlgMatrixSub(&c, &a, &c) == kAlgMatrixOk);
  assert(NearF(c_d[0], 5.0f, 1e-6f) && NearF(c_d[3], 8.0f, 1e-6f));

  assert(AlgMatrixMult(&a, &b, &a) == kAlgMatrixArgError);
  assert(AlgMatrixTrans(&a, &a) == kAlgMatrixArgError);
  assert(AlgMatrixInverse(&a, &a) == kAlgMatrixArgError);

  assert(AlgMatrixMult(&a, &b, &c) == kAlgMatrixOk);
  assert(NearF(c_d[0], 19.0f, 1e-5f) && NearF(c_d[1], 22.0f, 1e-5f) &&
         NearF(c_d[2], 43.0f, 1e-5f) && NearF(c_d[3], 50.0f, 1e-5f));

  assert(AlgMatrixTrans(&a, &c) == kAlgMatrixOk);
  assert(NearF(c_d[1], 3.0f, 1e-6f) && NearF(c_d[2], 2.0f, 1e-6f));

  /* 1x1, 2x2, 3x3, 4x4 inverse identity checks (M * M^-1 == I) */
  float m1_d[1] = {4.0f}, inv1_d[1] = {0};
  AlgMatrix m1, inv1;
  AlgMatrixInit(&m1, 1U, 1U, m1_d);
  AlgMatrixInit(&inv1, 1U, 1U, inv1_d);
  assert(AlgMatrixInverse(&m1, &inv1) == kAlgMatrixOk);
  assert(NearF(inv1_d[0], 0.25f, 1e-6f));

  assert(AlgMatrixInverse(&a, &c) == kAlgMatrixOk);
  float prod2_d[4] = {0};
  AlgMatrix prod2;
  AlgMatrixInit(&prod2, 2U, 2U, prod2_d);
  assert(AlgMatrixMult(&a, &c, &prod2) == kAlgMatrixOk);
  assert(NearF(prod2_d[0], 1.0f, 1e-5f) && NearF(prod2_d[1], 0.0f, 1e-5f) &&
         NearF(prod2_d[2], 0.0f, 1e-5f) && NearF(prod2_d[3], 1.0f, 1e-5f));

  float m3_d[9] = {2.0f, 1.0f, 0.0f, 1.0f, 3.0f, 1.0f, 0.0f, 1.0f, 4.0f};
  float inv3_d[9] = {0}, prod3_d[9] = {0};
  AlgMatrix m3, inv3, prod3;
  AlgMatrixInit(&m3, 3U, 3U, m3_d);
  AlgMatrixInit(&inv3, 3U, 3U, inv3_d);
  AlgMatrixInit(&prod3, 3U, 3U, prod3_d);
  assert(AlgMatrixInverse(&m3, &inv3) == kAlgMatrixOk);
  assert(AlgMatrixMult(&m3, &inv3, &prod3) == kAlgMatrixOk);
  for (uint16_t r = 0U; r < 3U; ++r)
  {
    for (uint16_t col = 0U; col < 3U; ++col)
    {
      assert(NearF(prod3_d[r * 3U + col], (r == col) ? 1.0f : 0.0f, 1e-5f));
    }
  }

  float m4_d[16] = {
      4.0f, 1.0f, 0.0f, 0.0f, 1.0f, 3.0f, 1.0f, 0.0f,
      0.0f, 1.0f, 2.0f, 1.0f, 0.0f, 0.0f, 1.0f, 5.0f,
  };
  float inv4_d[16] = {0}, prod4_d[16] = {0};
  AlgMatrix m4, inv4, prod4;
  AlgMatrixInit(&m4, 4U, 4U, m4_d);
  AlgMatrixInit(&inv4, 4U, 4U, inv4_d);
  AlgMatrixInit(&prod4, 4U, 4U, prod4_d);
  assert(AlgMatrixInverse(&m4, &inv4) == kAlgMatrixOk);
  assert(AlgMatrixMult(&m4, &inv4, &prod4) == kAlgMatrixOk);
  for (uint16_t r = 0U; r < 4U; ++r)
  {
    for (uint16_t col = 0U; col < 4U; ++col)
    {
      assert(NearF(prod4_d[r * 4U + col], (r == col) ? 1.0f : 0.0f, 1e-5f));
    }
  }

  /* Singular & non-finite guards */
  float sing_d[9] = {1.0f, 2.0f, 3.0f, 2.0f, 4.0f, 6.0f, 0.0f, 1.0f, 1.0f};
  AlgMatrix sing;
  AlgMatrixInit(&sing, 3U, 3U, sing_d);
  assert(AlgMatrixInverse(&sing, &inv3) == kAlgMatrixSingular);

  m3_d[4] = NAN;
  assert(AlgMatrixInverse(&m3, &inv3) == kAlgMatrixArgError);

  /* Rectangular multiplication covering cols=1,2,3,5,6 (1x4 + 1x2 + 1x1 paths) and A*A */
  float rect_a_d[12]; /* 3x4 */
  float rect_b_d[24]; /* 4x6 */
  float rect_c_d[18]; /* 3x6 */
  for (uint32_t i = 0U; i < 12U; ++i)
  {
    rect_a_d[i] = (float)(i + 1U) * 0.5f;
  }
  for (uint32_t i = 0U; i < 24U; ++i)
  {
    rect_b_d[i] = (float)(i + 1U) - 8.0f;
  }
  const uint16_t test_cols[] = {1U, 2U, 3U, 5U, 6U};
  for (uint32_t tc = 0U; tc < 5U; ++tc)
  {
    uint16_t cols = test_cols[tc];
    AlgMatrix ra, rb, rc;
    AlgMatrixInit(&ra, 3U, 4U, rect_a_d);
    AlgMatrixInit(&rb, 4U, cols, rect_b_d);
    AlgMatrixInit(&rc, 3U, cols, rect_c_d);
    assert(AlgMatrixMult(&ra, &rb, &rc) == kAlgMatrixOk);
    for (uint16_t r = 0U; r < 3U; ++r)
    {
      for (uint16_t col = 0U; col < cols; ++col)
      {
        float ref = 0.0f;
        for (uint16_t k = 0U; k < 4U; ++k)
        {
          ref += rect_a_d[r * 4U + k] * rect_b_d[k * cols + col];
        }
        assert(NearF(rect_c_d[r * cols + col], ref, 1e-5f));
      }
    }
  }

  /* Self multiplication A * A (a->data == b->data) */
  float sq_d[25];
  float sq_out_d[25] = {0};
  for (uint32_t i = 0U; i < 25U; ++i)
  {
    sq_d[i] = (float)(i % 7U) - 2.0f;
  }
  AlgMatrix sq, sq_out;
  AlgMatrixInit(&sq, 5U, 5U, sq_d);
  AlgMatrixInit(&sq_out, 5U, 5U, sq_out_d);
  assert(AlgMatrixMult(&sq, &sq, &sq_out) == kAlgMatrixOk);
  for (uint16_t r = 0U; r < 5U; ++r)
  {
    for (uint16_t col = 0U; col < 5U; ++col)
    {
      float ref = 0.0f;
      for (uint16_t k = 0U; k < 5U; ++k)
      {
        ref += sq_d[r * 5U + k] * sq_d[k * 5U + col];
      }
      assert(NearF(sq_out_d[r * 5U + col], ref, 1e-5f));
    }
  }
}

static float CustomSpringAdd(float angle_rad, void *ctx)
{
  float scale = *(const float *)ctx;
  return scale * sinf(angle_rad);
}

static void TestGravityCompAndCrcModbus(void)
{
  GravityCompConfig cfg;
  GravityCompConfigInit(&cfg);
  cfg.kg_gravity = 2.0f;
  cfg.com_phase_rad = 0.3f;

  /* 2D vs 3D equivalence with CoM phase offset */
  float theta = -0.25f;
  GravityCompOutput o2 = GravityCompCalculate(&cfg, theta);
  assert(NearF(o2.gravity_torque, 2.0f * cosf(theta + 0.3f), 1e-5f));
  GravityCompOutput o3 =
      GravityCompCalculate3D(&cfg, theta, sinf(theta), cosf(theta));
  assert(NearF(o3.gravity_torque, o2.gravity_torque, 1e-5f));

  /* Linear torsion spring */
  cfg.spring_mode = kSpringCompLinearTorsion;
  cfg.spring_eq_angle_rad = 0.1f;
  cfg.spring_tau0 = 0.2f;
  cfg.spring_k1 = 1.5f;
  GravityCompOutput olin = GravityCompCalculate(&cfg, 0.5f);
  assert(NearF(olin.spring_torque, 0.2f + 1.5f * 0.4f, 1e-5f));

  /* Polynomial spring */
  cfg.spring_mode = kSpringCompPolynomial;
  cfg.spring_k2 = -0.5f;
  cfg.spring_k3 = 0.25f;
  GravityCompOutput opoly = GravityCompCalculate(&cfg, 0.5f);
  float d = 0.4f;
  assert(NearF(opoly.spring_torque, 0.2f + 1.5f * d - 0.5f * d * d + 0.25f * d * d * d, 1e-5f));

  /* Linkage spring with tension_only clamp */
  GravityCompConfig lcfg;
  GravityCompConfigInit(&lcfg);
  lcfg.enable_gravity = false;
  lcfg.spring_mode = kSpringCompLinkage;
  lcfg.linkage_r1 = 0.10f;
  lcfg.linkage_r2 = 0.12f;
  lcfg.linkage_angle_offset = 0.8f;
  lcfg.linkage_rest_length = 0.08f;
  lcfg.linkage_stiffness = 500.0f;
  lcfg.linkage_preload = 0.0f;
  lcfg.linkage_torque_sign = 1.0f;
  lcfg.linkage_tension_only = true;
  GravityCompOutput olink = GravityCompCalculate(&lcfg, 0.2f);
  assert(olink.spring_torque > 0.0f && isfinite(olink.spring_torque));

  /* Lookup table interpolation & endpoint clamping */
  const float lut_x[3] = {-1.0f, 0.0f, 1.0f};
  const float lut_y[3] = {-2.0f, 0.5f, 3.0f};
  GravityCompConfig tcfg;
  GravityCompConfigInit(&tcfg);
  tcfg.enable_gravity = false;
  tcfg.spring_mode = kSpringCompLookupTable;
  tcfg.lut_angles = lut_x;
  tcfg.lut_torques = lut_y;
  tcfg.lut_count = 3U;
  assert(NearF(GravityCompCalculate(&tcfg, -2.0f).spring_torque, -2.0f, 1e-5f));
  assert(NearF(GravityCompCalculate(&tcfg, 0.5f).spring_torque, 1.75f, 1e-5f));
  assert(NearF(GravityCompCalculate(&tcfg, 2.0f).spring_torque, 3.0f, 1e-5f));

  /* Custom spring callback + symmetric output clamp */
  float scale = 0.5f;
  tcfg.custom_spring_fn = CustomSpringAdd;
  tcfg.custom_spring_ctx = &scale;
  tcfg.output_limit = 1.0f;
  GravityCompOutput ocl = GravityCompCalculate(&tcfg, 1.0f);
  assert(NearF(ocl.total_torque, 1.0f, 1e-5f));

  /* Standard CRC16-Modbus vector: "123456789" -> 0x4B37 */
  const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  assert(GetCrc16Modbus(vec, 9U) == 0x4B37U);
  uint8_t frame[11];
  memcpy(frame, vec, 9U);
  frame[9] = 0x37U;
  frame[10] = 0x4BU;
  assert(CheckCrc16Modbus(frame, 11U));
  frame[3] ^= 0x01U;
  assert(!CheckCrc16Modbus(frame, 11U));
}

int main(void)
{
  TestPidAndTd();
  TestFilters();
  TestDobAndFeedforward();
  TestMatrix();
  TestAttitudeKfAndEkf();
  TestChassisKineticsAndMotion();
  TestPowerControl();
  TestSysidAndPrediction();
  TestGravityCompAndCrcModbus();
  return 0;
}
