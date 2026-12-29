# 算法说明

通用算法位于 `caliper/inc/algorithm/` 和 `caliper/src/algorithm/`，编译为严格纯 C11 静态库 `caliper_alg`（零 HAL/BSP/Device/App/FreeRTOS 头文件可见性、零全局可变状态、全 SI 单位制）。

## 控制与滤波模块

| 模块 | 用途 | 核心接口 |
| --- | --- | --- |
| `alg_pid` | 并联 PID（直接积分 `i_out` 免 1 kHz 除法、微分先行、D 项一阶低通、环绕角模式、无扰调参、`is_saturated`） | `PidConfigInit/Init/Reset/Calculate/SetGains/SetLimits/TrackOutput` |
| `alg_ladrc` | 1 阶 / 2 阶 ZOH 离散线性自抗扰控制（纯 SI `dt`、双语义前馈、环绕角模式、2 阶速度辅助降阶 ESO） | `LadrcConfigInit/Init/Reset/SetBandwidths/SetB0/SetDt/Calculate/CalculateFull/CalculateWithVelocity/TrackTotalOutput` |
| `alg_dob` | 一阶 Q 滤波扰动观测器，输出补偿电流 | `DobInit/Reset/Update` |
| `alg_feedforward` | 云台双级前馈（速度/惯量加速度/粘滞/平滑库仑/重力），支持与 `alg_sysid` 联动及联合限幅缩放 | `GimbalFeedforwardConfigInit/Init/Reset/LoadSysidModel/Calculate` |
| `alg_gravity_comp` | 含质心相位偏角 $\phi_{\mathrm{CoM}}$ 的 2D/3D 重力补偿与线性/多项式/连杆/二分查表弹性补偿 | `GravityCompConfigInit/Calculate/Calculate3D` |
| `alg_filter` | 一阶 LPF、标准双线性二阶 Butterworth 低通与陷波（Direct Form II Transposed）、6 比较器 5 点中值滤波、Fhan 非线性跟踪微分器 | `Lpf1st*` / `BiquadInitButterworthLpf` / `BiquadInitNotch` / `MedianFilter*` / `TdNl*` |

### PID 与 LADRC 约定

- `alg_pid` 中 `integral_max` 明确定义为**积分输出幅值上限**（与 `output` 同量纲，在线切换 `ki` 含 0/非零切换均不漂移）；外部限幅或功率分配后调用 `PidTrackOutput(pid, actual - raw)` 反算回退，避免积分饱和；`pid.is_saturated` 反映内部限幅状态。
- `alg_ladrc` 采用 ZOH 离散化（$\alpha = 1 - e^{-\omega_0 h}$、$\delta = 1 - e^{-\omega_c h}$）：
  - **1 阶（速度环）**：$l_1 = \alpha(2-\alpha)$、$l_2 = \alpha^2/h$、$k_p = \delta/h$；
  - **2 阶（位置环）**：$l_1 = \alpha(3-3\alpha+\alpha^2)$、$l_2 = 3\alpha^2(2-\alpha)/(2h)$、$l_3 = \alpha^3/h^2$、$k_p = \delta^2/h^2$、$k_d = \delta(4-\delta)/(2h)$；
  - **2 阶速度辅助降阶 ESO（`LadrcCalculateWithVelocity()`）**：适用于云台陀螺仪或达妙角速度直测场景，仅对 $[z_2=\hat{v}, z_3=\hat{f}]$ 运行 2 态 ZOH ESO（$l_{v1}=\alpha(2-\alpha)$、$l_{v2}=\alpha^2/h$）并以实测速度直接施加阻尼，消除 3 态观测器对位置二次微分带来的相位滞后与高频放噪。
- `LadrcCalculateFull()` 与 `LadrcCalculateWithVelocity()` 均显式区分参考加速度前馈 `ref_accel_ff`（入 $u_0$ 并保留在 LESO 的 `u_prev` 中）与扰动抵消前馈 `dist_ff`（输出级叠加并从 `u_prev` 扣除），外部限幅后调用 `LadrcTrackTotalOutput()`。

### DOB 模型

$$
\hat{d}(s) = Q(s)\bigl[K_t i(s) - J s \omega(s)\bigr], \qquad J = J_{\mathrm{motor}} + \frac{J_{\mathrm{load}}}{n^2}
$$

## 状态估计、姿态与基础设施

| 模块 | 用途 | 核心接口 |
| --- | --- | --- |
| `alg_ringbuf` | O(1) 2 的幂次无锁单写单读（SPSC）字节环形缓冲区 | `AlgRingBufInit/Reset/Write/Read/Peek/PeekByte/Skip` |
| `alg_crc` | 裁判系统 CRC8/CRC16 与 16 项半字节查表 CRC16-Modbus | `GetCrc*/CheckCrc*/AppendCrc*` |
| `alg_conversion` | 单位换算、编码器解算与标量内联函数（`MathClamp`/`MathWrapPi`/`MathWrap2Pi`/`MathAngleDiff`） | `RpmToRadS` / `RadianToDegree` / `EncoderBitsToRadian` |
| `alg_matrix` | 纯 C11 矩阵运算、尺度无关奇异判定、3×3 对称正定 Cholesky 求逆与 4–8 阶列主元 Gauss-Jordan | `AlgMatrix*` / `AlgMatrixCholeskyInverse3x3` |
| `alg_attitude` | 四元数、ZYX 欧拉角、旋转矩阵、$\mathrm{SO}(3)$ 指数映射与严格欧拉角速度投影 | `Quaternion*` / `EulerToQuaternion` / `So3Exp` / `BodyGyroToEulerRate` |
| `alg_lever_arm` | IMU 刚体杆臂效应（切向/向心加速度）补偿至质心 | `LeverArmCompensatorInit/Reset/SetArm/Update` |
| `alg_imu_eskf` | 无奇点 6 态四元数误差状态卡尔曼滤波器（由增量四元数直算 $F_{aa}=R(\Delta q)^T$、预计算 $KH$ 对称 Joseph 更新、动态 `dt` 缩放 $Q$、3×3 Cholesky 逆、静止 ZUPT） | `ImuEskfInit/Reset/SetState/Update/UpdateZupt/GetState` |
| `alg_imu_ahrs` | 纯 C11 姿态解算管线（安装矩阵、非阻塞静止标定、杆臂补偿、ESKF 与保守 ZUPT，与硬件驱动完全解耦） | `ImuAhrsConfigInit/Init/Reset/StartCalibration/Update/GetOutput` |
| `alg_kf` | 通用线性卡尔曼滤波器（Joseph 协方差、NaN 观测拦截、支持 `z == NULL` 纯预测推进） | `KfWorkspaceSize/Init/Reset/Deinit/Predict/Update/Step` |

## 底盘运动学、轨迹与功率控制

| 模块 | 用途 | 核心接口 |
| --- | --- | --- |
| `alg_trajectory` | 标量斜坡限速器与五次多项式连续轨迹规划器（含目标死区防抖重规划） | `MotionRampReset/Update` / `MotionTrajectoryReset/Update` |
| `alg_kinetics` | 全向/麦轮/舵轮正逆运动学（闭式对角加权最小二乘正运动学）、轮速等比退饱和、四轮时间同步与预转向减速舵轮协调器及三次余弦速度修正 | `ChassisInit/SetParams/SetVelocity/UpdateState/Desaturate/EstimateVelocity` / `SteerSetpoint*` / `SteerSpeedCorrect` |
| `alg_chassis_kf` | 闭式 3 态 1D 与 6 态联合科里奥利耦合 2D 轮速/惯导融合滤波器（正交 Givens 旋转 $R(-\omega_z \Delta t)$ 隔离固联零偏 + 顺序标量更新 + 梯形世界系里程计） | `ChassisSpeedKfConfigInit` / `ChassisSpeedKf1D*` / `ChassisSpeedKf2D*` |
| `alg_power` | 裁判缓冲能量预算（超电可选）、Active-Set KKT/凸混象限比例分配、多供电域被动损耗预留多级分配与归一化在线 RLS 辨识 | `PowerBudget*` / `PowerEstimate*` / `PowerAllocate` / `PowerAllocateByDomain` / `PowerSysid*` |

- 三次余弦舵轮速度修正：

$$
\delta = \operatorname{wrap}(\theta_{\mathrm{target}} - \theta_{\mathrm{actual}}), \quad \phi = \min(a \lvert \delta \rvert, \pi/2), \quad v = v_{\mathrm{target}} \max(\cos\phi, 0)^3
$$

- `PowerAllocateByDomain()` 在分配高优先级通道前，先为同供电域内更低优先级电机的不可削减损耗（铁损 $k_{\mathrm{iron}}\omega^2$ + 静耗 $P_0$）预留预算，避免高优先级透支导致总功率越过裁判红线。

## 在线系统辨识（`alg_sysid`）

`alg_sysid` 基于窗口积分机械模型估计等效惯量、粘滞阻尼、库仑摩擦与负载/重力项，支持指数遗忘 RLS（`kSysidExponential`）与信息子空间遗忘 SIFt-RLS（`kSysidSubspace`）：

$$
\int i\,\mathrm{d}t = M\Delta\omega + B\int\omega\,\mathrm{d}t + F\int\operatorname{sign}(\omega)\,\mathrm{d}t + \int g(\theta)\,\mathrm{d}t
$$

支持 `kSysidGravityNone`（4 参数）、`kSysidGravityCos`（4 参数 $\cos\theta$）与 `kSysidGravityCosSin`（5 参数 $\cos\theta/\sin\theta$）。热路径中 `SysidSubspaceUpdate` 与 `SysidValidate` 均以 `noinline` 隔离大栈帧，将 1 kHz 常规更新栈深压至约 144 B。
