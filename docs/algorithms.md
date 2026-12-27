# 算法说明

通用算法位于 `caliper/inc/algorithm/` 和 `caliper/src/algorithm/`，纯 C11 无外部矩阵库依赖，通过 C 对象与函数组合。下表列出主要模块及用途。

## 控制与反馈处理

| 模块 | 用途 | 接口或配置 |
| --- | --- | --- |
| `alg_pid` | 并联 PID，支持梯形积分、微分先行、参考差分前馈、条件积分、死区、限幅与饱和标志 `is_saturated` | `PidInit/Calculate/Reset`；`PidSetGains` 改参（不漂移 `integral_max`），`PidTrackOutput` 跟踪外部限幅 |
| `alg_gravity_comp` | 含质心相位偏角 $\phi_{\mathrm{CoM}}$ 的 2D/3D 重力补偿与非线性弹簧/扭簧/连杆/查表补偿 | `GravityCompConfigInit/Calculate/Calculate3D` |
| `alg_ladrc` | 1 阶 / 2 阶 ZOH 离散线性自抗扰控制（LESO + LSEF），区分参考加速度前馈与扰动抵消前馈 | `LadrcInit/Calculate/CalculateFull/Reset`；仅配 $(\omega_0,\omega_c,b_0)$，`LadrcSetPeriodMs` 更新离散步长 $h$，`LadrcTrackTotalOutput` 自动扣除扰动前馈 |
| `alg_dob` | 一阶 Q 滤波扰动观测器，输出补偿电流 | `DobInit/Update/Reset`；输入实际电流与转子速度 |
| `alg_td_nl` | 含 Fhan 分段函数的非线性跟踪微分器 | `r` 为跟踪加速度上限，滤波时间 $h\geq\Delta t$ |
| `alg_lpf` | 一阶低通与二历史输出的递推平滑 | `alpha` 或 `alpha_1/alpha_2` |
| `alg_median` | 固定 5 点中值滤波 | 抑制孤立尖峰 |
| `alg_notch` | 二阶陷波 | 中心频率 `f0`、品质因数 `Q`、采样率 `fs` |

PID 的 `output_max` 必须为正；`integral_max` 统一定义为**积分输出幅值上限**（与 `output` 同量纲，不随 `ki` 变化）。当 `PidCalculate()` 发生输出限幅时，`pid.is_saturated` 置为 `true`，`pid.raw_output` 保留死区后、限幅前的值。在线调节 `ki`（含 `0` 与非零互切）时，`PidSetGains()` 保持原有 `integral_max` 不变。外部电流限幅或功率分配后，用 `PidTrackOutput()` 反馈“最终执行量减限幅前总请求”的差值。

`alg_ladrc` 采用**零阶保持（ZOH）当前线性扩张状态观测器（LESO）+ 离散状态反馈（LSEF）**，令 $\alpha = 1 - e^{-\omega_0 h}$、$\delta = 1 - e^{-\omega_c h}$，即使 $\omega_0 h$ 较大时也无前向欧拉发散风险：

- **1 阶（速度环）**：$l_1 = \alpha(2-\alpha)$、$l_2 = \alpha^2 / h$、$k_p = \delta / h$；
- **2 阶（位置环）**：$l_1 = \alpha(3-3\alpha+\alpha^2)$、$l_2 = 3\alpha^2(2-\alpha)/(2h)$、$l_3 = \alpha^3/h^2$、$k_p = \delta^2/h^2$、$k_d = \delta(4-\delta)/(2h)$。

DJI 电机（`GM6020` / `M2006` / `M3508`）可通过 `DjiMotorInitLadrc()` 启用 LADRC（速度环自动选 1 阶，位置环自动选 2 阶），并通过 `AppTaskBindPeriod(task_id, DjiMotorLadrcPeriodCallback, &motor)`（或 `LadrcPeriodCallback`）将离散步长 $h$ 自动绑定到对应任务周期 `period_ms * 0.001f`。需要同时注入参考加速度前馈（$\ddot{r}$ / 1 阶 $\dot{r}$）与扰动抵消前馈（重力/摩擦）时，调用 `DjiMotorSetLadrcFeedforward()` 或 `LadrcCalculateFull()`：参考加速度前馈进入 $u_0$ 并保留在 LESO 的 `u_prev` 中避免被观测器抵消，扰动抵消前馈在输出级叠加并从 `u_prev` 中剔除。外部限幅或功率分配后调用 `DjiMotorTrackOutput()`（内部通过 `LadrcTrackTotalOutput()` 自动扣除扰动前馈）防止 LESO 饱和。

DOB 使用名义惯性模型：

$$
\hat d(s)=Q(s)[K_t i(s)-Js\omega(s)],
\qquad
J=J_{\mathrm{motor}}+\frac{J_{\mathrm{load}}}{n^2}
$$

$n$ 对应 `reduction_ratio`。$J_{\mathrm{motor}}$ 为转子惯量，$J_{\mathrm{load}}$ 为负载侧惯量，合成后的 $J$ 与输入速度均取转子侧。按 $J\dot\omega=K_ti-d$ 定义阻力矩 $d$，将返回的补偿电流加到控制请求中，再做最终限幅。这里采用电调内部电流环快于机械动态的近似。

低通递推为：

$$
y[n]=\alpha x[n]+(1-\alpha)y[n-1]
$$

$$
y[n]=\alpha_1x[n]+\alpha_2y[n-2]+(1-\alpha_1-\alpha_2)y[n-1]
$$

第一式的 $\alpha$ 越小，响应越慢；第二式按系数直接递推，不自动由截止频率生成 Butterworth 系数。

## 状态估计与姿态

| 模块 | 用途 | 使用条件 |
| --- | --- | --- |
| `alg_matrix` | 纯 C11 单精度浮点矩阵运算（加/减/乘/转置，1–3 阶解析逆 + 4–8 阶列主元 Gauss-Jordan） | 零内部状态，外部提供数据缓冲区 |
| `alg_kf` | 通用线性 Kalman 预测与观测更新 | 应用配置 F/B/H/Q/R/P，工作区由调用方提供 |
| `alg_imu_eskf` | 无奇点 6 态四元数误差状态卡尔曼滤波器（ESKF），分块稀疏预测/Joseph 更新 + `ImuEskfUpdateZupt` 零速修正 | 名义四元数 $q$ 与零偏 $b$，误差状态 $\delta x=[\delta\theta,\delta b]$；原生输出 `Quaternion`（BMI088 默认采用） |
| `alg_imu_ekf` | 欧拉角 6 状态 EKF（保留兼容，已分块稀疏化 + `ImuEkfUpdateZupt` 零速修正） | 六状态：roll/pitch/yaw 和陀螺零偏 |
| `alg_quaternion` | 四元数乘法、归一化、欧拉角转换 | 姿态数学 |
| `alg_euler` | 四元数转欧拉角，姿态及角速度数据结构 | 姿态表达 |

`alg_imu_eskf` 与 `alg_imu_ekf` 采用独立的 `ImuEskf*` / `ImuEkf*` 接口以避免混淆。二者均支持通过 `*UpdateZupt()` 在静止窗直接观测陀螺三轴零偏（使水平静止时的 Yaw 零偏 $b_z$ 可观）；`alg_imu_eskf` 无 $\pm 90^\circ$ 万向锁奇点且无三角函数雅可比开销。BMI088 驱动默认组合 `alg_imu_eskf`、安装修正、先加热（可选预热等待）后标定、降频温度读取、重力扣除、保守 ZUPT 与加热 PID。

## 底盘与运动计算

### 运动学

`alg_kinetics` 提供全向轮、X 型麦轮和舵轮运动学。输入车体速度 $(v_x,v_y,\omega)$ 与半轮距，输出四轮线速度；舵轮另输出舵角。公共轮序为左前、左后、右后、右前，$x$ 向前、$y$ 向左、逆时针为正。

接口为 `ChassisInit()`、`ChassisSetParams()`、`ChassisSetVelocity()`、`ChassisUpdateState()`。舵轮可用实际舵角选取较短转向路径，超过 $90^\circ$ 时翻转驱动方向，零速保留舵角。

### 轨迹、协调与功率

`alg_motion` 包含：

| 接口 | 功能 |
| --- | --- |
| `MotionRampUpdate` | 分别限制标量目标的上升、下降速度 |
| `MotionTrajectoryReset/Update` | 五次轨迹，目标变化时保持位置、速度、加速度连续；时长由应用指定 |
| `SteerSetpointReset/Update` | 按轮速加速度、舵向速度生成四舵轮协调目标，含选向滞回与静止预转向 |
| `SteerSpeedCorrect` | 按实际舵角误差修正驱动轮速 |
| `ChassisEstimateVelocity` | 由四轮反馈最小二乘反算车体速度，含奇异性检查与加权陀螺约束，输出残差 |
| `LeverArmCompensatorInit/Reset/SetArm/Update` | IMU 刚体杆臂效应（切向/向心/科里奥利及相对加速度）补偿至质心 |
| `ChassisSpeedKfConfigInit/Init/Reset/Update` | 3 状态 $[v,a,b_a]$ 轮速/惯导融合滤波器，支持打滑/腾空高方差降权 |
| `ChassisSpeedKf2DInit/Reset/Update` | 2D 平面速度估计，显式补偿小陀螺旋转科里奥利耦合 $\pm\omega_z v_{y/x}$ |
| `alg_power` | 裁判缓冲能量预算（超电可选：`PowerBudgetUpdateRefereeOnly` / `PowerBudgetUpdateEx`）、Active-Set KKT/保方向比例功率分配（`PowerAllocate`）、供电域异构多级优先级分配（`PowerAllocateByDomain`，混编电流域与力矩域）与归一化四参数在线 RLS 辨识（`PowerSysid*`） |

五次轨迹不求解额外的速度、加速度或 jerk 约束；协调器限制规划目标，轮胎附着需由实车评价。

三次余弦轮速修正：

$$
\begin{aligned}
\delta&=\operatorname{wrap}(\theta_{\mathrm{target}}-\theta_{\mathrm{actual}}),\\
\phi&=\min(a\lvert\delta\rvert,\pi/2),\\
v&=v_{\mathrm{target}}\max(\cos\phi,0)^3.
\end{aligned}
$$

$a\geq0$ 调节衰减，0 关闭修正，1 使用原角度误差。输出保留驱动方向。修正结果送入驱动速度环，不写回 `SteerSetpoint.wheels`，避免重复衰减。调用示例见[舵轮驱动速度修正](manual-application.md#舵轮驱动速度修正)。

## 在线系统辨识（`alg_sysid`）

`alg_sysid` 基于电流坐标机械模型与窗口积分方程估计等效参数，消除直接差分角速度引入的噪声：

$$
i = M\frac{d\omega}{dt} + B\omega + F\operatorname{sign}(\omega) + L,
\qquad
M = \frac{J}{K_t} = \frac{1}{b_0},
\qquad
B = \frac{b}{K_t}
$$

对采样窗口积分后通过递推 RLS（可选指数遗忘 `kSysidExponential` 或子空间遗忘 `kSysidSubspace` / SIFt-RLS）在线更新参数，并采用原地 Cholesky 求逆降低 Debug 栈占用：

$$
\int i\,dt = M\Delta\omega + B\int\omega\,dt + F\int\operatorname{sign}(\omega)\,dt + L\Delta t
$$

通过 `SysidConfig.gravity_mode` 可选重力基函数模式（默认 `kSysidGravityNone` 保持 4 参数兼容；`kSysidGravityCos` 用 $\cos\theta$ 替代常数偏置避免小行程 Pitch 共线；`kSysidGravityCosSin` 为 5 参数 $[\Delta\omega,\int\omega,\int\operatorname{sign}\omega,\int\cos\theta,\int\sin\theta]$，同时辨识重力幅值与零位偏置角）。

- 接口：`SysidInit()`、`SysidUpdate()` / `SysidUpdateWithAngle()`、`SysidGetModel()`、`SysidPredictionInit/Update/UpdateWithAngle/GetResult()`。
- 辨识得到的 $M, B, F$（及可选重力幅值/零位角）可通过 `GimbalFeedforwardLoadSysidModel()` 直接装入前馈参数（`GimbalFeedforwardCalculate()` 同步输出分项 `accel_ff`、`dist_ff` 与汇总 `output_ff`），也可取 $b_0 = 1/M$ 作为 `alg_ladrc` 的标称控制增益。
- 注意区分电流坐标惯量 $M$（$\mathrm{A\,s^2/rad}$）与 `alg_dob` 使用的转子侧物理惯量 $J$（$\mathrm{kg\,m^2}$）。

## 数值与通信辅助

| 模块 | 功能 |
| --- | --- |
| `alg_conversion` | 转速、角度、弧度、编码器转换及通用标量数学内联工具 |
| `alg_crc` | CRC8、CRC16（裁判协议）与 CRC16-Modbus（`GetCrc16Modbus` / `CheckCrc16Modbus`，对齐 `seria`） |

## 控制链组合

| 机构 | 调用顺序 |
| --- | --- |
| 云台、舵向、拨弹 | 轨迹/TD → 位置外环 → 速度内环 → 可选前馈与 DOB → 限幅发送 |
| 驱动轮、摩擦轮 | 速度 PI/PID → 可选补偿 → 限幅发送 |
| 全向、麦轮底盘 | 车体目标 → 运动学 → 各轮速度环 |
| 舵轮底盘 | 车体目标 → 协调目标 → 实际舵角轮速修正 → 驱动速度环；舵角目标送位置环 |

DJI 驱动已封装速度与位置串级控制、连续角度展开。GM6020 通过 $\theta+\omega\Delta t$ 选择等价目标角度分支。DOB、功率分配和整定由应用接入。

对象和矩阵工作区可静态分配，调用周期由应用保持。板端用时测量使用 `bsp_profile`，接入方法见[应用开发](manual-application.md#4-编译与测量)。

