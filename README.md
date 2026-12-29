# Caliper

面向 RoboMaster 机器人底层控制的 **零 CubeMX 依赖** STM32H723VG（DM-MC02 v1.0）原生 FreeRTOS 嵌入式控制框架，与自瞄上位机框架 [`vernier`](https://github.com/Zerius486/vernier) 双端协同。

---

## 核心特性

- **零 `.ioc` / CubeMX 依赖**：由 [`stm32cube_cli`](https://github.com/Zerius486/stm32cube_cli) 读取 [stm32.toml](stm32.toml) 与 [stm32.lock](stm32.lock) 在 `generated/` 生成时钟树、外设/DMA/MPU 初始化、分级 NVIC 优先级与链接脚本；移除 `Drivers/` 与 `USER CODE` 冗余代码。
- **DM-MC02 v1.0 硬件安全与零拷贝内存拓扑**：
  - `DTCM`（`128 KB`，0 等待周期）：承载全部 5 个静态 FreeRTOS 任务栈、TCB 与高频状态；
  - `RAM_D2`（`32 KB`，MPU Non-Cacheable）：仅存放 32 B Cache Line 对齐的纯 DMA 收发缓冲（`.dma_buffer`），控制元数据留在 `.bss`；
  - `BKPSRAM`（`4 KB`，`.bkpsram_log`，热复位不丢）：在 `HardFault` / `MemManage` / `BusFault` / `UsageFault` / 栈溢出 / `configASSERT` 时自动切断 24 V BMI088 加热 MOS（`PB01`/`TIM3_CH4`）并记录故障黑匣子；
  - `0x00000000` 32 B 空指针保护区 + 外部 FMC/OCTOSPI `NO_ACCESS + XN` 屏蔽。
- **严格解耦的四层静态库架构**：
  - `caliper_alg`（纯 C11，零 HAL/BSP/RTOS 可见性）：`alg_ringbuf`、`alg_crc`（含 16 项 Modbus 半字节查表）、`alg_attitude`（四元数/欧拉角/SO(3)/欧拉角速度）、`alg_filter`（一阶 LPF / 真 Butterworth Biquad / 陷波 / 6 比较器 5 点中值 / Fhan TD）、`alg_matrix`（含 3×3 Cholesky 逆）、`alg_imu_eskf` + `alg_imu_ahrs`（非阻塞在线标定 + 杆臂 + 动态 `dt` 缩放 + 保守 ZUPT）、`alg_pid`（直接 `i_out` 积分 + 环绕角 + D-LPF + 无扰调参 + `is_saturated`）、`alg_ladrc`（纯 SI ZOH + 双语义前馈 + 环绕角 + 2 阶速度辅助降阶 ESO）、`alg_dob`、`alg_feedforward`、`alg_gravity_comp`、`alg_trajectory`、`alg_kinetics`（闭式对角正运动学 + 退饱和 + 四轮同步舵轮协调）、`alg_chassis_kf`（闭式 3 态 1D / 6 态联合科里奥利 Givens 2D）、`alg_kf`、`alg_power`（多供电域被动损耗预留 + KKT/凸混象限比例分配 + RLS 辨识）、`alg_sysid`（SIFt-RLS + 重力基函数）；
  - `caliper_bsp`：`bsp_board`、`bsp_critical`（`BASEPRI` 临界区 + 无锁 `BspSeqlock`）、`bsp_time`（DWT 周期计时）、`bsp_iwdg`、`bsp_pwm`（真 100% `ARR+1`）、`bsp_fdcan`（16 槽 RX 分发表 + Bus-Off `TXBCR` 取消与 100 ms 退避）、`bsp_uart`（Circular DMA + IDLE 防重放 + 非阻塞恢复）、`bsp_spi`（CS 感知阻塞/异步 DMA）；
  - `caliper_dev`：纯执行器/传感器驱动（`dev_dm_motor` 支持 J4310/J4340/J6248P/J8009P/J10010L 与全 4 模式、`dev_dji_motor`、`dev_lk_motor`、`dev_bmi088`、`dev_dji_dt7`）、统一 `MotorFeedback` 快照与 44 B 紧缩 `PeripheralGuard`/`PeripheralManager`；
  - `caliper_app` & `caliper_seria`：原生 FreeRTOS 5 任务调度（`Supervisor` / `Gimbal` / `Chassis` / `Shoot` / `Comm` + `EventGroup` 启动同步 + 真锁存急停 + 心跳门控 IWDG）、RoboMaster 2027 V1.0.0 裁判系统（`RMUL`/`RMUC` + 30 Hz TX 队列）、`vernier` 视觉协议（DWT 微秒外推 + 欧拉角速度投影）与轻量 `app_seria_link`。
- **主机 CTest 白盒测试（ASan + UBSan）**：`tests/host/` 在主机端直接编译真实 BSP、Device、Algorithm、App（RMUL/RMUC）与 HAL/FreeRTOS 桩，全量启用 `-fsanitize=address,undefined` 与严苛编译告警。

---

## 目录结构

```text
caliper/
├── stm32.toml                       # DM-MC02 声明式硬件配置（时钟、MPU、分级 NVIC、外设与 DMA）
├── stm32.lock                       # HAL/CMSIS 固件包精确版本锁文件
├── CMakeLists.txt                   # 分层静态库构建（caliper_alg/bsp/dev/seria/app + 3 Bring-up Demo）
├── CMakePresets.json                # Debug / Release Ninja 预设
├── .clang-format                    # Allman + 100 列统一格式化规范（CI 强制校验）
├── board/
│   ├── board_main.c                 # main()、Fault 24V 急断 + BKPSRAM 黑匣子与静态 Idle 内存
│   ├── board_rtos.c                 # 原生 FreeRTOS 5 静态任务（.dtcmram）与启动同步 EventGroup
│   └── FreeRTOSConfig.h             # 原生 FreeRTOS 内核配置（零 cmsis_os2）
├── caliper/
│   ├── inc/                         # 公共头文件（bsp / device / algorithm / app）
│   └── src/                         # 对应实现源码（bsp / device / algorithm / app）
├── demos/
│   ├── bringup_common/              # 单轴 Bring-up 公共底座（最小 DMA/CAN/UART + 静态任务 + IWDG）
│   ├── bringup_zero/                # 零位角与机械行程测算 Demo（纯 0xFD 失能查询）
│   ├── bringup_motor/               # 单电机匀速闭环 / 纯力矩开环诊断 Demo
│   └── bringup_axis/                # 带软限位护栏的单轴串级闭环 Demo
├── third_party/freertos/            # FreeRTOS V10.6.2 内核源码
├── tests/host/                      # CMake + CTest 主机白盒测试（ASan + UBSan）
└── docs/                            # 算法文档、应用接入手册与架构/状态机矢量图
```

---

## 快速构建与校验

### 1. 环境准备

- 工具链：`arm-none-eabi-gcc`、`cmake` (>= 3.22)、`ninja`
- 代码生成 CLI：`stm32cube_cli` (`v1.1.0`)

```bash
uv tool install git+https://github.com/Zerius486/stm32cube_cli.git@v1.1.0
stm32 doctor
```

### 2. 生成 BSP、编译与体积分析

```bash
stm32 check && stm32 gen
stm32 build          # Debug
stm32 build -r       # Release
stm32 size --preset Release --top 10

# 编译 RMUC 裁判变体与三套 Bring-up Demo
cmake --preset Release -B build/Release-RMUC -DREFEREE_MODE=RMUC && cmake --build build/Release-RMUC
cmake --preset Release -B build/BRINGUP_ZERO_DEMO -DCALIPER_APP_MODE=BRINGUP_ZERO_DEMO && cmake --build build/BRINGUP_ZERO_DEMO
cmake --preset Release -B build/BRINGUP_MOTOR_DEMO -DCALIPER_APP_MODE=BRINGUP_MOTOR_DEMO && cmake --build build/BRINGUP_MOTOR_DEMO
cmake --preset Release -B build/BRINGUP_AXIS_DEMO -DCALIPER_APP_MODE=BRINGUP_AXIS_DEMO && cmake --build build/BRINGUP_AXIS_DEMO
```

### 3. 运行主机 CTest（ASan + UBSan）与格式校验

```bash
./tests/host/run_all_tests.sh
find board caliper demos tests/host -type f \( -name '*.c' -o -name '*.h' \) -print0 \
  | xargs -0 uvx --from clang-format clang-format --dry-run --Werror
```

---

## 文档导航

- [系统总体架构图 (`docs/system_architecture.pdf`)](docs/system_architecture.pdf)
- [外设挂载与生命周期状态机图 (`docs/peripheral_state_machine.pdf`)](docs/peripheral_state_machine.pdf)
- [算法原理与数学模型 (`docs/algorithms.md`)](docs/algorithms.md)
- [应用层接入与二次开发手册 (`docs/manual-application.md`)](docs/manual-application.md)

## 开源协议

本项目采用 [MITNC-1.1（MIT + No Capture）](LICENSE) 许可协议（`LicenseRef-MITNC-1.1`）。
