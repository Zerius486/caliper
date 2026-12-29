# Caliper

面向 RoboMaster 机器人底层控制的 **零 CubeMX 依赖** STM32H723 嵌入式控制框架（与自瞄上位机框架 [`vernier`](https://github.com/Zerius486/vernier) 双端协同）。

---

## 核心特性

- **零 `.ioc` / CubeMX 依赖**：由 [`stm32cube_cli`](https://github.com/Zerius486/stm32cube_cli) 读取 [stm32.toml](stm32.toml) 按需拉取官方 HAL/CMSIS（并通过 [stm32.lock](stm32.lock) 锁定精确版本）并在 `generated/` 生成时钟树、外设/DMA 初始化与链接脚本，仓库彻底移除庞大的 `Drivers/` 与 `USER CODE` 注释。
- **D-Cache + DMA 硬件一致性保护**：在 [stm32.toml](stm32.toml) 中通过 `[mpu.regions.*]` 与 `zero_init = true` 声明式配置 MPU 与 `NOLOAD` 段冷启动清零；`board_core_init()` 在开启 I-Cache / D-Cache 前自动执行 `board_mpu_init()` 与 `board_zero_noload_sections()`，将 `RAM_D2`（`0x30000000`, `32 KB`）设为 Non-Cacheable 并屏蔽外部 FMC/OCTOSPI 推测访问以防 AXI 死锁；6 路串口（含 2 路 RS485 硬件 DE 流控、1 路 SBUS 仅接收）RX 全部采用 `DMA_CIRCULAR` 无 FIFO 环形接收，仅纯原始 DMA 收发数组放入 `.dma_buffer`。
- **分层模块化 C11 架构**：
  - `caliper/inc/bsp` & `caliper/src/bsp`：UART（DMA 环形收发 + 动态波特率）、SPI（BMI088）、FDCAN（1/2/3）、PWM、IWDG、环形流、耗时分析与临界区原语；
  - `caliper/inc/device` & `caliper/src/device`：DJI/DM/LK 电机、BMI088 IMU、DT7 遥控器与统一外设守护状态机 `PeripheralGuard`（断连/失能强制零输出）；
  - `caliper/inc/algorithm` & `caliper/src/algorithm`：纯 C11 矩阵运算、无奇点四元数 ESKF（`alg_imu_eskf`）/ 6 维 IMU EKF（`alg_imu_ekf`）、Joseph 协方差卡尔曼、PID/ZOH LADRC/Fhan TD/DOB/前馈、重力与非线性弹性补偿（`alg_gravity_comp`）、异构供电域功率分配（`alg_power`）、底盘动力学解算、在线系统辨识（`alg_sysid`）与 CRC8/CRC16/CRC16-Modbus（`alg_crc`）；
  - `caliper/inc/app` & `caliper/src/app`：FreeRTOS 多任务调度（`Manager` / `Gimbal` / `Chassis` / `Shoot`）、RoboMaster 裁判系统（`RMUL`/`RMUC` 编译期切换）、对齐 `vernier` 的视觉火控协议与轻量 `seria` 调试链路（`app_seria_link`）。
- **主机 C11 白盒测试**：提供零硬件依赖的主机桩环境（`tests/host/`），覆盖外设守护、电机/IMU/遥控驱动、RMUL/RMUC 协议、控制算法与 LADRC。

---

## 目录结构

```text
caliper/
├── stm32.toml                       # 声明式硬件配置（时钟、TIM6 时基、AXISRAM/RAM_D2、外设与 DMA）
├── stm32.lock                       # HAL/CMSIS 固件包精确版本锁文件
├── CMakeLists.txt                   # 顶层构建（接入 generated/stm32_generated.cmake + FreeRTOS）
├── CMakePresets.json                # Debug / Release Ninja 预设
├── board/
│   ├── board_main.c                 # main() 内核启动（MPU 与 NOLOAD 清零由 stm32.toml 声明生成）
│   ├── board_rtos.c                 # FreeRTOS 线程创建与溢出/分配失败钩子
│   └── FreeRTOSConfig.h             # FreeRTOS 内核与 CMSIS-RTOS v2 配置
├── caliper/
│   ├── inc/                         # 公共头文件（bsp / device / algorithm / app）
│   └── src/                         # 对应实现源码（bsp / device / algorithm / app）
├── demos/                           # 最小化单外设 Bring-up Demo（bringup_zero / bringup_motor / bringup_axis）
├── third_party/                     # 独立管理的 FreeRTOS 第三方源码
├── tests/host/                      # 主机 C11 白盒桩测试（RMUL / RMUC）
└── docs/                            # 算法、应用接入手册与架构图
```

---

## 快速构建与烧录

### 1. 环境准备

- 编译工具链：`arm-none-eabi-gcc`、`cmake` (>= 3.22)、`ninja`
- 代码生成与全流程 CLI：`stm32cube_cli`（>= `v1.1.0`）

```bash
uv tool install git+https://github.com/Zerius486/stm32cube_cli.git@v1.1.0
stm32 doctor
```

### 2. 生成 BSP、编译与体积分析

```bash
# 1. 静态体检并从 stm32.toml / stm32.lock 生成 HAL 配置、外设/DMA 初始化与链接脚本到 generated/
stm32 check
stm32 gen

# 2. 编译 Debug（或加 -r 编译 Release）
stm32 build
stm32 build -r

# 3. 编译 RMUC 裁判系统协议变体与三套最小化 Bring-up Demo（独立输出名）
cmake -B build/Release-RMUC -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release -DREFEREE_MODE=RMUC
cmake --build build/Release-RMUC
cmake -B build/BRINGUP_ZERO_DEMO -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release -DCALIPER_APP_MODE=BRINGUP_ZERO_DEMO
cmake --build build/BRINGUP_ZERO_DEMO

# 4. 查看 FLASH / AXISRAM / RAM_D2 / DTCM 占用与大符号
stm32 size --top 15
```

### 3. 烧录与串口调试

```bash
stm32 run            # 按需增量生成 -> 编译 -> 烧录 -> 串口监视器（可加 --rtt 切换 RTT）
stm32 flash -B -m    # 编译并烧录后自动开启 921600 串口监视器
```

### 4. 运行主机 C11 白盒测试

```bash
# 运行全部主机白盒测试（含外设守护、驱动、RMUL/RMUC 协议与控制算法）
./tests/host/run_all_tests.sh

# 单独运行冒烟测试
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1
```

---

## 文档导航

- [系统总体架构图 (`docs/system_architecture.pdf`)](docs/system_architecture.pdf)
- [外设挂载与生命周期状态机图 (`docs/peripheral_state_machine.pdf`)](docs/peripheral_state_machine.pdf)
- [算法原理与数学模型 (`docs/algorithms.md`)](docs/algorithms.md)
- [应用层接入与二次开发手册 (`docs/manual-application.md`)](docs/manual-application.md)

## 开源协议

本项目采用 [MITNC-1.1（MIT + No Capture）](LICENSE) 许可协议（`LicenseRef-MITNC-1.1`）。
