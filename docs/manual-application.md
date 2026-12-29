# 应用开发手册

## 1. 分层架构与任务模型

`stm32.toml` 由 `stm32cube_cli`（`stm32 gen`，`v1.1.0`）生成 `generated/` 内的 HAL、时钟、MPU、DMA、分级 NVIC 与 `linker.ld`；`CMakeLists.txt` 将自研代码按依赖单向隔离为 5 个静态库：

| 静态库 | 职责与依赖边界 |
| --- | --- |
| `caliper_alg` | 纯 C11 算法与基础设施（`alg_*`），零 HAL/BSP/Device/App/FreeRTOS 可见性 |
| `caliper_bsp` | 唯一直接调用 STM32 HAL / 寄存器的硬件抽象层（`bsp_*`） |
| `caliper_dev` | 纯执行器/传感器驱动与紧缩守护状态机（`dev_*`），不嵌入控制律、不依赖 FreeRTOS |
| `caliper_seria` | 无整车依赖的轻量 `seria` Custom Struct 双向通信复用层 |
| `caliper_app` | 原生 FreeRTOS 5 任务调度、整车监督逻辑、裁判系统与 `vernier` 视觉协议 |

### 原生 FreeRTOS 五静态任务（`.dtcmram`）

`board/board_rtos.c` 直接使用原生 FreeRTOS 静态分配（无 `cmsis_os2` 抽象层），全部栈与 TCB 置于 0 等待周期 `DTCM`：

| 任务 | 优先级 | 栈深（字 / 字节） | 周期 / 触发方式 | 职责 |
| --- | :---: | :---: | --- | --- |
| `Supervisor` | `tskIDLE_PRIORITY + 8` | 512w / 2048 B | 5 ms（`xTaskDelayUntil`） | 总线自愈、外设超时轮询、真锁存急停审核、心跳门控 IWDG |
| `Gimbal` | `tskIDLE_PRIORITY + 6` | 1024w / 4096 B | 1 ms（`xTaskDelayUntil`） | IMU AHRS 解算、云台闭环与视觉自瞄 |
| `Chassis` | `tskIDLE_PRIORITY + 4` | 768w / 3072 B | 1 ms（`xTaskDelayUntil`） | 底盘运动学、速度融合与功率分配 |
| `Shoot` | `tskIDLE_PRIORITY + 4` | 512w / 2048 B | 1 ms（`xTaskDelayUntil`） | 摩擦轮、拨弹与热量控制 |
| `Comm` | `tskIDLE_PRIORITY + 2` | 512w / 2048 B | ISR 通知 + 10 ms 兜底 | 裁判系统解包（`RefereeUpdate`）与 30 Hz TX 限频队列发送 |

启动顺序：`board_init()` → `BspBoardInit()`（捕获复位源、开启 `BKPSRAM` 与独立 Fault 异常）→ `BspTimeInit()`（DWT）→ `BoardRtosInit()`（含 `AppConfigInit()` 与 5 任务创建）→ `vTaskStartScheduler()`。`SupervisorTaskInit()` 完成后通过 `EventGroup` 释放 `kAppStartupBitSupervisorReady` 屏障，其余 4 个任务随后进入各自 `Init()` 与循环。

## 2. 硬件内存、Cache 与安全联锁（DM-MC02 v1.0）

- **MPU 与零初始化**：`stm32.toml` 声明式配置 `RAM_D2`（`0x30000000`, `32 KB`）为 Normal Non-Cacheable，`0x00000000`（`32 B`）为 NULL 指针保护区，外部 `0x60000000–0x9FFFFFFF` 为 `NO_ACCESS + XN`。仅原始 DMA 收发数组置于 `.dma_buffer`（32 B 对齐），控制结构体留在 `.bss`。
- **24 V 加热片故障硬急断与 `BKPSRAM` 黑匣子**：`board_main.c` 在任意 Fault / 栈溢出 / 内存分配失败 / `configASSERT` 时均执行 `BspBoardEmergencySafeOff()`（立即关断 `TIM3_CH4` 并将 `PB01` 强制拉低，防 24 V 加热电阻过热）并写入 `BKPSRAM`（`.bkpsram_log`，热复位后可通过 `BspBlackboxRead()` 读回故障类型、任务名与 `CFSR/HFSR/BFAR/MMFAR`）。
- **可控电源与按键**：`bsp_board.h` 提供 `BspBoardSetPowerOut1()`（`PC14`/CAN1 24 V）、`BspBoardSetPowerOut2()`（`PC13`/CAN2 24 V）、`BspBoardSetPower5V()`（`PC15`/外部 5 V）与 `BspBoardReadUserKey()`（`PA15` 低有效）。
- **真锁存急停与心跳门控 IWDG**：关键外设故障或离线时 `SupervisorTaskLoop()` 立即触发 `PeripheralManagerEmergencyStopAll()` 并**保持锁存**，即使外设恢复在线也不会自动解封，必须显式调用 `AppSupervisorRequestClearEstop()` 且确认全部关键外设在线无故障后才放行。任一活跃任务超过 `heartbeat_timeout_ms` 未更新心跳时停止喂狗，由 IWDG1 触发硬件复位。

## 3. 总线绑定与外设驱动接入

### 3.1 FDCAN 总线与达妙（DM）电机

执行器不再依赖全局弱回调，初始化时直接绑定 `BspFdcanBus *`，由 `bsp_fdcan` 16 槽 RX 分发表按 `(id, mask)` 自动投递：

```c
BspFdcanBus *can3 = BspFdcanInit(kBspFdcan3, &hfdcan3);

DmMotor pitch;
DmMotorConfig cfg = {
    .name = "gimbal_pitch",
    .bus = can3,
    .type = kDmMotorTypeJ4340,
    .mode = kDmMotorModeMit,
    .tx_id = 0x02U,
    .master_id = 0x12U,
    .direction = -1,
    .timeout_ms = kPeripheralDefaultTimeoutMotorMs,
    .limits = NULL, // 使用型号预设；实机如改过 PMAX/VMAX/TMAX 请传入自定义 limits
};
DmMotorInit(&pitch, &cfg);
PeripheralManagerRegister(&pitch.guard, true);

// 1 kHz 控制周期内：
MotorFeedback fb;
DmMotorGetFeedback(&pitch, &fb); // 无锁 Seqlock 读取统一快照
DmMotorService(&pitch, want_enable, clear_fault_req, now_ms);
if (want_enable && PeripheralIsEnabled(&pitch.guard))
{
  DmMotorSendMit(&pitch, 0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}
```

达妙反馈 `ERR` 仅 `0x00`（失能）与 `0x01`（使能）为正常态，`0x02`–`0x0F` 均触发 `Fault`；`DmMotorRequestEnable()` 严格等待总线回帧 `ERR == 0x01` 后才由 `PeripheralGuardConfirmEnabled()` 进入 `Enabled`。支持五款预设型号与全部四种控制模式（`DmMotorSendMit` / `DmMotorSendPosVel` / `DmMotorSendVel` / `DmMotorSendForcePos`）：

| 型号枚举 | 电机型号 | `PMAX` (rad) | `VMAX` (rad/s) | `TMAX` (N·m) |
| --- | --- | :---: | :---: | :---: |
| `kDmMotorTypeJ4310` | DM-J4310 | 12.5 | 30.0 | 10.0 |
| `kDmMotorTypeJ4340` | DM-J4340 | 12.5 | 8.0 | 28.0 |
| `kDmMotorTypeJ6248P` | DM-J6248P | 12.5 | 20.0 | 120.0 |
| `kDmMotorTypeJ8009P` | DM-J8009P | 12.5 | 45.0 | 54.0 |
| `kDmMotorTypeJ10010L` | DM-J10010L | 12.5 | 25.0 | 200.0 |

### 3.2 大疆（DJI）与瓴控（LK）电机

`DjiMotor` 已彻底解耦内部控制律，作为纯粹执行器接收 SI 电流目标（A）并输出统一 `MotorFeedback`：

```c
DjiMotor wheel[4];
// 分别以 DjiMotorInit(&wheel[i], &cfg) 绑定至 BspFdcanBus
DjiMotorSetCurrent(&wheel[i], target_ampere);
DjiMotor *group[4] = {&wheel[0], &wheel[1], &wheel[2], &wheel[3]};
DjiMotorGroupTransmit(can1, 0x200U, group, 4U); // 非 Enabled/离线/故障电机自动打包为 0
```

`LkMotor` 同理支持 `LkMotorInit()`、`LkMotorSetCurrentUnits()` / `LkMotorSetTorqueNm()`、`LkMotorRequestClearFault()`（`0x9B`）与受守护保护的 `LkMotorGroupTransmit()`（`0x280`）。

### 3.3 BMI088 纯传感器驱动 + `alg_imu_ahrs`

`dev_bmi088` 仅负责 SPI2 阻塞自检、2/3 阶段异步 DMA 采样（`Bmi088TriggerAsyncRead()`）、`TEMP_MSB == 0x80` 无效温过滤、连续错误迟滞（默认 5 次）与单边防饱和 24 V 加热控制（`Bmi088ServiceHeater()`）；姿态融合完全位于纯 C11 `alg_imu_ahrs`：

```c
Bmi088Sample raw;
if (Bmi088GetSample(&g_imu_sensor, &raw))
{
  ImuAhrsUpdate(&g_imu_ahrs, raw.accel_mps2, raw.gyro_rad_s, dt);
  Bmi088ServiceHeater(&g_imu_sensor);
}
```

### 3.4 遥控器、裁判系统与视觉协议

- **DT7 (`dev_dji_dt7`)**：非单例对象，绑定 `BspUartInit(kBspUart5, &huart5, ...)`，内置 18 B 环形帧重组与 5 ms 间隔同步复位，通过 `Dt7GetSnapshot()` 无锁读取摇杆、键鼠与 `uint16_t key_mask`。
- **裁判系统 (`app_referee`)**：通过 `RefereeInit(&g_referee, port, port)` 自动登记 `PeripheralGuard` 与 `AlgRingBuf` 接收回调；`CommTaskLoop()` 调用 `RefereeUpdate()` 解包与 `RefereeServiceTx()` 按 $\le 30\ \mathrm{Hz}$（34 ms 间隔）发送 `RefereeQueueTx()` 队列。业务任务使用 `RefereeGet*()` 原子读取快照。通过 `-DREFEREE_MODE=RMUC` 切换超级对抗赛结构体位域（默认 `RMUL`）。
- **视觉协议 (`app_protocol`)**：通过 `VisionProtocolInit(port)` 绑定 `USART10`（921600 bps，拒绝 RS485 无回退）；`VisionProtocolSampleCommand(&cmd, 0.015f)` 基于 DWT 周期实现微秒级运动学外推；`VisionProtocolUpdateFromFluImu()` 使用 `BodyGyroToEulerRate()` 执行严格 ZYX 欧拉角速度投影。

## 4. 三套单轴 Bring-up Demo

通过 `-DCALIPER_APP_MODE=...` 切换编译，共享 `demos/bringup_common/` 底座（自动初始化 `board_dma_init()`、FDCAN3、UART7、`SeriaLink` 与 500 ms `IWDG`）：

- `BRINGUP_ZERO_DEMO`（`bringup_zero.elf`）：纯 `0xFD` 失能查询零位角与机械行程测算，绝不发使能/写零点帧；
- `BRINGUP_MOTOR_DEMO`（`bringup_motor.elf`）：单电机速度闭环与纯力矩开环诊断，带使能前安全预检、`dm_err_code` 与 `TRQ_SAT` 通道；
- `BRINGUP_AXIS_DEMO`（`bringup_axis.elf`）：带软限位护栏、重力/弹性前馈（`alg_gravity_comp`）与超限/超速/过温锁存保护的单轴串级闭环。
