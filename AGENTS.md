# Caliper Engineering Rules

## Architecture & Layering

- `stm32.toml` + `stm32cube_cli` (`stm32 gen`) owns `generated/` (HAL config, `linker.ld`, clock tree, GPIO/UART/SPI/TIM/FDCAN/DMA init, `hal_timebase_tim.c`, `stm32_it.c`). Never manually edit `generated/`.
- `board/`: Board entry (`board_main.c` calling `board_init()`, `BspBoardInit()`, `BspTimeInit()`, and starting FreeRTOS), native static FreeRTOS thread bootstrap (`board_rtos.c` with 5 `.dtcmram` static tasks and `EventGroup` startup barrier), and `FreeRTOSConfig.h` (no `cmsis_os2`).
- `caliper/inc/bsp/` & `caliper/src/bsp/`: Hardware wrappers (`bsp_board`, `bsp_critical`, `bsp_fdcan`, `bsp_iwdg`, `bsp_pwm`, `bsp_spi`, `bsp_time`, `bsp_uart`). Only layer directly calling STM32 HAL or registers.
- `caliper/inc/device/` & `caliper/src/device/`: Pure actuator/sensor drivers (`dev_dji_motor`, `dev_dm_motor`, `dev_lk_motor`, `dev_bmi088`, `dev_dji_dt7`), unified `MotorFeedback` (`dev_motor.h`), and compact `PeripheralGuard` / `PeripheralManager` (`dev_peripheral`). Actuators bind directly to `BspFdcanBus` and do NOT embed PID/LADRC controllers; `dev_bmi088` is a pure sensor driver decoupled from attitude fusion (`alg_imu_ahrs`). Every driver MUST embed `PeripheralGuard` and force zero control/torque output when disabled, offline, or faulted.
- `caliper/inc/algorithm/` & `caliper/src/algorithm/`: Strictly pure C11 (`-std=c11`, zero HAL/BSP/Device/App/FreeRTOS header visibility), zero global mutable state, caller-allocated structs, SI units (`rad`, `rad/s`, `m`, `m/s`, `A`, `N·m`, `s`).
- `caliper/inc/app/` & `caliper/src/app/`: Robot configuration (`app_config`), 5-task scheduler (`app_task`: `Supervisor`, `Gimbal`, `Chassis`, `Shoot`, `Comm`), top-level safety supervisor (`app_robot` with truly latched E-stop and heartbeat-gated IWDG), referee system (`app_referee_defs` + `app_referee`, `REFEREE_MODE=RMUL|RMUC`, default `RMUL`), `vernier` vision protocol (`app_protocol`), and standalone `seria` telemetry link (`app_seria_link`).
- `demos/`: Shared `bringup_common` base + 3 minimal single-axis bring-up demos (`bringup_zero`, `bringup_motor`, `bringup_axis`).

## Memory, Cache & Safety Rules (STM32H723VG / DM-MC02 v1.0)

- Declarative `[mpu.regions.*]` and `zero_init = true` in `stm32.toml` drive generated `board_mpu_init()` and `board_zero_noload_sections()`, invoked by `board_core_init()` before enabling `I-Cache` and `D-Cache`. Includes NULL-pointer guard (`0x00000000`, 32 B) and external memory `NO_ACCESS` + `XN`.
- `RAM_D2` (`0x30000000`, `32 KB`) is MPU Normal Non-Cacheable. Only pure raw `DMA1`/`DMA2` TX/RX arrays MUST be placed in `.dma_buffer` aligned to 32-byte Cache Lines (`__attribute__((section(".dma_buffer"), aligned(32)))`); keep control metadata structs in `.bss`. `DMA1`/`DMA2` cannot access `DTCM`.
- High-frequency task stacks, TCBs, and 1 kHz state objects belong in `.dtcmram` (`0x20000000`, `128 KB`). Fault/assert/stack-overflow handlers MUST cut the 24 V BMI088 heater (`PB01` / `TIM3_CH4`) via `BspBoardEmergencySafeOff()` and record fault context into `.bkpsram_log` (`BKPSRAM`, `0x38800000`, `4 KB`, `zero_init = false`).
- FreeRTOS projects omit `[build].heap_size` so `_Min_Heap_Size` defaults to `0x0`. Critical sections use `BASEPRI` (`kBspCriticalBasepri == configMAX_SYSCALL_INTERRUPT_PRIORITY == 5 << 4`) rather than global `PRIMASK` disables.

## Numerical, Style & FPU Rules (Cortex-M7 FPv5-D16)

- Build with `-Wall -Wextra -Werror -Wdouble-promotion -Wshadow -Wundef -fno-math-errno -fstack-usage`.
- Never use bare `M_PI` in `float` expressions; use `ALG_PI_F` / `ALG_TWO_PI_F` from `alg_conversion.h`.
- All public algorithm entry points MUST guard against `NULL` pointers, `!isfinite()` inputs, and `dt <= 0.0f`.
- Format all C/H sources in `board/`, `caliper/`, `demos/`, and `tests/host/` using `.clang-format` (`ColumnLimit: 100`, Allman braces).

## Verification & Git Conventions

- Run the full CTest host suite with ASan+UBSan via `./tests/host/run_all_tests.sh` (covers BSP, Peripheral, Devices, Algorithms, RMUL/RMUC Protocols, and App Supervisor).
- Verify firmware builds via `stm32 check && stm32 gen && stm32 build && stm32 build -r`, plus RMUC and all 3 `BRINGUP_*_DEMO` targets.
- Commit messages must use Chinese Conventional Commits (`feat(scope): ...`, `fix(scope): ...`, `perf(scope): ...`, `refactor(scope): ...`).
