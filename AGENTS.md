# Caliper Engineering Rules

## Architecture & Layering

- `stm32.toml` + `stm32cube_cli` (`stm32 gen`) owns `generated/` (HAL config, `linker.ld`, clock tree, GPIO/UART/SPI/TIM/FDCAN/DMA init, `hal_timebase_tim.c`, `stm32_it.c`). Never manually edit `generated/`.
- `board/`: Board entry (`board_main.c` calling generated `board_init()` and starting FreeRTOS), FreeRTOS thread bootstrap (`board_rtos.c`), and `FreeRTOSConfig.h`.
- `caliper/inc/bsp/` & `caliper/src/bsp/`: Hardware wrappers (`bsp_uart`, `bsp_spi`, `bsp_fdcan`, `bsp_iwdg`, `bsp_stream`, `bsp_profile`, `bsp_pwm`, `bsp_critical`).
- `caliper/inc/device/` & `caliper/src/device/`: Peripheral drivers (`dev_dji_motor`, `dev_dm_motor`, `dev_lk_motor`, `dev_bmi088`, `dev_dji_dt7`) and unified lifecycle state machine (`dev_peripheral`). Every actuator or sensor driver MUST embed `PeripheralGuard` and force zero control/torque output when disabled, offline, or faulted.
- `caliper/inc/algorithm/` & `caliper/src/algorithm/`: Pure C11, zero global mutable state, caller-allocated structs, SI units (`rad`, `rad/s`, `m`, `m/s`, `A`, `N·m`, `s`).
- `caliper/inc/app/` & `caliper/src/app/`: Robot configuration, FreeRTOS task logic, referee system (`app_referee`, `REFEREE_MODE=RMUL|RMUC`, default `RMUL`), and vision protocol (aligned with `vernier`).

## Memory & Cache Rules (STM32H723VG)

- Declarative `[mpu.regions.*]` and `zero_init = true` in `stm32.toml` drive generated `board_mpu_init()` and `board_zero_noload_sections()`, invoked by `board_core_init()` before enabling `I-Cache` and `D-Cache`.
- `RAM_D2` (`0x30000000`, `32 KB`) is configured by MPU as Normal Non-Cacheable. Only pure raw `DMA1`/`DMA2` TX/RX arrays MUST be placed in `.dma_buffer` and aligned to 32-byte Cache Lines (`__attribute__((section(".dma_buffer"), aligned(32)))`); keep control metadata structs in `.bss`. `DMA1`/`DMA2` cannot access `DTCM`.
- High-frequency 1 kHz state objects (e.g. `g_bmi088`) should be placed in `.dtcmram` (`0x20000000`, `128 KB`). Never allocate multi-KB structs on FreeRTOS task stacks. FreeRTOS projects omit `[build].heap_size` so `_Min_Heap_Size` defaults to `0x0`.

## Numerical & FPU Rules (Cortex-M7 FPv5-D16)

- Never use bare `M_PI` in `float` expressions without a `(float)` cast or `float` constants.
- All public algorithm entry points MUST guard against `NULL` pointers, `!isfinite()` inputs, and `dt <= 0.0f`.

## Verification & Git Conventions

- After modifying `caliper/src/algorithm/`, `caliper/src/device/`, or `caliper/src/app/`, run host white-box tests via `./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c` (plus `-DREFEREE_MODE_RMUC=1`) and verify firmware builds via `stm32 gen && stm32 build && stm32 build -r`.
- Commit messages must use Chinese Conventional Commits (`feat(scope): ...`, `fix(scope): ...`, `perf(scope): ...`).
