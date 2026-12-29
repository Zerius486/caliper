cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(caliper LANGUAGES C ASM)

add_executable(${CMAKE_PROJECT_NAME})

include(generated/stm32_generated.cmake)

# 固件应用模式切换: ROBOT (默认整车框架) / BRINGUP_ZERO_DEMO / BRINGUP_MOTOR_DEMO / BRINGUP_AXIS_DEMO
set(CALIPER_APP_MODE "ROBOT" CACHE STRING
    "Application firmware mode: ROBOT, BRINGUP_ZERO_DEMO, BRINGUP_MOTOR_DEMO, or BRINGUP_AXIS_DEMO")
set_property(CACHE CALIPER_APP_MODE PROPERTY STRINGS
    "ROBOT" "BRINGUP_ZERO_DEMO" "BRINGUP_MOTOR_DEMO" "BRINGUP_AXIS_DEMO")
if(NOT CALIPER_APP_MODE STREQUAL "ROBOT"
   AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_ZERO_DEMO"
   AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_MOTOR_DEMO"
   AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_AXIS_DEMO")
    message(FATAL_ERROR
        "Invalid CALIPER_APP_MODE='${CALIPER_APP_MODE}'. Expected ROBOT or BRINGUP_*_DEMO.")
endif()

# 裁判系统通信协议模式切换: RMUL (高校联盟赛，默认) 或 RMUC (高校超级对抗赛)
set(REFEREE_MODE "RMUL" CACHE STRING "Referee protocol mode: RMUC or RMUL")
set_property(CACHE REFEREE_MODE PROPERTY STRINGS "RMUC" "RMUL")
if(NOT REFEREE_MODE STREQUAL "RMUC" AND NOT REFEREE_MODE STREQUAL "RMUL")
    message(FATAL_ERROR "Invalid REFEREE_MODE='${REFEREE_MODE}'. Expected 'RMUC' or 'RMUL'.")
endif()

# 统一优化与严苛告警（仅作用于 caliper 自研层，不影响第三方 HAL / FreeRTOS）
set(CALIPER_COMMON_FLAGS
    ${STM32_TARGET_FLAGS}
    -Wall
    -Wextra
    -Werror
    -Wdouble-promotion
    -Wshadow
    -Wundef
    -fno-math-errno
    -fdata-sections
    -ffunction-sections
    -fstack-usage
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g0>
)
set(CALIPER_COMMON_DEFS
    $<$<CONFIG:Debug>:DEBUG=1>
    REFEREE_MODE_${REFEREE_MODE}=1
)

# 1. FreeRTOS 原生内核静态库（精简无用组件：移除 cmsis_os2 / timers / croutine / mpu_wrappers）
set(FREERTOS_SOURCES
    "third_party/freertos/Source/event_groups.c"
    "third_party/freertos/Source/list.c"
    "third_party/freertos/Source/queue.c"
    "third_party/freertos/Source/tasks.c"
    "third_party/freertos/Source/portable/MemMang/heap_4.c"
    "third_party/freertos/Source/portable/GCC/ARM_CM4F/port.c"
)
add_library(FreeRTOS STATIC ${FREERTOS_SOURCES})
target_include_directories(FreeRTOS PUBLIC
    "board"
    "third_party/freertos/Source/include"
    "third_party/freertos/Source/portable/GCC/ARM_CM4F"
)
target_link_libraries(FreeRTOS PUBLIC stm32_bsp)
target_compile_options(FreeRTOS PRIVATE
    ${STM32_TARGET_FLAGS}
    -fdata-sections
    -ffunction-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g0>
)

# 2. 纯 C11 算法层（零 HAL / BSP / Device / App / FreeRTOS 头文件可见性）
add_library(caliper_alg STATIC
    "caliper/src/algorithm/alg_attitude.c"
    "caliper/src/algorithm/alg_chassis_kf.c"
    "caliper/src/algorithm/alg_conversion.c"
    "caliper/src/algorithm/alg_crc.c"
    "caliper/src/algorithm/alg_dob.c"
    "caliper/src/algorithm/alg_feedforward.c"
    "caliper/src/algorithm/alg_filter.c"
    "caliper/src/algorithm/alg_gravity_comp.c"
    "caliper/src/algorithm/alg_imu_ahrs.c"
    "caliper/src/algorithm/alg_imu_eskf.c"
    "caliper/src/algorithm/alg_kf.c"
    "caliper/src/algorithm/alg_kinetics.c"
    "caliper/src/algorithm/alg_ladrc.c"
    "caliper/src/algorithm/alg_lever_arm.c"
    "caliper/src/algorithm/alg_matrix.c"
    "caliper/src/algorithm/alg_pid.c"
    "caliper/src/algorithm/alg_power.c"
    "caliper/src/algorithm/alg_ringbuf.c"
    "caliper/src/algorithm/alg_sysid.c"
    "caliper/src/algorithm/alg_trajectory.c"
)
set_target_properties(caliper_alg PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(caliper_alg PUBLIC "caliper/inc/algorithm")
target_compile_options(caliper_alg PRIVATE ${CALIPER_COMMON_FLAGS})
target_compile_definitions(caliper_alg PRIVATE ${CALIPER_COMMON_DEFS})
target_link_libraries(caliper_alg PUBLIC m)

# 3. BSP 硬件抽象层（唯一直接操作 HAL / 寄存器的自研层）
add_library(caliper_bsp STATIC
    "caliper/src/bsp/bsp_board.c"
    "caliper/src/bsp/bsp_fdcan.c"
    "caliper/src/bsp/bsp_iwdg.c"
    "caliper/src/bsp/bsp_pwm.c"
    "caliper/src/bsp/bsp_spi.c"
    "caliper/src/bsp/bsp_time.c"
    "caliper/src/bsp/bsp_uart.c"
)
target_include_directories(caliper_bsp PUBLIC "caliper/inc/bsp" "board")
target_compile_options(caliper_bsp PRIVATE ${CALIPER_COMMON_FLAGS})
target_compile_definitions(caliper_bsp PRIVATE ${CALIPER_COMMON_DEFS})
target_link_libraries(caliper_bsp PUBLIC stm32_bsp caliper_alg)

# 4. Device 外设驱动与守护层（不依赖 app / FreeRTOS）
add_library(caliper_dev STATIC
    "caliper/src/device/dev_bmi088.c"
    "caliper/src/device/dev_dji_dt7.c"
    "caliper/src/device/dev_dji_motor.c"
    "caliper/src/device/dev_dm_motor.c"
    "caliper/src/device/dev_lk_motor.c"
    "caliper/src/device/dev_peripheral.c"
)
target_include_directories(caliper_dev PUBLIC "caliper/inc/device")
target_compile_options(caliper_dev PRIVATE ${CALIPER_COMMON_FLAGS})
target_compile_definitions(caliper_dev PRIVATE ${CALIPER_COMMON_DEFS})
target_link_libraries(caliper_dev PUBLIC caliper_bsp caliper_alg)

# 5. 轻量级 Seria 调试通信复用层（无 RobotSystem 依赖）
add_library(caliper_seria STATIC
    "caliper/src/app/app_seria_link.c"
)
target_include_directories(caliper_seria PUBLIC "caliper/inc/app")
target_compile_options(caliper_seria PRIVATE ${CALIPER_COMMON_FLAGS})
target_compile_definitions(caliper_seria PRIVATE ${CALIPER_COMMON_DEFS})
target_link_libraries(caliper_seria PUBLIC caliper_bsp caliper_alg)

# 6. 可执行产物装配
if(CALIPER_APP_MODE STREQUAL "ROBOT")
    set(CALIPER_OUTPUT_NAME "caliper")
    add_library(caliper_app STATIC
        "board/board_rtos.c"
        "caliper/src/app/app_config.c"
        "caliper/src/app/app_protocol.c"
        "caliper/src/app/app_referee.c"
        "caliper/src/app/app_robot.c"
        "caliper/src/app/app_task.c"
    )
    target_include_directories(caliper_app PUBLIC "caliper/inc/app" "board")
    target_compile_options(caliper_app PRIVATE ${CALIPER_COMMON_FLAGS})
    target_compile_definitions(caliper_app PRIVATE ${CALIPER_COMMON_DEFS})
    target_link_libraries(caliper_app PUBLIC caliper_dev caliper_seria caliper_bsp caliper_alg FreeRTOS)

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE "board/board_main.c")
    target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE caliper_app)
else()
    add_library(caliper_bringup_common STATIC
        "demos/bringup_common/bringup_common.c"
    )
    target_include_directories(caliper_bringup_common PUBLIC "demos/bringup_common" "board")
    target_compile_options(caliper_bringup_common PRIVATE ${CALIPER_COMMON_FLAGS})
    target_compile_definitions(caliper_bringup_common PRIVATE ${CALIPER_COMMON_DEFS})
    target_link_libraries(caliper_bringup_common PUBLIC
        caliper_dev caliper_seria caliper_bsp caliper_alg FreeRTOS)

    if(CALIPER_APP_MODE STREQUAL "BRINGUP_ZERO_DEMO")
        set(CALIPER_OUTPUT_NAME "bringup_zero")
        set(CALIPER_DEMO_SRC "demos/bringup_zero/bringup_zero_demo.c")
    elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_MOTOR_DEMO")
        set(CALIPER_OUTPUT_NAME "bringup_motor")
        set(CALIPER_DEMO_SRC "demos/bringup_motor/bringup_motor_demo.c")
    else()
        set(CALIPER_OUTPUT_NAME "bringup_axis")
        set(CALIPER_DEMO_SRC "demos/bringup_axis/bringup_axis_demo.c")
    endif()

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        "board/board_main.c"
        "${CALIPER_DEMO_SRC}"
    )
    target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE caliper_bringup_common)
endif()

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "board")
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE ${CALIPER_COMMON_FLAGS})
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ${CALIPER_COMMON_DEFS})
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE caliper_bsp FreeRTOS)

stm32_configure_target(${CMAKE_PROJECT_NAME} OUTPUT_NAME "${CALIPER_OUTPUT_NAME}")
