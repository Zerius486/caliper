cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(caliper LANGUAGES C ASM)

add_executable(${CMAKE_PROJECT_NAME})

include(generated/stm32_generated.cmake)

# 固件应用模式切换: ROBOT (默认整车框架) / BRINGUP_ZERO_DEMO / BRINGUP_MOTOR_DEMO / BRINGUP_AXIS_DEMO
set(CALIPER_APP_MODE "ROBOT" CACHE STRING "Application firmware mode: ROBOT, BRINGUP_ZERO_DEMO, BRINGUP_MOTOR_DEMO, or BRINGUP_AXIS_DEMO")
set_property(CACHE CALIPER_APP_MODE PROPERTY STRINGS "ROBOT" "BRINGUP_ZERO_DEMO" "BRINGUP_MOTOR_DEMO" "BRINGUP_AXIS_DEMO")
if(NOT CALIPER_APP_MODE STREQUAL "ROBOT" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_ZERO_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_MOTOR_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_AXIS_DEMO")
    message(FATAL_ERROR "Invalid CALIPER_APP_MODE='${CALIPER_APP_MODE}'. Expected 'ROBOT', 'BRINGUP_ZERO_DEMO', 'BRINGUP_MOTOR_DEMO', or 'BRINGUP_AXIS_DEMO'.")
endif()

# 裁判系统通信协议模式切换: RMUL (高校联盟赛，默认) 或 RMUC (高校超级对抗赛)
set(REFEREE_MODE "RMUL" CACHE STRING "Referee protocol mode: RMUC or RMUL")
set_property(CACHE REFEREE_MODE PROPERTY STRINGS "RMUC" "RMUL")
if(NOT REFEREE_MODE STREQUAL "RMUC" AND NOT REFEREE_MODE STREQUAL "RMUL")
    message(FATAL_ERROR "Invalid REFEREE_MODE='${REFEREE_MODE}'. Expected 'RMUC' or 'RMUL'.")
endif()

# FreeRTOS static library (isolated from stm32cube_cli generated/)
set(FREERTOS_SOURCES
    "third_party/freertos/Source/portable/Common/mpu_wrappers_v2.c"
    "third_party/freertos/Source/croutine.c"
    "third_party/freertos/Source/event_groups.c"
    "third_party/freertos/Source/list.c"
    "third_party/freertos/Source/queue.c"
    "third_party/freertos/Source/stream_buffer.c"
    "third_party/freertos/Source/tasks.c"
    "third_party/freertos/Source/timers.c"
    "third_party/freertos/Source/CMSIS_RTOS_V2/cmsis_os2.c"
    "third_party/freertos/Source/portable/MemMang/heap_4.c"
    "third_party/freertos/Source/portable/GCC/ARM_CM4F/port.c"
)
add_library(FreeRTOS STATIC ${FREERTOS_SOURCES})
target_include_directories(FreeRTOS PUBLIC
    "board"
    "third_party/freertos/Source/include"
    "third_party/freertos/Source/CMSIS_RTOS_V2"
    "third_party/freertos/Source/portable/GCC/ARM_CM4F"
    "third_party/freertos/CMSIS_RTOS2/Include"
)
target_link_libraries(FreeRTOS PUBLIC stm32_bsp)
target_compile_options(FreeRTOS PRIVATE
    ${STM32_TARGET_FLAGS}
    -fdata-sections
    -ffunction-sections
    $<$<CONFIG:Debug>:-O0 -g3>
    $<$<CONFIG:Release>:-O2 -g0>
)

# Application, Device, Algorithm, BSP, and Board sources
if(CALIPER_APP_MODE STREQUAL "BRINGUP_ZERO_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_zero")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_zero/bringup_zero_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_MOTOR_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_motor")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_motor/bringup_motor_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_motion.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_AXIS_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_axis")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_axis/bringup_axis_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_motion.c"
        "caliper/src/algorithm/alg_gravity_comp.c"
    )
else()
    set(CALIPER_OUTPUT_NAME "caliper")
    file(GLOB_RECURSE CALIPER_SOURCES CONFIGURE_DEPENDS
        "board/*.c"
        "caliper/src/bsp/*.c"
        "caliper/src/device/*.c"
        "caliper/src/algorithm/*.c"
        "caliper/src/app/*.c"
    )
endif()
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CALIPER_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "board"
    "caliper/inc/bsp"
    "caliper/inc/device"
    "caliper/inc/algorithm"
    "caliper/inc/app"
)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    REFEREE_MODE_${REFEREE_MODE}=1
)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    FreeRTOS
)

stm32_configure_target(${CMAKE_PROJECT_NAME} OUTPUT_NAME "${CALIPER_OUTPUT_NAME}")
