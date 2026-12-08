cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(caliper LANGUAGES C ASM)

add_executable(${CMAKE_PROJECT_NAME})

include(generated/stm32_generated.cmake)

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

# CMSIS-DSP static library
file(GLOB_RECURSE CMSIS_DSP_SOURCES CONFIGURE_DEPENDS
    "third_party/cmsis_dsp/Source/BasicMathFunctions/*.c"
    "third_party/cmsis_dsp/Source/CommonTables/*.c"
    "third_party/cmsis_dsp/Source/ComplexMathFunctions/*.c"
    "third_party/cmsis_dsp/Source/ControllerFunctions/*.c"
    "third_party/cmsis_dsp/Source/FastMathFunctions/*.c"
    "third_party/cmsis_dsp/Source/FilteringFunctions/*.c"
    "third_party/cmsis_dsp/Source/MatrixFunctions/*.c"
    "third_party/cmsis_dsp/Source/StatisticsFunctions/*.c"
    "third_party/cmsis_dsp/Source/SupportFunctions/*.c"
    "third_party/cmsis_dsp/Source/TransformFunctions/*.c"
)
add_library(CMSIS_DSP STATIC ${CMSIS_DSP_SOURCES})
target_include_directories(CMSIS_DSP PUBLIC
    "third_party/cmsis_dsp/Include"
    "third_party/cmsis_dsp/PrivateInclude"
)
target_link_libraries(CMSIS_DSP PUBLIC stm32_bsp)
target_compile_definitions(CMSIS_DSP PUBLIC
    ARM_MATH_CM7
    ARM_MATH_MATRIX_CHECK
    ARM_MATH_ROUNDING
)
target_compile_options(CMSIS_DSP PRIVATE
    ${STM32_TARGET_FLAGS}
    -fdata-sections
    -ffunction-sections
    $<$<CONFIG:Debug>:-O0 -g3>
    $<$<CONFIG:Release>:-O2 -g0>
)

# Application, Device, Algorithm, BSP, and Board sources
file(GLOB_RECURSE CALIPER_SOURCES CONFIGURE_DEPENDS
    "board/*.c"
    "caliper/src/bsp/*.c"
    "caliper/src/device/*.c"
    "caliper/src/algorithm/*.c"
    "caliper/src/app/*.c"
)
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
    CMSIS_DSP
)

stm32_configure_target(${CMAKE_PROJECT_NAME})
