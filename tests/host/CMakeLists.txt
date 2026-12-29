cmake_minimum_required(VERSION 3.22)

project(caliper_host_tests LANGUAGES C)

enable_testing()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

set(HOST_COMMON_FLAGS
    -Wall
    -Wextra
    -Werror
    -Wdouble-promotion
    -Wshadow
    -Wundef
    -fno-math-errno
    -g
    -O1
    -fsanitize=address,undefined
    -fno-omit-frame-pointer
)
set(HOST_LINK_FLAGS
    -fsanitize=address,undefined
)

# 1. 纯 C11 算法静态库（零 HAL / BSP / Device / App 头文件可见性，验证严格解耦）
add_library(caliper_host_alg STATIC
    "${REPO_ROOT}/caliper/src/algorithm/alg_attitude.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_chassis_kf.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_conversion.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_crc.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_dob.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_feedforward.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_filter.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_gravity_comp.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_imu_ahrs.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_imu_eskf.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_kf.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_kinetics.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_ladrc.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_lever_arm.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_matrix.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_pid.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_power.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_ringbuf.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_sysid.c"
    "${REPO_ROOT}/caliper/src/algorithm/alg_trajectory.c"
)
set_target_properties(caliper_host_alg PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(caliper_host_alg PUBLIC "${REPO_ROOT}/caliper/inc/algorithm")
target_compile_options(caliper_host_alg PRIVATE ${HOST_COMMON_FLAGS})
target_link_libraries(caliper_host_alg PUBLIC m)

# 2. 主机 HAL/RTOS 桩库
add_library(caliper_host_stubs STATIC
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs/h7_host_stubs.c"
)
set_target_properties(caliper_host_stubs PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(caliper_host_stubs PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/stubs")
target_compile_options(caliper_host_stubs PRIVATE ${HOST_COMMON_FLAGS})

# 3. 真实 BSP 层静态库
add_library(caliper_host_bsp STATIC
    "${REPO_ROOT}/caliper/src/bsp/bsp_board.c"
    "${REPO_ROOT}/caliper/src/bsp/bsp_fdcan.c"
    "${REPO_ROOT}/caliper/src/bsp/bsp_iwdg.c"
    "${REPO_ROOT}/caliper/src/bsp/bsp_pwm.c"
    "${REPO_ROOT}/caliper/src/bsp/bsp_spi.c"
    "${REPO_ROOT}/caliper/src/bsp/bsp_time.c"
    "${REPO_ROOT}/caliper/src/bsp/bsp_uart.c"
)
set_target_properties(caliper_host_bsp PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(caliper_host_bsp PUBLIC "${REPO_ROOT}/caliper/inc/bsp")
target_compile_options(caliper_host_bsp PRIVATE ${HOST_COMMON_FLAGS})
target_link_libraries(caliper_host_bsp PUBLIC caliper_host_stubs caliper_host_alg)

# 4. 真实 Device 层静态库
add_library(caliper_host_dev STATIC
    "${REPO_ROOT}/caliper/src/device/dev_bmi088.c"
    "${REPO_ROOT}/caliper/src/device/dev_dji_dt7.c"
    "${REPO_ROOT}/caliper/src/device/dev_dji_motor.c"
    "${REPO_ROOT}/caliper/src/device/dev_dm_motor.c"
    "${REPO_ROOT}/caliper/src/device/dev_lk_motor.c"
    "${REPO_ROOT}/caliper/src/device/dev_peripheral.c"
)
set_target_properties(caliper_host_dev PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(caliper_host_dev PUBLIC "${REPO_ROOT}/caliper/inc/device")
target_compile_options(caliper_host_dev PRIVATE ${HOST_COMMON_FLAGS})
target_link_libraries(caliper_host_dev PUBLIC caliper_host_bsp caliper_host_alg)

# 5. App 层静态库（RMUL 与 RMUC 双模式）
function(add_caliper_app_lib target_name mode_def)
    add_library(${target_name} STATIC
        "${REPO_ROOT}/caliper/src/app/app_config.c"
        "${REPO_ROOT}/caliper/src/app/app_protocol.c"
        "${REPO_ROOT}/caliper/src/app/app_referee.c"
        "${REPO_ROOT}/caliper/src/app/app_robot.c"
        "${REPO_ROOT}/caliper/src/app/app_seria_link.c"
        "${REPO_ROOT}/caliper/src/app/app_task.c"
    )
    set_target_properties(${target_name} PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
    target_include_directories(${target_name} PUBLIC "${REPO_ROOT}/caliper/inc/app")
    target_compile_options(${target_name} PRIVATE ${HOST_COMMON_FLAGS})
    target_compile_definitions(${target_name} PUBLIC ${mode_def}=1)
    target_link_libraries(${target_name} PUBLIC caliper_host_dev caliper_host_bsp caliper_host_alg)
endfunction()

add_caliper_app_lib(caliper_host_app_rmul REFEREE_MODE_RMUL)
add_caliper_app_lib(caliper_host_app_rmuc REFEREE_MODE_RMUC)

function(add_caliper_test test_name src_file link_lib)
    add_executable(${test_name} "${CMAKE_CURRENT_SOURCE_DIR}/${src_file}")
    set_target_properties(${test_name} PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
    target_include_directories(${test_name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_compile_options(${test_name} PRIVATE ${HOST_COMMON_FLAGS})
    target_link_options(${test_name} PRIVATE ${HOST_LINK_FLAGS})
    target_link_libraries(${test_name} PRIVATE ${link_lib})
    add_test(NAME ${test_name} COMMAND ${test_name})
endfunction()

add_caliper_test(test_bsp test_bsp.c caliper_host_bsp)
add_caliper_test(test_peripheral test_peripheral.c caliper_host_dev)
add_caliper_test(test_devices test_devices.c caliper_host_dev)
add_caliper_test(test_algorithms test_algorithms.c caliper_host_alg)
add_caliper_test(test_protocols_rmul test_protocols.c caliper_host_app_rmul)
add_caliper_test(test_protocols_rmuc test_protocols.c caliper_host_app_rmuc)
add_caliper_test(test_app test_app.c caliper_host_app_rmul)
