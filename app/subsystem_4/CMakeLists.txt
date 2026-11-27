cmake_minimum_required(VERSION 3.13)

project(imu_terrain C CXX ASM)

add_library(imu_terrain
    src/imu_terrain.c
)

target_include_directories(imu_terrain PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}/include
)

target_include_directories(imu_terrain PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/..
)

target_link_libraries(imu_terrain
    pico_stdlib
    hardware_i2c
    hardware_gpio
    FreeRTOS-Kernel-Heap4
    motor_pid_driver
    obstacle_avoidance
)

add_executable(imu_terrain_test
    src/imu_terrain_test.c
)

target_include_directories(imu_terrain_test PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
    ${CMAKE_CURRENT_LIST_DIR}/..
)

target_link_libraries(imu_terrain_test
    pico_stdlib
    hardware_i2c
    hardware_gpio
    FreeRTOS-Kernel-Heap4
    imu_terrain
    motor_pid_driver
    obstacle_avoidance
)

pico_enable_stdio_usb(imu_terrain_test 1)
pico_enable_stdio_uart(imu_terrain_test 0)

pico_add_extra_outputs(imu_terrain_test)

target_compile_options(imu_terrain PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_compile_options(imu_terrain_test PRIVATE -Wall -Wextra -Wno-unused-parameter)