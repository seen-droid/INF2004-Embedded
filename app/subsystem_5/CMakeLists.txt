cmake_minimum_required(VERSION 3.13)

project(obstacle_avoidance C CXX ASM)

add_library(obstacle_avoidance
    src/obstacle_avoidance.c
    src/obstacle_logic.c
    src/servo.c
    src/hcsr04.c
)

target_include_directories(obstacle_avoidance PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}/include
)

target_include_directories(obstacle_avoidance PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/..
)

target_link_libraries(obstacle_avoidance
    pico_stdlib
    hardware_pwm
    hardware_gpio
    hardware_clocks # servo.c uses clock_get_hz(clk_sys) to derive the PWM clkdiv
    pico_time
    FreeRTOS-Kernel-Heap4 # FreeRTOS kernel and dynamic heap (public header needs FreeRTOS.h/queue.h)
)

target_compile_definitions(obstacle_avoidance PRIVATE
    OBSTACLE_NO_DEMO_MAIN=1
)