cmake_minimum_required(VERSION 3.13)

project(line_barcode C CXX ASM)

add_library(line_barcode
    src/line_barcode.c
)

target_include_directories(line_barcode PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}/include
)

target_include_directories(line_barcode PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/..
)

target_link_libraries(line_barcode
    pico_stdlib
    hardware_adc
    hardware_gpio
    FreeRTOS-Kernel-Heap4
    motor_pid_driver
    obstacle_avoidance
)

add_executable(line_barcode_test
    src/line_barcode_test.c
)

target_include_directories(line_barcode_test PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
    ${CMAKE_CURRENT_LIST_DIR}/..
)

target_link_libraries(line_barcode_test
    pico_stdlib
    hardware_adc
    hardware_gpio
    FreeRTOS-Kernel-Heap4
    line_barcode
    motor_pid_driver
)

pico_enable_stdio_usb(line_barcode_test 1)
pico_enable_stdio_uart(line_barcode_test 0)

pico_add_extra_outputs(line_barcode_test)

target_compile_options(line_barcode PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_compile_options(line_barcode_test PRIVATE -Wall -Wextra -Wno-unused-parameter)