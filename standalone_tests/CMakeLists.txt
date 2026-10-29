
cmake_minimum_required(VERSION 3.13)

# Pico W board
set(PICO_BOARD pico_w CACHE STRING "Board type")

# Find Pico SDK
if(NOT DEFINED ENV{PICO_SDK_PATH})
    message(FATAL_ERROR
        "Please set PICO_SDK_PATH to your Pico SDK location"
    )
endif()

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(PicoWStandaloneTests C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# ====================================
# Wi-Fi Test
# ====================================

add_executable(wifi_test
    wifi_test.c
)

pico_enable_stdio_uart(wifi_test 0)
pico_enable_stdio_usb(wifi_test 1)

target_link_libraries(wifi_test
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
)

target_include_directories(wifi_test PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(wifi_test)

# ====================================
# Robot HTTP Receiver
# ====================================

add_executable(robot_receiver
    robot_receiver.c
)

pico_enable_stdio_uart(robot_receiver 0)
pico_enable_stdio_usb(robot_receiver 1)

target_link_libraries(robot_receiver
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
)

target_include_directories(robot_receiver PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(robot_receiver)
