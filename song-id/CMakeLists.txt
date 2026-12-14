cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)
project(song-id C CXX ASM)
pico_sdk_init()

# Credentials: secrets.cmake (git-ignored; see secrets.cmake.example),
# or -DWIFI_SSID=... -DWIFI_PASSWORD=... -DAUDD_API_TOKEN=... on the command line.
include(${CMAKE_CURRENT_LIST_DIR}/secrets.cmake OPTIONAL)
if (NOT DEFINED WIFI_SSID OR WIFI_SSID STREQUAL "")
    message(WARNING "WIFI_SSID not set: the firmware will only print a reminder. See secrets.cmake.example.")
endif()

add_executable(song-id song_id.c wow.c vga.c cover.c anim.c tjpgd/tjpgd.c)
pico_set_program_name(song-id "song-id")
pico_set_program_version(song-id "0.1")

pico_enable_stdio_usb(song-id 1)
pico_enable_stdio_uart(song-id 0)

pico_generate_pio_header(song-id ${CMAKE_CURRENT_LIST_DIR}/inmp441.pio)
pico_generate_pio_header(song-id ${CMAKE_CURRENT_LIST_DIR}/vga.pio)

target_include_directories(song-id PRIVATE ${CMAKE_CURRENT_LIST_DIR})  # lwipopts.h, mbedtls_config.h

foreach(var WIFI_SSID WIFI_PASSWORD AUDD_API_TOKEN CONNECTIVITY_TEST_HOST)
    if (DEFINED ${var})
        target_compile_definitions(song-id PRIVATE ${var}="${${var}}")
    endif()
endforeach()

target_link_libraries(song-id
    pico_stdlib
    pico_multicore
    hardware_pio
    hardware_clocks
    hardware_dma
    hardware_irq
    hardware_pwm
    pico_cyw43_arch_lwip_threadsafe_background
    pico_lwip_mbedtls
    pico_mbedtls
)

pico_add_extra_outputs(song-id)
