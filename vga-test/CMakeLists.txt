# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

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

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(vga-test C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(vga-test vga-image.c)
pico_generate_pio_header(vga-test ${CMAKE_CURRENT_LIST_DIR}/vga.pio)

pico_set_program_name(vga-test "vga-test")
pico_set_program_version(vga-test "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(vga-test 0)
pico_enable_stdio_usb(vga-test 1)

# Add the standard library to the build
target_link_libraries(vga-test
        pico_stdlib
        hardware_pio
        hardware_dma
        hardware_pwm
        hardware_irq)

# Add the standard include files to the build
target_include_directories(vga-test PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# Add any user requested libraries
target_link_libraries(vga-test 
        
        )

pico_add_extra_outputs(vga-test)



# Known-good solid green test (PWM sync), for checking the monitor/wiring
add_executable(vga-green vga-test.c)
target_link_libraries(vga-green pico_stdlib hardware_pwm hardware_irq)
pico_add_extra_outputs(vga-green)
