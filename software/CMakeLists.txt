cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 14)

set(PICO_SDK_PATH "../lib/pico-sdk")
set(PICO_EXTRAS_PATH "../lib/pico-extras")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(cmake/pico_sdk_import.cmake)
include(cmake/pico_extras_import.cmake)

project(main C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

set(FIRMWARE_INCLUDES include common core drivers boot)

# Settings shared by application and bootloader
function(desk_target name linker_dir)
    pico_set_program_name(${name} ${name})
    pico_set_program_version(${name} "1.0")
    target_include_directories(${name} PRIVATE ${FIRMWARE_INCLUDES})
    target_compile_definitions(${name} PRIVATE PICO_FLASH_SIZE_BYTES=16777216
        PICO_STACK_SIZE=0x1000) # protocol frames live on the stack
    target_compile_options(${name} PRIVATE -Wall -Wextra)
    # no stdio: the only UART is the RS485 bus
    pico_enable_stdio_uart(${name} 0)
    pico_enable_stdio_usb(${name} 0)
    pico_add_linker_script_override_path(${name} ${CMAKE_CURRENT_SOURCE_DIR}/boot/${linker_dir})
    target_link_libraries(${name}
        pico_stdlib
        pico_unique_id
        hardware_dma
        hardware_flash
        hardware_irq
        hardware_uart
        hardware_watchdog
    )
    pico_add_extra_outputs(${name})
endfunction()

add_executable(app
    src/main.c
    common/proto.c
    core/control.c
    core/node.c
    core/params.c
    core/poslog.c
    drivers/adc.c
    drivers/flash.c
    drivers/motor.c
    drivers/rs485.c
    drivers/sensors.c
)
desk_target(app ld_app)
target_link_libraries(app hardware_adc hardware_i2c hardware_pwm)

add_executable(bootloader
    boot/boot_main.c
    boot/update.c
    common/proto.c
    core/params.c
    drivers/flash.c
    drivers/rs485.c
)
desk_target(bootloader ld_boot)
