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
set(sdkVersion 2.3.0)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(DCM120 C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

set(DCM120_SOURCES
    DCM120.cpp
    src/app/app.cpp
    src/app/drive_controller.cpp
    src/drivers/esc_output.cpp
    src/drivers/esc_power_button_relay.cpp
    src/drivers/can_manager.cpp
    src/app/can_commands.cpp
    src/app/command_message_transport.cpp
    src/app/uds_diagnostic_server.cpp
    src/app/nvm_store.cpp
    src/drivers/nvm_flash.cpp
    src/mcp2515/mcp2515.cpp
)

add_executable(DCM120 ${DCM120_SOURCES})

# The Pico 2 board definition retains the physical flash capacity. The linker
# region excludes the final two sectors from every firmware loadable section.
set(DCM120_NVM_FLASH_OFFSET 0x003FE000)
set(DCM120_FLASH_LAYOUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/dcm120_flash_layout")
file(GENERATE OUTPUT "${DCM120_FLASH_LAYOUT_DIR}/pico_flash_region.ld"
    CONTENT "FLASH(rx) : ORIGIN = 0x10000000, LENGTH = ${DCM120_NVM_FLASH_OFFSET}\n")
pico_add_linker_script_override_path(DCM120 "${DCM120_FLASH_LAYOUT_DIR}" FILES pico_flash_region.ld)
target_compile_definitions(DCM120 PRIVATE DCM120_NVM_FLASH_OFFSET=${DCM120_NVM_FLASH_OFFSET})

# Pinned upstream C implementation; application adapters remain C++17.
add_library(dcm120_iso14229 STATIC third_party/iso14229/iso14229.c)
target_include_directories(dcm120_iso14229 SYSTEM PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}/third_party/iso14229)
target_compile_definitions(dcm120_iso14229 PUBLIC
    UDS_SYS=UDS_SYS_CUSTOM UDS_CUSTOM_MILLIS=1 UDS_TP_ISOTP_C
    UDS_AUTOSELECT_TP=0 UDS_SERVER_SEND_BUF_SIZE=4095 UDS_SERVER_RECV_BUF_SIZE=4095)
target_link_libraries(DCM120 dcm120_iso14229)

pico_set_program_name(DCM120 "DCM120")

# Read the same version tuple as the firmware; reject missing, duplicate or
# out-of-range definitions rather than silently diverging from CAN replies.
set(DCM120_CONFIG_HEADER "${CMAKE_CURRENT_LIST_DIR}/include/config/dcm120_config.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${DCM120_CONFIG_HEADER}")
foreach(versionComponent IN ITEMS MAJOR MINOR PATCH)
    file(STRINGS "${DCM120_CONFIG_HEADER}" versionDefinition
        REGEX "^[ \t]*#[ \t]*define[ \t]+DCM120_SOFTWARE_VERSION_${versionComponent}([ \t(]|$)")
    list(LENGTH versionDefinition versionDefinitionCount)
    if(NOT versionDefinitionCount EQUAL 1)
        message(FATAL_ERROR "Exactly one DCM120_SOFTWARE_VERSION_${versionComponent} definition is required")
    endif()
    if(NOT versionDefinition MATCHES "^#define DCM120_SOFTWARE_VERSION_${versionComponent} (0|[1-9][0-9]*)$")
        message(FATAL_ERROR "DCM120_SOFTWARE_VERSION_${versionComponent} must use canonical decimal syntax")
    endif()
    string(REGEX REPLACE "^#define DCM120_SOFTWARE_VERSION_${versionComponent} " ""
        versionValue "${versionDefinition}")
    if(versionValue GREATER 255)
        message(FATAL_ERROR "DCM120_SOFTWARE_VERSION_${versionComponent} must fit one unsigned byte")
    endif()
    set(DCM120_SOFTWARE_VERSION_${versionComponent} "${versionValue}")
endforeach()
set(DCM120_PROGRAM_VERSION "${DCM120_SOFTWARE_VERSION_MAJOR}.${DCM120_SOFTWARE_VERSION_MINOR}.${DCM120_SOFTWARE_VERSION_PATCH}")
pico_set_program_version(DCM120 "${DCM120_PROGRAM_VERSION}")
message(STATUS "DCM120 application version: ${DCM120_PROGRAM_VERSION}")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(DCM120 0)
pico_enable_stdio_usb(DCM120 0)

# Add the standard library to the build
target_link_libraries(DCM120
        pico_stdlib
        hardware_clocks
        hardware_gpio
        hardware_irq
        hardware_pwm
        hardware_spi
        hardware_sync
        hardware_timer
        hardware_watchdog
        hardware_flash
        pico_flash
)

# Add the standard include files to the build
target_include_directories(DCM120 PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/include
)

set(DCM120_ESC_OUTPUT_PIN 14 CACHE STRING "GPIO used for ESC PWM output")
set(DCM120_ESC_DIRECTION_PIN 13 CACHE STRING "GPIO used for ESC direction PWM output")
set(DCM120_CAN_RX_PIN 16 CACHE STRING "MCP2515 SPI MISO GPIO")
set(DCM120_CAN_CS_PIN 17 CACHE STRING "MCP2515 SPI chip-select GPIO")
set(DCM120_CAN_SCK_PIN 18 CACHE STRING "MCP2515 SPI clock GPIO")
set(DCM120_CAN_TX_PIN 19 CACHE STRING "MCP2515 SPI MOSI GPIO")
set(DCM120_CAN_INT_PIN 20 CACHE STRING "MCP2515 active-low receive interrupt GPIO")
set(DCM120_ESC_RELAY_PIN 21 CACHE STRING "ESC relay signal GPIO, exposed Pico GPIO >=20")
if(DCM120_CAN_INT_PIN STREQUAL DCM120_ESC_RELAY_PIN)
    message(FATAL_ERROR
        "MCP2515 INT and ESC relay both use GP${DCM120_CAN_INT_PIN}. "
        "CMake retains cached GPIO selections during clean builds. "
        "For the current default wiring, reconfigure this build directory with "
        "-DDCM120_CAN_INT_PIN=20 -DDCM120_ESC_RELAY_PIN=21.")
endif()
option(DCM120_ESC_RELAY_ENABLED "Enable ESC relay test commands" ON)
set(DCM120_ESC_RELAY_ACTIVE_LEVEL 1 CACHE STRING "Relay/interface active level: owner reports HIGH active")
set(DCM120_ESC_START_PRESS_US 100000 CACHE STRING "Software test START press duration us; not manufacturer timing")
set(DCM120_ESC_STOP_PRESS_US 2000000 CACHE STRING "Software test STOP press duration us; not manufacturer timing")

target_compile_definitions(DCM120 PRIVATE
    DCM120_ESC_OUTPUT_PIN=${DCM120_ESC_OUTPUT_PIN}
    DCM120_ESC_DIRECTION_PIN=${DCM120_ESC_DIRECTION_PIN}
    DCM120_CAN_RX_PIN=${DCM120_CAN_RX_PIN}
    DCM120_CAN_CS_PIN=${DCM120_CAN_CS_PIN}
    DCM120_CAN_SCK_PIN=${DCM120_CAN_SCK_PIN}
    DCM120_CAN_TX_PIN=${DCM120_CAN_TX_PIN}
    DCM120_ESC_RELAY_PIN=${DCM120_ESC_RELAY_PIN}
    DCM120_CAN_INT_PIN=${DCM120_CAN_INT_PIN}
    DCM120_ESC_RELAY_ENABLED=$<BOOL:${DCM120_ESC_RELAY_ENABLED}>
    DCM120_ESC_RELAY_ACTIVE_LEVEL=${DCM120_ESC_RELAY_ACTIVE_LEVEL}
    DCM120_ESC_START_PRESS_US=${DCM120_ESC_START_PRESS_US}
    DCM120_ESC_STOP_PRESS_US=${DCM120_ESC_STOP_PRESS_US}
)

set_source_files_properties(${DCM120_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic"
)

pico_add_extra_outputs(DCM120)

