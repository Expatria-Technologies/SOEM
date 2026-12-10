# uFlexiCAT EtherCAT MainDevice coprocessor: SOEM on RP2350 + PIO RMII.
#
#   git submodule update --init ports/uflexicat/lib/pico-raw-rmii-link
#   cmake -S ports/uflexicat -B build/uflexicat -G Ninja -DPICO_SDK_PATH=/path/to/pico-sdk
#
# VS Code: open THIS folder (ports/uflexicat), not the SOEM root, and use the
# Raspberry Pi Pico extension's "Import Project". The block below lets the
# extension supply the SDK 2.3.1, toolchain 14.2 and its own CMake (>= 3.28).
#   ninja -C build/uflexicat
#
# Pico SDK 2.1+ (tested with 2.2.0 and 2.3.1). PICO_BOARD defaults to pico2 (RP2350A);
# set -DPICO_BOARD=... for an RP2354 board file once one exists.

cmake_minimum_required(VERSION 3.28)   # SOEM itself requires 3.28

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")
# copy_to_ram builds a boot_stage2 executable whose .dis step looks for picotool
# in its own scope; on Windows that can miss the VS Code extension's picotool
# and try to compile picotool from source (no host compiler). The coprocessor
# disassembly annotation is all we lose.
set(PICO_NO_COPRO_DIS 1)
include(pico_sdk_import.cmake)

project(ufc_console C CXX ASM)   # named after the main app so the Pico extension finds it
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

# --- pico-raw-rmii-link (submodule by default) ---
set(PICO_RMII_LINK_PATH ${CMAKE_CURRENT_LIST_DIR}/lib/pico-raw-rmii-link
    CACHE PATH "Path to pico-raw-rmii-link")
if (NOT EXISTS ${PICO_RMII_LINK_PATH}/pico_rmii_link.cmake)
  message(FATAL_ERROR "pico-raw-rmii-link not found at ${PICO_RMII_LINK_PATH}. "
                      "Run: git submodule update --init ports/uflexicat/lib/pico-raw-rmii-link")
endif()
include(${PICO_RMII_LINK_PATH}/pico_rmii_link.cmake)

# --- SOEM, sized for a small MCU (set before add_subdirectory) ---
set(EC_MAXSLAVE 32 CACHE STRING "max. number of slaves in array")
set(EC_MAXBUF 16 CACHE STRING "number of frame buffers per channel")
set(EC_MBXPOOLSIZE 8 CACHE STRING "number of mailboxes in pool")
set(EC_MAXODLIST 512 CACHE STRING "max entries in Object Description list")
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../.. soem)

# --- shared board + cyclic engine ---
add_library(ufc_common INTERFACE)
target_sources(ufc_common INTERFACE
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_board.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_cycle.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_lbtest.c
)

# Shell-driven firmware modules (core 0 shell, core 1 EtherCAT)
add_library(ufc_console_lib INTERFACE)
target_sources(ufc_console_lib INTERFACE
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_shell.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_param.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_ec.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_phy_cmds.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_sys_cmds.c
  ${CMAKE_CURRENT_LIST_DIR}/common/ufc_i2c.c
)
target_link_libraries(ufc_console_lib INTERFACE ufc_common hardware_watchdog pico_bootrom
                      hardware_i2c pico_i2c_slave)
# I2C target address on the FlexiHAL's shared bus (FlexiGPIO expander + EEPROM)
set(UFC_I2C_ADDR 0x2A CACHE STRING "7-bit I2C address of the daughtercard")
target_compile_definitions(ufc_console_lib INTERFACE UFC_I2C_ADDR=${UFC_I2C_ADDR})
target_include_directories(ufc_common INTERFACE ${CMAKE_CURRENT_LIST_DIR}/common)
target_link_libraries(ufc_common INTERFACE
  soem
  pico_rmii_link
  pico_stdlib
  pico_multicore
  hardware_pio
  hardware_dma
  hardware_vreg
  hardware_clocks
)

option(UFC_RUN_FROM_FLASH "Execute in place from flash instead of copying the image to SRAM" OFF)

function(ufc_app name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} ufc_common)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wno-unused-parameter)
  pico_enable_stdio_usb(${name} 1)
  pico_enable_stdio_uart(${name} 0)
  # Run entirely from SRAM: the boot code copies the image out of flash, so
  # XIP cache misses can't stall the cycle loop. ~150 KB code + ~110 KB data
  # fits in the RP2350's 520 KB. Set UFC_RUN_FROM_FLASH=ON to go back to XIP.
  if (NOT UFC_RUN_FROM_FLASH)
    pico_set_binary_type(${name} copy_to_ram)
  endif()
  pico_add_extra_outputs(${name})
endfunction()

ufc_app(ufc_console apps/console/main.c)
target_link_libraries(ufc_console ufc_console_lib)

# Scripted bring-up apps; the console covers the same tests interactively.
option(UFC_BUILD_BRINGUP_APPS "Also build ufc_phy_loopback, ufc_slaveinfo, ufc_dc_sync_test" OFF)
if (UFC_BUILD_BRINGUP_APPS)
  ufc_app(ufc_phy_loopback apps/phy_loopback/main.c)
  ufc_app(ufc_slaveinfo    apps/slaveinfo/main.c ${CMAKE_CURRENT_LIST_DIR}/../../samples/slaveinfo/slaveinfo.c)
  set_source_files_properties(${CMAKE_CURRENT_LIST_DIR}/../../samples/slaveinfo/slaveinfo.c
    PROPERTIES COMPILE_DEFINITIONS "main=soem_slaveinfo_main"
               COMPILE_OPTIONS "-Wno-format;-Wno-unused-variable;-Wno-sign-compare")
  ufc_app(ufc_dc_sync_test apps/dc_sync_test/main.c)
endif()
