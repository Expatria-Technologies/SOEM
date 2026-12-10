# This software is dual-licensed under GPLv3 and a commercial
# license. See the file LICENSE.md distributed with this software for
# full license information.

# Raspberry Pi RP2350 (Pico SDK, bare metal) with pico-raw-rmii-link as MAC.
#
# Pico SDK sets CMAKE_SYSTEM_NAME to PICO. Add SOEM from a Pico SDK project
# after pico_sdk_init() and after the pico_rmii_link target exists, e.g.
#   include(pico-raw-rmii-link/pico_rmii_link.cmake)
#   add_subdirectory(SOEM soem)
# See ports/uflexicat/CMakeLists.txt.
#
# soem links only the *_headers variants of the SDK libraries so their
# sources are compiled once, into the executable that links the real ones.

if (NOT TARGET pico_rmii_link)
  message(FATAL_ERROR "SOEM PICO port: include pico_rmii_link.cmake before adding SOEM")
endif()

target_sources(soem PRIVATE
  osal/pico/osal.c
  osal/pico/osal_defs.h
  oshw/pico/oshw.c
  oshw/pico/oshw.h
  oshw/pico/nicdrv.c
  oshw/pico/nicdrv.h
)

target_include_directories(soem PUBLIC
  $<BUILD_INTERFACE:${SOEM_SOURCE_DIR}/osal/pico>
  $<BUILD_INTERFACE:${SOEM_SOURCE_DIR}/oshw/pico>
  $<INSTALL_INTERFACE:include/soem>
)

# rmii-link headers only (its sources go into the executable)
get_target_property(_rmii_inc pico_rmii_link INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(soem PRIVATE ${_rmii_inc})

# BUILD_INTERFACE: SOEM's install(EXPORT) cannot export SDK targets
target_link_libraries(soem PUBLIC
  $<BUILD_INTERFACE:pico_stdlib_headers>
  $<BUILD_INTERFACE:pico_sync_headers>
  $<BUILD_INTERFACE:pico_time_headers>
  $<BUILD_INTERFACE:pico_multicore_headers>
  $<BUILD_INTERFACE:hardware_pio_headers>
  $<BUILD_INTERFACE:hardware_vreg_headers>
)

# soem doesn't link pico_standard_link, so it misses the SDK's per-function
# sections; without them --gc-sections can't drop unused SOEM code/tables.
target_compile_options(soem PRIVATE
  -ffunction-sections
  -fdata-sections
  -Wall
  -Wextra
  -Wno-unused-parameter
)

install(FILES
  osal/pico/osal_defs.h
  oshw/pico/nicdrv.h
  DESTINATION include/soem
)
