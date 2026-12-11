# Factory Control Unit firmware on rto5s (GCC 16, C++26): STM32H563 (hardware revisions 1/2),
# STM32H743 (revision 3).
#
#   cmake --preset rev3             (or rev1, rev2; rev1-debug, rev2-debug, rev3-debug)
#   cmake --build --preset rev3
#
# Each board revision has its HAL in src/hal/<revision> (the preset's revision = the directory
# name, FCU_HAL): mcu.h, pins.hpp, peripherals.hpp, its own sources, and hal.cmake, which sets
# the chip and rto5s's board revision before project() - the toolchain's CPU flags follow it.
#
# The builder (builder/, docs/build-process.md) provides what the firmware embeds:
#   build/assets/   certificates and keys of the board (device_https_*, device_certificate.der,
#                   device_key.der, root_ca.der), the web app (index.html.br)
#   generated/ device identity (device_ids.hh), register map (register_map*.hpp),
#                   WebSocket protocol (ws_protocol.hh), version and git constants
cmake_minimum_required(VERSION 3.28)

set(FCU_HAL "" CACHE STRING "Board revision: its HAL is src/hal/<FCU_HAL> (set by the CMake preset)")
if(NOT EXISTS ${CMAKE_SOURCE_DIR}/src/hal/${FCU_HAL}/hal.cmake)
    message(FATAL_ERROR "FCU_HAL '${FCU_HAL}': no src/hal/${FCU_HAL}/hal.cmake - configure with a preset (cmake --list-presets)")
endif()
include(${CMAKE_SOURCE_DIR}/src/hal/${FCU_HAL}/hal.cmake)  # RTOS_CHIP, RTOS_FCU_REVISION, FCU_HAL_SOURCES

project(firmware_factory_control_unit LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Link-time optimisation for the release builds (MinSizeRel, also rto5s and wolfSSL): about 40 KB less flash.
# Symbols used only from inline assembly are marked [[gnu::used]] in rto5s, or LTO would drop them.
# -DFCU_LTO=OFF: without, e.g. for a size analysis per object file from the map.
option(FCU_LTO "link-time optimisation in the release builds" ON)
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL ${FCU_LTO})

set(RTOS_SSH OFF)  # no SSH log terminal: wolfSSL without Ed25519/SHA-512
add_subdirectory(rto5s)  # rtos_kernel, rtos_tls, rtos_opcua, rtos_bacnet, rtos_littlefs, rtos_board_fcu

set(FCU_ASSETS ${CMAKE_SOURCE_DIR}/build/assets)
set(FCU_GENERATED ${CMAKE_SOURCE_DIR}/generated)
if(NOT EXISTS ${FCU_GENERATED}/device_credentials.hh)
    message(FATAL_ERROR "generated/device_credentials.hh missing: run the builder (dotnet run --project builder -- GenerateWebCredentials)")
endif()
# The identity this build is made for, next to the firmware: generated/ belongs to the board the builder
# ran for last, the Renode tools start an .elf with its own identity (tools/fcu_identity.py)
configure_file(${FCU_GENERATED}/device-ids.json ${CMAKE_BINARY_DIR}/device-ids.json COPYONLY)
foreach(f device_https_certificate.der device_https_key.der device_certificate.der device_key.der root_ca.der
          index.html.br)
    if(NOT EXISTS ${FCU_ASSETS}/${f})
        message(FATAL_ERROR "build/assets/${f} missing: run the builder first (dotnet run --project builder -- PipelineLazy)")
    endif()
endforeach()

# The common sources (src/features/<module>/: the function modules); of src/hal and of the modules
# that only some revisions have (src/features/malibotti, src/features/display) only what the revision's
# hal.cmake lists.
file(GLOB_RECURSE FCU_SOURCES CONFIGURE_DEPENDS src/*.cpp)
list(FILTER FCU_SOURCES EXCLUDE REGEX "/src/(hal|features/malibotti|features/display)/")
# -DFCU_DEVICE_SIMULATORS=OFF: without the simulated devices FU-20, WT-40 and IO-Link sensor (src/build_options.hpp);
# the web app for it is built with FCU_DEVICE_SIMULATORS=0 as well (web/vite.config.ts).
option(FCU_DEVICE_SIMULATORS "the simulated devices FU-20, WT-40 and IO-Link sensor" ON)
if(NOT FCU_DEVICE_SIMULATORS)
    list(FILTER FCU_SOURCES EXCLUDE REGEX "/src/features/(fu20|weighing|iolink_sensor)/")
endif()
list(APPEND FCU_SOURCES ${FCU_HAL_SOURCES})
message(STATUS "FCU board revision ${FCU_HAL}: ${RTOS_CHIP}, rto5s board revision ${RTOS_FCU_REVISION}")

# The last 256 KB of the flash (0x081C0000, both chips) hold the PLC's program slots
# (src/plc.cpp, docs/plc-iec61131.md 4.5), the two sectors below them the web accounts (src/auth.cpp:
# 2 x 8 KB on the STM32H563, 2 x 128 KB on the STM32H743), the two below those the settings
# (src/settings_store.hpp: MQTT, FU-20 parameters); all of it stays outside the image. A HAL
# that keeps more flash for data moves the image's end down (FCU_FLASH_DATA_START: the NUCLEO-H563ZI's
# flash volume).
if(NOT DEFINED FCU_FLASH_DATA_START)
    set(FCU_FLASH_DATA_START 0x08140000)
endif()
rtos_add_firmware(firmware_factory_control_unit
    SOURCES ${FCU_SOURCES}
    LIBRARIES rtos_board_fcu rtos_tls rtos_opcua rtos_bacnet rtos_plc
    FLASH_DATA_START ${FCU_FLASH_DATA_START})
target_include_directories(firmware_factory_control_unit PRIVATE src src/features src/hal/${FCU_HAL} ${FCU_GENERATED})
target_compile_options(firmware_factory_control_unit PRIVATE -Wall -Wextra -Werror --embed-dir=${FCU_ASSETS})
target_compile_definitions(firmware_factory_control_unit PRIVATE FCU_DEVICE_SIMULATORS=$<BOOL:${FCU_DEVICE_SIMULATORS}>)
# network.cpp checks the OPC UA address space at compile time (static_assert AllReferencesResolve:
# every reference against every node, nodes x references). With the FU-20 (300..) and WT-40 (400..)
# blocks this needs more than GCC's default 2^25 constexpr operations (fails as "non-constant
# condition for static assertion", without a note); 2^26 is enough, 2^27 leaves room for the
# IO-Link block (500..).
set_source_files_properties(src/network.cpp PROPERTIES COMPILE_OPTIONS -fconstexpr-ops-limit=134217728)
