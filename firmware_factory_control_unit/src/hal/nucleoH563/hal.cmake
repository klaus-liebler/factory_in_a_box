# NUCLEO-H563ZI as a test rig (ST's Nucleo-144 board, UM3115): STM32H563ZIT6, the chip of revision 1 in
# the LQFP144. The user LEDs LD1..LD3 show the valves, the user button B1 is light barrier 1; every other
# process value exists in the registers but touches no hardware (hw::test_rig, io.cpp).
# Included by CMakeLists.txt before project(): rto5s's board package boards/fcu as revision 0 (the
# Nucleo's Ethernet pins), the pin database of the LQFP144.
set(RTOS_CHIP stm32h563 CACHE STRING "Chip of this build tree" FORCE)
set(RTOS_FCU_REVISION 0 CACHE STRING "Factory Control Unit hardware revision" FORCE)
set(RTOS_STM32H563_PACKAGE LQFP144 CACHE STRING "STM32H563 package" FORCE)
set(FCU_HAL_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/power_delivery.cpp
    ${CMAKE_CURRENT_LIST_DIR}/flash_volume.cpp
    ${CMAKE_SOURCE_DIR}/src/features/malibotti/malibotti_absent.cpp)
# No SD slot: flash_volume.cpp is the "SD card" (a FAT volume in bank 2 from 0x08100000), so the image
# ends below it.
set(FCU_HAL_REPLACED_SOURCES src/sd_card.cpp)
set(FCU_FLASH_DATA_START 0x08100000)
