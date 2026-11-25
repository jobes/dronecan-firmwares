# Select the device density for both the application and its bootloader. Existing projects
# default to STM32G0B1CC; the RDAC emulator selects STM32G0B1CE explicitly.
if(NOT DEFINED DRONECAN_STM32_FLASH_KB)
    set(DRONECAN_STM32_FLASH_KB 256 CACHE STRING "STM32G0B1 flash density in KB (256 or 512)")
endif()
if(NOT DRONECAN_STM32_FLASH_KB MATCHES "^(256|512)$")
    message(FATAL_ERROR "DRONECAN_STM32_FLASH_KB must be 256 or 512")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    DRONECAN_STM32_FLASH_KB=${DRONECAN_STM32_FLASH_KB})

# Shared STM32G0B1 board support, used by every firmware of this board and by the bootloader:
# CubeMX output (Core, Drivers, startup), the HAL and the linker scripts. A firmware sets
# DRONECAN_APP_DIR and CMAKE_PROJECT_NAME before adding this directory; main.c only calls
# app_init_early()/app_init()/app_spin(), so it is identical for every firmware.
#
# A bootloader sets DRONECAN_BOOTLOADER instead: it wants the same startup, clock and flash HAL,
# but its own main and linker script, and no peripheral driver at all.

if(DRONECAN_BOOTLOADER)
    # Everything an update needs: startup, system clock and the flash driver. No GPIO, no CAN, no
    # I2C - the bootloader does not talk to anything.
    set(BOARD_BOOT_SOURCES
        ${CMAKE_CURRENT_LIST_DIR}/startup_stm32g0b1xx.s
        ${CMAKE_CURRENT_LIST_DIR}/Core/Src/system_stm32g0xx.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_cortex.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_rcc.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_rcc_ex.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_ll_rcc.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_flash.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_flash_ex.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_pwr.c
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Src/stm32g0xx_hal_pwr_ex.c
    )

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${BOARD_BOOT_SOURCES})
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/Core/Inc
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Inc
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32G0xx_HAL_Driver/Inc/Legacy
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Device/ST/STM32G0xx/Include
        ${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Include)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        USE_HAL_DRIVER
        STM32G0B1xx
        $<$<CONFIG:Debug>:DEBUG>)

    # The bootloader runs from the flash base, i.e. from the reset vector, and never grows past
    # the 14 KB the map gives it (board/dronecan_flash_layout.h, which the boot project passes to
    # the component as DRONECAN_FLASH_LAYOUT_HEADER). LINK_DEPENDS makes ninja relink after an
    # edit, -T alone leaves it unaware of the file.
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        -T${CMAKE_CURRENT_LIST_DIR}/STM32G0B1xx_BOOT.ld)
    set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY
        LINK_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/STM32G0B1xx_BOOT.ld)

    return()
endif()

if(NOT DRONECAN_APP_DIR)
    message(FATAL_ERROR "board/stm32g0b1: set DRONECAN_APP_DIR to the firmware's App directory")
endif()

# CubeMX generated: include dirs, HAL symbols, HAL sources and the application sources. The
# application sources are appended to ${CMAKE_PROJECT_NAME}, i.e. to the firmware executable.
# add_subdirectory (not include) so the generated file keeps its own ${CMAKE_CURRENT_SOURCE_DIR}.
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/cmake/stm32cubemx cmake/stm32cubemx)

# main.c lives here and includes "app.h", so the firmware's application headers must be
# visible to the target that compiles it.
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${DRONECAN_APP_DIR}/Inc)

# The board's interface to the application: which port, which parameter medium and which flash
# map this board has (board/dronecan_board.h, board/dronecan_flash_layout.h). The App sources
# include the header by that name and never mention the MCU, so the same App builds on another
# board whose CMakeLists exports its own files.
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/board)

# The image is linked at the OTA app region, not at the flash base, so its vector table has to
# move with it: system_stm32g0xx.c sets SCB->VTOR only with USER_VECT_TAB_ADDRESS defined, and
# the offset is where the app region starts (the board header asserts that they agree). The
# definition goes on the CubeMX interface, not on the executable: that file is compiled into the
# STM32_Drivers object library, which only sees what the interface carries.
target_compile_definitions(stm32cubemx INTERFACE
    USER_VECT_TAB_ADDRESS
    VECT_TAB_OFFSET=0x4000U)

math(EXPR DRONECAN_APP_FLASH_KB "${DRONECAN_STM32_FLASH_KB} / 2 - 16 - 16")
configure_file(${CMAKE_CURRENT_LIST_DIR}/STM32G0B1xx_FLASH.ld
    ${CMAKE_CURRENT_BINARY_DIR}/STM32G0B1xx_FLASH.ld @ONLY)

# The linker script is a board property, not a toolchain one. LINK_DEPENDS makes a relink
# happen after an edit to it: -T alone leaves ninja unaware of the file.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T${CMAKE_CURRENT_BINARY_DIR}/STM32G0B1xx_FLASH.ld)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY
    LINK_DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/STM32G0B1xx_FLASH.ld)
