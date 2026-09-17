# Shared STM32G0B1 board support, used by every firmware of this board: CubeMX output (Core,
# Drivers, startup), the HAL and the linker script. The firmware sets DRONECAN_APP_DIR and
# CMAKE_PROJECT_NAME before adding this directory; main.c only calls
# app_init_early()/app_init()/app_spin(), so it is identical for every firmware.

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

# The board's interface to the application: which port and which parameter medium this board has
# (board/dronecan_board.h). The App sources include it by that name and never mention the MCU,
# so the same App builds on another board whose CMakeLists exports its own dronecan_board.h.
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/board)

# The linker script is a board property, not a toolchain one. LINK_DEPENDS makes a relink
# happen after an edit to it: -T alone leaves ninja unaware of the file.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T${CMAKE_CURRENT_LIST_DIR}/STM32G0B1xx_FLASH.ld)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY
    LINK_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/STM32G0B1xx_FLASH.ld)
