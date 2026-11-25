cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Firmware identity: the directory name is the single source of truth, so the tree, the CMake
# target and the artifact always say the same thing. Copy the directory to add a firmware.
get_filename_component(FW_NAME ${CMAKE_CURRENT_LIST_DIR} NAME)
set(CMAKE_PROJECT_NAME ${FW_NAME})
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${FW_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

# A firmware is only its application: the board, the DroneCAN stack and the dependencies are
# shared and live outside this directory.
set(DRONECAN_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)
set(DRONECAN_COMPONENT_DIR ${DRONECAN_ROOT}/components/dronecan)
set(DRONECAN_APP_DIR ${CMAKE_CURRENT_LIST_DIR}/App)

# Per firmware DroneCAN configuration (node id, node name, CAN FD policy, buffers).
set(DRONECAN_CONFIG_HEADER ${DRONECAN_APP_DIR}/Inc/fw_config.h)

# The board this firmware is built for, and the flash map it brings: the component includes the
# board's layout header for the page geometry, the image regions and the parameter area.
# STM32G0B1CEU6: 512 KB flash, two 256 KB banks.
set(DRONECAN_STM32_FLASH_KB 512)
set(BOARD_DIR ${DRONECAN_ROOT}/board/stm32g0b1)
set(DRONECAN_FLASH_LAYOUT_HEADER "dronecan_flash_layout.h")
set(DRONECAN_FLASH_LAYOUT_INCLUDE_DIR ${BOARD_DIR}/board)

add_executable(${FW_NAME})

add_subdirectory(${BOARD_DIR} board)
add_subdirectory(${DRONECAN_ROOT}/thirdparty thirdparty)
add_subdirectory(${DRONECAN_COMPONENT_DIR} dronecan)

# Application sources of this firmware.
file(GLOB APP_SOURCES CONFIGURE_DEPENDS ${DRONECAN_APP_DIR}/Src/*.c)
target_sources(${FW_NAME} PRIVATE ${APP_SOURCES})

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${FW_NAME}
    dronecan_port_stm32
)
