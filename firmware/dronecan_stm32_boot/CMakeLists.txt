cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# The directory name is the single source of truth, like it is for a firmware.
get_filename_component(FW_NAME ${CMAKE_CURRENT_LIST_DIR} NAME)
set(CMAKE_PROJECT_NAME ${FW_NAME})
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${FW_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

# Not a DroneCAN node: the bootloader copies images and starts the application. It is built from
# the two flash side files of the update component - the record format and the boot decision -
# and nothing else from it, so canard, the generated messages and the whole stack stay out.
set(DRONECAN_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)
set(DRONECAN_COMPONENT_DIR ${DRONECAN_ROOT}/components/dronecan)
set(DRONECAN_BOOTLOADER ON)

# The board this bootloader is built for, and the flash map it brings: the map is what the
# bootloader applies (it is the same one the application of this board runs from).
set(BOARD_DIR ${DRONECAN_ROOT}/board/stm32g0b1)
set(DRONECAN_FLASH_LAYOUT_HEADER "dronecan_flash_layout.h")

add_executable(${FW_NAME})

add_subdirectory(${BOARD_DIR} board)

file(GLOB BOOT_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/Boot/Src/*.c)

target_sources(${FW_NAME} PRIVATE
    ${BOOT_SOURCES}
    ${DRONECAN_COMPONENT_DIR}/boot/dronecan_ota_boot.c
    ${DRONECAN_COMPONENT_DIR}/src/dronecan_ota_record.c
    ${DRONECAN_COMPONENT_DIR}/src/dronecan_crc64.c)

# include/ for the update record and the watchdog timing math, boot/ for the boot decision (the
# half of the component only a bootloader compiles), port/ for the shared HAL flash helpers
# (dronecan_flash_stm32.h), which include the board's flash map.
target_include_directories(${FW_NAME} PRIVATE
    ${DRONECAN_COMPONENT_DIR}/include
    ${DRONECAN_COMPONENT_DIR}/boot
    ${DRONECAN_COMPONENT_DIR}/port
    ${BOARD_DIR}/board)
target_compile_definitions(${FW_NAME} PRIVATE
    DRONECAN_FLASH_LAYOUT_HEADER="dronecan_flash_layout.h")
