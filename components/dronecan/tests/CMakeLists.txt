cmake_minimum_required(VERSION 3.22)
project(dronecan_host_tests C)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

# Exercise either device density, including the full OTA/rollback suite.
set(DRONECAN_STM32_FLASH_KB 256 CACHE STRING "STM32G0B1 flash density in KB")
add_compile_definitions(DRONECAN_STM32_FLASH_KB=${DRONECAN_STM32_FLASH_KB})

enable_testing()

set(DRONECAN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
get_filename_component(DRONECAN_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../.. ABSOLUTE)

# Default to the monorepo's shared thirdparty; override to test against another checkout.
set(DRONECAN_LIBCANARD_DIR ${DRONECAN_ROOT}/thirdparty/libcanard CACHE PATH
    "libcanard sources (canard.c + canard.h)")
set(DRONECAN_MSGS_DIR ${DRONECAN_ROOT}/thirdparty/dronecan_msgs CACHE PATH
    "generated dronecan_msgs (include/ + src/)")
# The board whose flash map and board header the tests put under test; override to test another.
set(DRONECAN_BOARD_DIR ${DRONECAN_ROOT}/board/stm32g0b1/board CACHE PATH
    "board directory with dronecan_board.h and dronecan_flash_layout.h")
if(NOT EXISTS ${DRONECAN_LIBCANARD_DIR}/canard.c)
    message(FATAL_ERROR "Pass -DDRONECAN_LIBCANARD_DIR=<dir with canard.c>")
endif()
if(NOT EXISTS ${DRONECAN_MSGS_DIR}/include/dronecan_msgs.h)
    message(FATAL_ERROR "Pass -DDRONECAN_MSGS_DIR=<dir with include/dronecan_msgs.h>")
endif()

# Same libcanard options as the firmware.
add_library(canard_host STATIC ${DRONECAN_LIBCANARD_DIR}/canard.c)
target_include_directories(canard_host PUBLIC ${DRONECAN_LIBCANARD_DIR})
target_compile_definitions(canard_host PUBLIC
    CANARD_ENABLE_CANFD=1
    CANARD_ENABLE_DEADLINE=1
    CANARD_ENABLE_TAO_OPTION=1
    CANARD_MULTI_IFACE=0)

file(GLOB DRONECAN_MSG_SOURCES ${DRONECAN_MSGS_DIR}/src/*.c)
add_library(dronecan_msgs_host STATIC ${DRONECAN_MSG_SOURCES})
target_include_directories(dronecan_msgs_host PUBLIC ${DRONECAN_MSGS_DIR}/include)
target_link_libraries(dronecan_msgs_host PUBLIC canard_host)

include(${DRONECAN_DIR}/dronecan_sources.cmake)

add_library(dronecan_test STATIC
    ${DRONECAN_CORE_SOURCES}
    # The boot decision is a platform mechanism, not core: the firmware's bootloader project and
    # this test library are the only things that compile it, and that is what boot/ is for.
    ${DRONECAN_DIR}/boot/dronecan_ota_boot.c
    fake_port.c
    unity/unity.c)
target_include_directories(dronecan_test PUBLIC
    ${DRONECAN_DIR}/include
    ${DRONECAN_DIR}/boot
    ${DRONECAN_DIR}/port # dronecan_iwdg.h is HAL free on purpose, the timing is tested here
    # The flash map and the board interface: the host tests pin the STM32G0B1 board's layout.
    ${DRONECAN_BOARD_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/unity)
target_compile_definitions(dronecan_test PUBLIC
    DRONECAN_FLASH_LAYOUT_HEADER="dronecan_flash_layout.h")
target_link_libraries(dronecan_test PUBLIC canard_host dronecan_msgs_host)

foreach(test_name dispatch heartbeat services flash_layout iwdg extensions params param_store ota
                   ota_boot client fdcan can_params)
    add_executable(test_${test_name} test_${test_name}.c)
    target_link_libraries(test_${test_name} PRIVATE dronecan_test)
    add_test(NAME ${test_name} COMMAND test_${test_name})
endforeach()

# The anonymous start (node ID 0, waiting for the DNA allocator) is a compile time firmware
# configuration, so this test builds the core itself instead of linking dronecan_test.
add_executable(test_node_id
    test_node_id.c
    ${DRONECAN_CORE_SOURCES}
    fake_port.c
    unity/unity.c)
target_compile_definitions(test_node_id PRIVATE
    DRONECAN_NODE_ID=0
    DRONECAN_FLASH_LAYOUT_HEADER="dronecan_flash_layout.h")
target_include_directories(test_node_id PRIVATE
    ${DRONECAN_DIR}/include
    ${DRONECAN_DIR}/port
    ${DRONECAN_BOARD_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/unity)
target_link_libraries(test_node_id PRIVATE canard_host dronecan_msgs_host)
add_test(NAME node_id COMMAND test_node_id)

# The bit rate detection only exists for a node that has no node id yet (a fixed id is a manual
# node with a manual rate), which is a compile time firmware configuration just like the
# anonymous start above, so this test builds the core itself as well.
add_executable(test_can_bitrate
    test_can_bitrate.c
    ${DRONECAN_CORE_SOURCES}
    fake_port.c
    unity/unity.c)
target_compile_definitions(test_can_bitrate PRIVATE
    DRONECAN_NODE_ID=0
    DRONECAN_FLASH_LAYOUT_HEADER="dronecan_flash_layout.h")
target_include_directories(test_can_bitrate PRIVATE
    ${DRONECAN_DIR}/include
    ${DRONECAN_DIR}/port
    ${DRONECAN_BOARD_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/unity)
target_link_libraries(test_can_bitrate PRIVATE canard_host dronecan_msgs_host)
add_test(NAME can_bitrate COMMAND test_can_bitrate)

# IAS behavior against a fake pressure sensor, using the firmware's actual application sources.
set(IAS_APP ${DRONECAN_ROOT}/firmware/dronecan_stm32_ias/App)
add_executable(test_ias test_ias.c ${IAS_APP}/Src/app_params.c ${IAS_APP}/Src/airspeed.c)
target_include_directories(test_ias PRIVATE ${IAS_APP}/Inc)
target_link_libraries(test_ias PRIVATE dronecan_test m)
add_test(NAME ias COMMAND test_ias)
