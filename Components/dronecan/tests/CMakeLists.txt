cmake_minimum_required(VERSION 3.22)
project(dronecan_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

enable_testing()

set(DRONECAN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
get_filename_component(REPO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../.. ABSOLUTE)

# Same libcanard options as the firmware.
add_library(canard_host STATIC ${REPO_DIR}/Thirdparty/libcanard/canard.c)
target_include_directories(canard_host PUBLIC ${REPO_DIR}/Thirdparty/libcanard)
target_compile_definitions(canard_host PUBLIC
    CANARD_ENABLE_CANFD=1
    CANARD_ENABLE_DEADLINE=1
    CANARD_ENABLE_TAO_OPTION=1
    CANARD_MULTI_IFACE=0)

file(GLOB DRONECAN_MSG_SOURCES ${REPO_DIR}/Thirdparty/dronecan_msgs/src/*.c)
add_library(dronecan_msgs_host STATIC ${DRONECAN_MSG_SOURCES})
target_include_directories(dronecan_msgs_host PUBLIC ${REPO_DIR}/Thirdparty/dronecan_msgs/include)
target_link_libraries(dronecan_msgs_host PUBLIC canard_host)

include(${DRONECAN_DIR}/dronecan_sources.cmake)

add_library(dronecan_test STATIC
    ${DRONECAN_CORE_SOURCES}
    fake_port.c
    unity/unity.c)
target_include_directories(dronecan_test PUBLIC
    ${DRONECAN_DIR}/include
    ${DRONECAN_DIR}/port # dronecan_iwdg.h is HAL free on purpose, the timing is tested here
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/unity)
target_link_libraries(dronecan_test PUBLIC canard_host dronecan_msgs_host)

foreach(test_name dispatch heartbeat services flash_layout iwdg)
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
target_compile_definitions(test_node_id PRIVATE DRONECAN_NODE_ID=0)
target_include_directories(test_node_id PRIVATE
    ${DRONECAN_DIR}/include
    ${DRONECAN_DIR}/port
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/unity)
target_link_libraries(test_node_id PRIVATE canard_host dronecan_msgs_host)
add_test(NAME node_id COMMAND test_node_id)
