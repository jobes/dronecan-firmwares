set(DRONECAN_DIR ${CMAKE_CURRENT_SOURCE_DIR})
include(${DRONECAN_DIR}/dronecan_sources.cmake)

add_library(dronecan_core STATIC ${DRONECAN_CORE_SOURCES})
target_include_directories(dronecan_core PUBLIC ${DRONECAN_DIR}/include)
target_link_libraries(dronecan_core PUBLIC canard dronecan_msgs)

# MCU port. The HAL stays here so dronecan_core remains host testable.
add_library(dronecan STATIC port/dronecan_port_stm32_fdcan.c)
target_include_directories(dronecan PUBLIC port)
target_link_libraries(dronecan PUBLIC dronecan_core stm32cubemx)

execute_process(COMMAND git rev-parse --short=7 HEAD
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE DRONECAN_VCS_STRING
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(DRONECAN_VCS_STRING MATCHES "^[0-9a-fA-F]+$")
    math(EXPR DRONECAN_VCS_COMMIT "0x${DRONECAN_VCS_STRING}" OUTPUT_FORMAT DECIMAL)
    target_compile_definitions(dronecan_core PUBLIC "DRONECAN_VCS_COMMIT=${DRONECAN_VCS_COMMIT}u")
endif()
