# Shared DroneCAN node component. Not a standalone project: the host firmware adds this
# directory and provides the `canard` and `dronecan_msgs` targets, plus `stm32cubemx` when
# it wants the STM32 port.
set(DRONECAN_DIR ${CMAKE_CURRENT_SOURCE_DIR})
include(${DRONECAN_DIR}/dronecan_sources.cmake)

add_library(dronecan_core STATIC ${DRONECAN_CORE_SOURCES})
target_include_directories(dronecan_core PUBLIC ${DRONECAN_DIR}/include)
target_link_libraries(dronecan_core PUBLIC canard dronecan_msgs)

# dronecan_set_canfd() is the runtime CAN FD switch: a node has to be able to flip it while
# it runs (debugger, service handler added later), even when no application code calls it
# yet. Nothing references it then, and --gc-sections would drop the section. -u makes the
# symbol a link root; the function is always defined, only its body is compiled out on a
# classic only build.
target_link_options(dronecan_core INTERFACE "LINKER:--undefined=dronecan_set_canfd")

# Per firmware configuration, injected as an absolute path so include order cannot shadow
# it. PUBLIC so the port and the application are compiled with the same values.
if(DRONECAN_CONFIG_HEADER)
    target_compile_definitions(dronecan_core PUBLIC
        "DRONECAN_CONFIG_HEADER=\"${DRONECAN_CONFIG_HEADER}\"")
endif()

# The board's flash map (page geometry, image regions, parameter area): the board keeps the
# header, the firmware that picks the board tells this component where it is. The macros the
# store and the update need are checked in dronecan_param_store.h and dronecan_ota_record.h.
if(DRONECAN_FLASH_LAYOUT_HEADER)
    target_compile_definitions(dronecan_core PUBLIC
        "DRONECAN_FLASH_LAYOUT_HEADER=\"${DRONECAN_FLASH_LAYOUT_HEADER}\"")
endif()
if(DRONECAN_FLASH_LAYOUT_INCLUDE_DIR)
    target_include_directories(dronecan_core PUBLIC ${DRONECAN_FLASH_LAYOUT_INCLUDE_DIR})
endif()

# The core and flash ports must agree with the board and its linker script on bank boundaries.
if(DEFINED DRONECAN_STM32_FLASH_KB)
    target_compile_definitions(dronecan_core PUBLIC
        DRONECAN_STM32_FLASH_KB=${DRONECAN_STM32_FLASH_KB})
endif()

# MCU port, one target per platform so adding a board does not touch the core. Built only
# when the host provides the HAL target, so a non STM32 host just gets the core.
#
# Another platform adds its target here the same way, guarded by a marker target its SDK
# provides (`idf::esp_partition` for an ESP-IDF build), and the firmware links that target
# instead of dronecan_port_stm32:
#   add_library(dronecan_port_esp32 STATIC port/dronecan_port_esp32_twai.c
#                                               port/dronecan_port_esp32_flash.c)
#   target_include_directories(dronecan_port_esp32 PUBLIC port)
#   target_link_libraries(dronecan_port_esp32 PUBLIC dronecan_core idf::esp_partition)
if(TARGET stm32cubemx)
    add_library(dronecan_port_stm32 STATIC
        port/dronecan_port_stm32_fdcan.c
        port/dronecan_port_stm32_flash.c
        port/dronecan_port_stm32_ota.c
        port/dronecan_port_stm32_i2c.c)
    target_include_directories(dronecan_port_stm32 PUBLIC port)
    target_link_libraries(dronecan_port_stm32 PUBLIC dronecan_core stm32cubemx)
endif()

# Reported in GetNodeInfo. Resolved against the top level project so a shared component
# still reports the firmware revision; overridable for CI builds without git.
if(NOT DEFINED DRONECAN_VCS_COMMIT)
    execute_process(COMMAND git rev-parse --short=7 HEAD
                    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
                    OUTPUT_VARIABLE DRONECAN_VCS_STRING
                    OUTPUT_STRIP_TRAILING_WHITESPACE
                    ERROR_QUIET)
    if(DRONECAN_VCS_STRING MATCHES "^[0-9a-fA-F]+$")
        math(EXPR DRONECAN_VCS_COMMIT "0x${DRONECAN_VCS_STRING}" OUTPUT_FORMAT DECIMAL)
    else()
        set(DRONECAN_VCS_COMMIT 0)
    endif()
endif()
target_compile_definitions(dronecan_core PUBLIC "DRONECAN_VCS_COMMIT=${DRONECAN_VCS_COMMIT}u")
