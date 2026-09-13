# DroneCAN message whitelist (DSDL full names) for the shared generated code: the union of
# every message the firmwares use. Adding one is: add the name here, run a firmware's
# `dronecan_regen` target, then use the generated code from the firmware that needs it
# (`App/Src/msg_*.c`) and register its handler via dronecan_set_app_handler_lookup() if it
# receives anything.
#
# The generator resolves compound field dependencies automatically.

set(DRONECAN_MESSAGES
    ${DRONECAN_CORE_MESSAGES}
    uavcan.equipment.air_data.IndicatedAirspeed
    uavcan.equipment.air_data.StaticPressure
)
