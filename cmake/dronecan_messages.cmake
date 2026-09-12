# DroneCAN message whitelist (DSDL full names).
#
# Adding a message here is step 1 of 4:
#   1. add the name below
#   2. cmake --build --preset Debug --target dronecan_regen
#   3. add Thirdparty/dronecan_msgs/src/<msg>.c to the build (file(GLOB) picks it up)
#   4. add a case in Components/dronecan/src/dronecan_handlers.c
#
# The generator resolves compound field dependencies automatically.

set(DRONECAN_MESSAGES
    uavcan.protocol.NodeStatus
    uavcan.protocol.GetNodeInfo
    uavcan.protocol.RestartNode
    uavcan.protocol.GetTransportStats
)
