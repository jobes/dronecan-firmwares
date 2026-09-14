#pragma once

#include <canard.h>

/* Allocatee side of uavcan.protocol.dynamic_node_id.Allocation: the request timer and the
 * stage machine that turns an anonymous node into an addressed one. Compiled in only for a
 * node whose DRONECAN_NODE_ID is unset. */
void dronecan_dna_init(void);
void dronecan_dna_spin(void);
void dronecan_dna_on_allocation(CanardInstance *ins, CanardRxTransfer *transfer);
