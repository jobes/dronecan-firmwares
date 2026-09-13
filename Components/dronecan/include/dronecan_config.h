#pragma once

/* Node identity: a Header. Optionally overridden with -DDRONECAN_NODE_ID=<0..127>.
 * 0 = unset: the node starts anonymous and stays silent until the DNA server hands it an
 * ID, see dronecan_set_node_id(). */
#ifndef DRONECAN_NODE_ID
#define DRONECAN_NODE_ID 42
#endif

#define DRONECAN_NODE_NAME "com.example.dronecan_node"

#define DRONECAN_SW_VERSION_MAJOR 0
#define DRONECAN_SW_VERSION_MINOR 1
#define DRONECAN_HW_VERSION_MAJOR 1
#define DRONECAN_HW_VERSION_MINOR 0

/* 4096 B / 128 B per block (CAN FD) = 32 blocks. A classic GetNodeInfo response
 * is ~10 frames, and every queued frame occupies one block. */
#define DRONECAN_MEM_POOL_SIZE 4096
#define DRONECAN_RX_RING_FRAMES 32

/* Watchdog reload period. Must cover the longest legitimate stall of the main loop
 * (flash erase/program, blocking sensor transfers) with margin to spare: a 64 KB bank
 * erase is ~1.7 s, which 2 s would only cover until the LSI spread is taken into account.
 * 4000 ms is 4000 ticks at divider 32, an exact step of the IWDG divider chain, and far
 * below the 32768 ms the 12 bit reload can reach. */
#define DRONECAN_WATCHDOG_TIMEOUT_MS 4000

/* Microseconds. Spec 4.1 (Timing) recommends aborting a transfer that cannot complete
 * within one second, so the deadline follows the standard. */
#define DRONECAN_TX_DEADLINE_US 1000000
#define DRONECAN_CLEANUP_INTERVAL_US 100000
#define DRONECAN_STATUS_PERIOD_US 1000000
#define DRONECAN_RESTART_DELAY_US 100000

/* Work limits per dronecan_spin_once() call. */
#define DRONECAN_RX_BURST 16
#define DRONECAN_TX_BURST 8

/* Runtime switch, see dronecan_set_canfd(). */
#define DRONECAN_CANFD_DEFAULT 0

#if DRONECAN_NODE_ID < 0 || DRONECAN_NODE_ID > 127
#error "DRONECAN_NODE_ID must be 0 (unset, DNA) or in range 1..127"
#endif

#if DRONECAN_RX_RING_FRAMES < 2 || (DRONECAN_RX_RING_FRAMES & (DRONECAN_RX_RING_FRAMES - 1)) != 0
#error "DRONECAN_RX_RING_FRAMES must be a power of two >= 2"
#endif
