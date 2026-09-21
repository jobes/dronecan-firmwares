#pragma once

/* Per firmware configuration. DRONECAN_CONFIG_HEADER is set by the build and included
 * first, so a firmware overrides any of the defaults below without touching this file. */
#ifdef DRONECAN_CONFIG_HEADER
#include DRONECAN_CONFIG_HEADER
#endif

/* Node identity. 0 = unset: the node starts anonymous and stays silent until the DNA
 * server hands it an ID, see dronecan_set_node_id(). */
#ifndef DRONECAN_NODE_ID
#define DRONECAN_NODE_ID 42
#endif

#ifndef DRONECAN_NODE_NAME
#define DRONECAN_NODE_NAME "com.example.dronecan_node"
#endif

#ifndef DRONECAN_SW_VERSION_MAJOR
#define DRONECAN_SW_VERSION_MAJOR 0
#endif
#ifndef DRONECAN_SW_VERSION_MINOR
#define DRONECAN_SW_VERSION_MINOR 1
#endif
#ifndef DRONECAN_HW_VERSION_MAJOR
#define DRONECAN_HW_VERSION_MAJOR 1
#endif
#ifndef DRONECAN_HW_VERSION_MINOR
#define DRONECAN_HW_VERSION_MINOR 0
#endif

/* 4096 B / 128 B per block (CAN FD) = 32 blocks. A classic GetNodeInfo response
 * is ~10 frames, and every queued frame occupies one block. */
#ifndef DRONECAN_MEM_POOL_SIZE
#define DRONECAN_MEM_POOL_SIZE 4096
#endif
#ifndef DRONECAN_RX_RING_FRAMES
#define DRONECAN_RX_RING_FRAMES 32
#endif

/* Watchdog reload period. Must cover the longest legitimate stall of the main loop with
 * margin to spare, and nothing in the firmware stalls today: a dronecan_spin_once() pass is
 * burst limited, the periodic tasks only publish and no driver blocks (the sensor reads are
 * stubs, nothing erases flash), so a few milliseconds is the worst case. 500 ms is 4000
 * ticks at divider 4, the shortest step of the IWDG divider chain, and far below the
 * 32768 ms the 12 bit reload can reach. Raise it before adding blocking work: a 64 KB bank
 * erase is ~1.7 s, which is what the previous 4000 ms was sized for. */
#ifndef DRONECAN_WATCHDOG_TIMEOUT_MS
#define DRONECAN_WATCHDOG_TIMEOUT_MS 500
#endif

/* Microseconds. Spec 4.1 (Timing) recommends aborting a transfer that cannot complete
 * within one second, so the deadline follows the standard. */
#ifndef DRONECAN_TX_DEADLINE_US
#define DRONECAN_TX_DEADLINE_US 1000000
#endif
#ifndef DRONECAN_CLEANUP_INTERVAL_US
#define DRONECAN_CLEANUP_INTERVAL_US 100000
#endif
#ifndef DRONECAN_STATUS_PERIOD_US
#define DRONECAN_STATUS_PERIOD_US 1000000
#endif
#ifndef DRONECAN_RESTART_DELAY_US
#define DRONECAN_RESTART_DELAY_US 100000
#endif

/* Work limits per dronecan_spin_once() call. */
#ifndef DRONECAN_RX_BURST
#define DRONECAN_RX_BURST 16
#endif
#ifndef DRONECAN_TX_BURST
#define DRONECAN_TX_BURST 8
#endif

/* Periodic tasks a firmware may add with dronecan_add_task(). Slot 0 is the built in
 * NodeStatus publish, so this is the number of extra tasks. 16 B of RAM per slot. */
#ifndef DRONECAN_MAX_APP_TASKS
#define DRONECAN_MAX_APP_TASKS 4
#endif

/* Outstanding client requests (dronecan_client_expect_response()): each one is matched by its
 * data type id and the node it was sent to. The update needs one, a node that polls other nodes
 * needs one per node it asks. 16 B of RAM per slot. */
#ifndef DRONECAN_MAX_CLIENT_REQUESTS
#define DRONECAN_MAX_CLIENT_REQUESTS 2
#endif

/* uavcan.protocol.param.GetSet and ExecuteOpcode over the firmware's table
 * (dronecan_params.h). Off keeps both services, their codecs and the registry out of the
 * image; the node then answers neither service. */
#ifndef DRONECAN_PARAMS
#define DRONECAN_PARAMS 1
#endif

/* uavcan.protocol.file.BeginFirmwareUpdate plus the file.Read client that downloads the image
 * into the other bank (dronecan_ota.h). Off keeps the service, the client, both codecs and
 * the whole update state machine out of the image; the node then ignores an update request and
 * the bootloader finds nothing to install. */
#ifndef DRONECAN_OTA
#define DRONECAN_OTA 1
#endif

/* Longest image_file_remote_path an update request may carry, i.e. the .bss buffer the path is
 * kept in while the download runs. The DSDL allows 200 bytes, and a node that accepts more
 * would be asking for a path it cannot echo back. */
#ifndef DRONECAN_OTA_PATH_MAX
#define DRONECAN_OTA_PATH_MAX 200
#endif

/* One file.Read request is a service, i.e. a lost one is never retransmitted by the transport:
 * the node has to ask again. 1 s is the single transfer deadline of the standard
 * (DRONECAN_TX_DEADLINE_US), and a few attempts cover a busy bus without turning a node that
 * lost its server into a node that retries forever. */
#ifndef DRONECAN_OTA_REQUEST_TIMEOUT_US
#define DRONECAN_OTA_REQUEST_TIMEOUT_US 1000000
#endif
#ifndef DRONECAN_OTA_REQUEST_ATTEMPTS
#define DRONECAN_OTA_REQUEST_ATTEMPTS 5
#endif

/* How long an installed image has to prove itself (dronecan_ota.h). It confirms by getting its
 * node ID from the allocator or by hearing a NodeStatus of another node, and the whole point is
 * to replace an image that cannot do either with the one it replaced. Both take well under a
 * second on a working bus, so this is a generous budget, not a wait for anything. An image that
 * keeps resetting before it confirms is rolled back by the bootloader instead
 * (DRONECAN_OTA_BOOT_ATTEMPTS), independently of this deadline. */
#ifndef DRONECAN_OTA_CONFIRM_TIMEOUT_US
#define DRONECAN_OTA_CONFIRM_TIMEOUT_US 10000000
#endif

/* Runtime switch, see dronecan_set_canfd(). It cannot turn on what the build has
 * compiled out: CANARD_ENABLE_CANFD is a per firmware capability. */
#ifndef DRONECAN_CANFD_DEFAULT
#define DRONECAN_CANFD_DEFAULT 0
#endif
#if defined(CANARD_ENABLE_CANFD) && !CANARD_ENABLE_CANFD && DRONECAN_CANFD_DEFAULT
#error "DRONECAN_CANFD_DEFAULT is 1 but this build has CANARD_ENABLE_CANFD=0"
#endif

/* CAN FD data phase bit rate in bit/s, see dronecan_set_canfd_data_bitrate(). 0 (the default)
 * sends the data phase at the arbitration rate, i.e. without bit rate switching. */
#ifndef DRONECAN_CANFD_DATA_BITRATE_DEFAULT
#define DRONECAN_CANFD_DATA_BITRATE_DEFAULT 0U
#endif
#if DRONECAN_CANFD_DATA_BITRATE_DEFAULT > 16000000U
#error "DRONECAN_CANFD_DATA_BITRATE_DEFAULT looks like a data phase bit rate in bit/s"
#endif
#if defined(CANARD_ENABLE_CANFD) && !CANARD_ENABLE_CANFD && (DRONECAN_CANFD_DATA_BITRATE_DEFAULT != 0U)
#error "DRONECAN_CANFD_DATA_BITRATE_DEFAULT is set but this build has CANARD_ENABLE_CANFD=0"
#endif

/* Detection of the arbitration bit rate (dronecan_can_bitrate.h). A node that has no node id
 * yet sweeps the candidates below until the bus proves one of them - a frame was received, or a
 * frame the node sent was acknowledged - and remembers the rate that worked. Off keeps the
 * module and its parameter out of the image and the node then runs at the rate its port was
 * initialized with. A node with a fixed node id is a manual node, so the module is compiled out
 * there as well. Only the arbitration phase is detected: the CAN FD data phase bit rate stays
 * where dronecan_set_canfd_data_bitrate() puts it. */
#ifndef DRONECAN_CAN_BITRATE_AUTO
#define DRONECAN_CAN_BITRATE_AUTO 1
#endif

/* In kbit/s: what the parameter of the module reports before the first sweep, what the FDCAN
 * init of this board programs, and the first rate a sweep falls back on. */
#ifndef DRONECAN_CAN_BITRATE_DEFAULT_KBPS
#define DRONECAN_CAN_BITRATE_DEFAULT_KBPS 1000
#endif

/* The rates a sweep tries, in kbit/s, in this order. DroneCAN runs at 1 Mbit/s; the slower ones
 * are what a bus a node was moved onto may be wired for. Duplicates of the default are skipped,
 * and a rate the controller's clock cannot generate exactly is skipped by the port. */
#ifndef DRONECAN_CAN_BITRATE_CANDIDATES_KBPS
#define DRONECAN_CAN_BITRATE_CANDIDATES_KBPS {1000, 500, 250, 125}
#endif

/* Microseconds one candidate is given before the sweep moves on. The DNA client asks for a node
 * id every 600..1000 ms (uavcan.protocol.dynamic_node_id.Allocation), so a window longer than
 * one request period guarantees that at least one request went out at that rate and could be
 * answered: an answer received, or a request acknowledged, ends the sweep at once. */
#ifndef DRONECAN_CAN_BITRATE_ATTEMPT_US
#define DRONECAN_CAN_BITRATE_ATTEMPT_US 1200000
#endif

/* Microseconds to wait for the node id after the rate was proven before writing it to the store.
 * The write blocks the main loop (a flash page erase), so it must not land in the middle of an
 * allocation that is still running. A node that only heard other nodes has none in flight and
 * waits this long for nothing. */
#ifndef DRONECAN_CAN_BITRATE_SAVE_DELAY_US
#define DRONECAN_CAN_BITRATE_SAVE_DELAY_US 3000000
#endif

/* Microseconds between two samples of the transport counters that decide whether a rate is the
 * bus. They only grow, so the sample rate decides how late the answer is noticed, not whether it
 * is noticed; sampling per main loop pass would copy the statistics for nothing. */
#ifndef DRONECAN_CAN_BITRATE_SAMPLE_US
#define DRONECAN_CAN_BITRATE_SAMPLE_US 20000
#endif

#if DRONECAN_NODE_ID < 0 || DRONECAN_NODE_ID > 127
#error "DRONECAN_NODE_ID must be 0 (unset, DNA) or in range 1..127"
#endif

/* Derived from the node id, not overridable on its own: an unset ID starts the node anonymous
 * and makes it an allocatee, which is also what compiles the DNA client in. */
#define DRONECAN_DNA (DRONECAN_NODE_ID == 0)

#if DRONECAN_RX_RING_FRAMES < 2 || (DRONECAN_RX_RING_FRAMES & (DRONECAN_RX_RING_FRAMES - 1)) != 0
#error "DRONECAN_RX_RING_FRAMES must be a power of two >= 2"
#endif
