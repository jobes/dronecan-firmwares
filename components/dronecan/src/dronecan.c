#include "dronecan.h"

#include <string.h>

#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#include "dronecan_handlers.h"
#include "msgs/msg_node_status.h"
#if DRONECAN_DNA
#include "msgs/msg_dynamic_node_id_allocation.h"
#endif

static CanardInstance s_canard;
static const DroneCanPort *s_port;

static uint8_t s_pool[DRONECAN_MEM_POOL_SIZE];

/* Single producer (ISR) single consumer (main loop) ring buffer. */
static CanardCANFrame s_rx_ring[DRONECAN_RX_RING_FRAMES];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

/* One in-order core, no LDREX/STREX: a compiler barrier is enough to keep the
 * payload copy ordered against the index publish. */
#define DRONECAN_BARRIER() __asm volatile("" ::: "memory")

static DroneCanStats s_stats;
static uint64_t s_last_cleanup_us;
static uint64_t s_restart_at_us;
static bool s_canfd = DRONECAN_CANFD_DEFAULT;

typedef struct
{
    /* next_us first so the entry is 16 B: 8 (next) + 4 (period) + 4 (run). */
    uint64_t next_us;
    uint32_t period_us;
    void (*run)(void);
} DroneCanPeriodicTask;

/* Slot 0 is the mandatory NodeStatus publish, the rest belong to the firmware. Designated
 * initializers on purpose: the field order is a size optimization, not an interface. */
static DroneCanPeriodicTask s_tasks[1U + DRONECAN_MAX_APP_TASKS] = {
    {.period_us = DRONECAN_STATUS_PERIOD_US, .run = dronecan_node_status_publish},
};
static uint32_t s_task_count = 1U;

bool dronecan_add_task(uint32_t period_us, void (*run)(void))
{
    if ((run == NULL) || (period_us == 0U) || (s_task_count >= (1U + DRONECAN_MAX_APP_TASKS)))
    {
        return false;
    }
    s_tasks[s_task_count].period_us = period_us;
    s_tasks[s_task_count].next_us = 0;
    s_tasks[s_task_count].run = run;
    s_task_count++;
    return true;
}

bool dronecan_set_task_period(void (*run)(void), uint32_t period_us)
{
    if ((run == NULL) || (period_us == 0U))
    {
        return false;
    }
    for (uint32_t i = 0U; i < s_task_count; i++)
    {
        if (s_tasks[i].run == run)
        {
            /* Restart the interval from now, so a shortened period cannot fire late. */
            s_tasks[i].period_us = period_us;
            s_tasks[i].next_us = dronecan_micros() + period_us;
            return true;
        }
    }
    return false;
}

static bool rx_pop(CanardCANFrame *out)
{
    if (s_rx_head == s_rx_tail)
    {
        return false;
    }
    *out = s_rx_ring[s_rx_tail];
    DRONECAN_BARRIER();
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) & (DRONECAN_RX_RING_FRAMES - 1U));
    return true;
}

bool dronecan_node_id_is_set(void)
{
    return canardGetLocalNodeID(&s_canard) != CANARD_BROADCAST_NODE_ID;
}

bool dronecan_set_node_id(uint8_t node_id)
{
    if ((node_id < CANARD_MIN_NODE_ID) || (node_id > CANARD_MAX_NODE_ID))
    {
        return false;
    }
    if (dronecan_node_id_is_set())
    {
        return false;
    }
    canardSetLocalNodeID(&s_canard, node_id);
    /* The periodic schedule was not advanced while anonymous, so the first heartbeat
     * leaves on the next spin instead of up to one period later. */
    return true;
}

static bool should_accept(const CanardInstance *ins, uint64_t *out_signature, uint16_t data_type_id,
                          CanardTransferType transfer_type, uint8_t source_node_id)
{
    (void)source_node_id;

    /* An anonymous node owns no address: unicast traffic never reaches it (libcanard drops
     * it as WRONG_ADDRESS) and every broadcast is refused here, so no handler runs and no
     * response is built. The one exception is the allocator's Allocation transfer, which is
     * addressed to nobody and is the only way an anonymous node can learn its ID. */
    if (canardGetLocalNodeID(ins) == CANARD_BROADCAST_NODE_ID)
    {
        if ((transfer_type == CanardTransferTypeBroadcast) &&
            (data_type_id == UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID))
        {
            *out_signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
            return true;
        }
        return false;
    }

    const DroneCanHandlerEntry *entry = dronecan_handler_lookup(transfer_type, data_type_id);
    if (entry == NULL)
    {
        return false;
    }
    *out_signature = entry->signature;
    return true;
}

/* libcanard reports a negative code both for a broken transfer and for the normal "not
 * subscribed" outcome. NOT_WANTED, WRONG_ADDRESS and INCOMPATIBLE_PACKET are ordinary
 * bus traffic (other nodes, other protocols), not errors. */
static bool is_transport_error(int16_t result)
{
    switch (result)
    {
    case -CANARD_ERROR_OUT_OF_MEMORY:
    case -CANARD_ERROR_RX_MISSED_START:
    case -CANARD_ERROR_RX_WRONG_TOGGLE:
    case -CANARD_ERROR_RX_UNEXPECTED_TID:
    case -CANARD_ERROR_RX_SHORT_FRAME:
    case -CANARD_ERROR_RX_BAD_CRC:
        return true;
    default:
        return false;
    }
}

static void on_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
    const DroneCanHandlerEntry *entry =
        dronecan_handler_lookup(transfer->transfer_type, transfer->data_type_id);
    if (entry != NULL && entry->handler != NULL)
    {
        s_stats.transfers_rx++;
        entry->handler(ins, transfer);
    }
    canardReleaseRxTransferPayload(ins, transfer);
}

void dronecan_init(const DroneCanPort *port)
{
    s_port = port;

    memset(&s_stats, 0, sizeof(s_stats));
    s_rx_head = 0;
    s_rx_tail = 0;
    s_last_cleanup_us = 0;
    s_restart_at_us = 0;
    s_canfd = DRONECAN_CANFD_DEFAULT;

    for (uint32_t i = 0; i < s_task_count; i++)
    {
        s_tasks[i].next_us = 0;
    }
    /* Back to the built in slot only: the firmware registers its tasks after init, so a
     * second init (or a fresh test) does not inherit the previous ones. */
    s_task_count = 1U;

    canardInit(&s_canard, s_pool, sizeof(s_pool), on_reception, should_accept, NULL);

    if (s_port != NULL && s_port->init != NULL)
    {
        s_port->init();
    }

    /* Compile time: an unset node ID starts anonymous, the way libcanard initializes the
     * instance, and the allocatee asks the allocator for one; a fixed ID is installed here. */
#if DRONECAN_DNA
    dronecan_dna_init();
#else
    canardSetLocalNodeID(&s_canard, DRONECAN_NODE_ID);
#endif
}

void dronecan_spin_once(void)
{
    if ((s_port == NULL) || (s_port->tx == NULL))
    {
        return;
    }

    const uint64_t now = dronecan_micros();

    CanardCANFrame frame;
    for (uint8_t i = 0; (i < DRONECAN_RX_BURST) && rx_pop(&frame); i++)
    {
        s_stats.frames_rx++;
        if (is_transport_error(canardHandleRxFrame(&s_canard, &frame, now)))
        {
            s_stats.transport_errors++;
        }
    }

    /* After the received frames, so a just granted allocation is visible to both the request
     * timer and the periodic schedule below. */
#if DRONECAN_DNA
    dronecan_dna_spin();
#endif

    /* No periodic message is published before the node owns an address, and the schedule is
     * only advanced once it does, so the first heartbeat is not delayed by the time spent
     * anonymous. */
    if (dronecan_node_id_is_set())
    {
        for (uint32_t i = 0; i < s_task_count; i++)
        {
            if (now >= s_tasks[i].next_us)
            {
                s_tasks[i].next_us = now + s_tasks[i].period_us;
                s_tasks[i].run();
            }
        }
    }

    for (uint8_t i = 0; i < DRONECAN_TX_BURST; i++)
    {
        const CanardCANFrame *queued = canardPeekTxQueue(&s_canard);
        if (queued == NULL)
        {
            break;
        }

#if CANARD_ENABLE_DEADLINE
        /* Abort it here so it can be counted; cleanup would drop it silently. */
        if (now > queued->deadline_usec)
        {
            canardPopTxQueue(&s_canard);
            s_stats.tx_aborted++;
            continue;
        }
#endif

        const DroneCanTxResult result = s_port->tx(queued);
        if (result == DRONECAN_TX_OK)
        {
            canardPopTxQueue(&s_canard);
            s_stats.frames_tx_queued++;
            if (s_port->tx_status == NULL)
            {
                /* No controller queue: accepting the frame is sending it. */
                s_stats.frames_tx++;
            }
        }
        else if (result == DRONECAN_TX_BUSY)
        {
            /* The frame stays queued and is retried at the next pass. */
            s_stats.tx_busy++;
            break;
        }
        else
        {
            s_stats.tx_error++;
            break;
        }
    }

    if (s_port->tx_status != NULL)
    {
        uint32_t pending = 0U;
        s_stats.frames_tx += s_port->tx_status(&pending);
        s_stats.tx_pending = pending;
    }

    if ((now - s_last_cleanup_us) >= DRONECAN_CLEANUP_INTERVAL_US)
    {
        s_last_cleanup_us = now;
        canardCleanupStaleTransfers(&s_canard, now);
    }

    if ((s_restart_at_us != 0) && (now >= s_restart_at_us))
    {
        s_restart_at_us = 0;
        if (s_port->reset != NULL)
        {
            s_port->reset();
        }
    }
}

bool dronecan_rx_push_from_isr(const CanardCANFrame *frame)
{
    const uint16_t next = (uint16_t)((s_rx_head + 1U) & (DRONECAN_RX_RING_FRAMES - 1U));
    if (next == s_rx_tail)
    {
        s_stats.rx_overflow++;
        return false;
    }

    s_rx_ring[s_rx_head] = *frame;
    DRONECAN_BARRIER();
    s_rx_head = next;
    return true;
}

uint64_t dronecan_micros(void)
{
    return (s_port != NULL && s_port->micros != NULL) ? s_port->micros() : 0U;
}

/* The port is a parameter, not s_port: the watchdog has to start before dronecan_init(). */
void dronecan_watchdog_start(const DroneCanPort *port, uint32_t timeout_ms)
{
    if ((port != NULL) && (port->watchdog_init != NULL))
    {
        port->watchdog_init(timeout_ms);
    }
}

void dronecan_watchdog_kick(void)
{
    if ((s_port != NULL) && (s_port->watchdog_kick != NULL))
    {
        s_port->watchdog_kick();
    }
}

CanardInstance *dronecan_instance(void)
{
    return &s_canard;
}

const DroneCanPort *dronecan_port(void)
{
    return s_port;
}

void dronecan_set_canfd(bool enabled)
{
    /* A build without FD capability sends classic frames whatever the flag says. Accepting
     * it would desync the TAO bit the encoders derive from dronecan_canfd_enabled() from
     * the frames really on the bus, so the switch is compiled out instead. */
#if CANARD_ENABLE_CANFD
    s_canfd = enabled;
#else
    (void)enabled;
#endif
}

bool dronecan_canfd_enabled(void)
{
    return s_canfd;
}

/* Shared tail of both broadcast paths: queue the transfer and count the outcome. */
static int16_t broadcast_enqueue(CanardTxTransfer *transfer)
{
    const int16_t result = canardBroadcastObj(&s_canard, transfer);
    if (result > 0)
    {
        s_stats.transfers_tx++;
    }
    else if (is_transport_error(result))
    {
        s_stats.transport_errors++;
    }
    return result;
}

int16_t dronecan_broadcast(uint64_t signature, uint16_t data_type_id, uint8_t priority,
                           uint8_t *inout_transfer_id, const void *payload, uint16_t payload_len)
{
    /* Anonymous node: libcanard would either refuse this transfer or, for a payload of at
     * most 7 bytes and a data type id below 4, put it on the bus as an anonymous transfer.
     * Node ID 0 is reserved for allocator traffic, so nothing may leave the node. */
    if (!dronecan_node_id_is_set())
    {
        return -CANARD_ERROR_NODE_ID_NOT_SET;
    }

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeBroadcast;
    transfer.data_type_signature = signature;
    transfer.data_type_id = data_type_id;
    transfer.inout_transfer_id = inout_transfer_id;
    transfer.priority = priority;
    transfer.payload = (const uint8_t *)payload;
    transfer.payload_len = payload_len;
#if CANARD_ENABLE_CANFD
    transfer.canfd = s_canfd;
#endif
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = dronecan_micros() + DRONECAN_TX_DEADLINE_US;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = !s_canfd;
#endif

    return broadcast_enqueue(&transfer);
}

/* The allocator channel: the one transfer an addressless node may send. Classic single frame
 * by construction, so libcanard refuses a payload longer than 7 bytes. */
int16_t dronecan_broadcast_anonymous(uint64_t signature, uint16_t data_type_id, uint8_t priority,
                                     uint8_t *inout_transfer_id, const void *payload,
                                     uint16_t payload_len)
{
    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeBroadcast;
    transfer.data_type_signature = signature;
    transfer.data_type_id = data_type_id;
    transfer.inout_transfer_id = inout_transfer_id;
    transfer.priority = priority;
    transfer.payload = (const uint8_t *)payload;
    transfer.payload_len = payload_len;
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = dronecan_micros() + DRONECAN_TX_DEADLINE_US;
#endif

    return broadcast_enqueue(&transfer);
}

int16_t dronecan_respond(CanardRxTransfer *request, uint64_t signature, uint16_t data_type_id,
                         const void *payload, uint16_t payload_len)
{
    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeResponse;
    transfer.data_type_signature = signature;
    transfer.data_type_id = data_type_id;
    transfer.inout_transfer_id = &request->transfer_id;
    transfer.priority = request->priority;
    transfer.payload = (const uint8_t *)payload;
    transfer.payload_len = payload_len;
#if CANARD_ENABLE_CANFD
    transfer.canfd = request->canfd;
#endif
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = dronecan_micros() + DRONECAN_TX_DEADLINE_US;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = request->tao;
#endif

    const int16_t result = canardRequestOrRespondObj(&s_canard, request->source_node_id, &transfer);
    if (result > 0)
    {
        s_stats.transfers_tx++;
    }
    else if (is_transport_error(result))
    {
        s_stats.transport_errors++;
    }
    return result;
}

void dronecan_request_restart(void)
{
    if (s_restart_at_us == 0)
    {
        s_restart_at_us = dronecan_micros() + DRONECAN_RESTART_DELAY_US;
    }
}

bool dronecan_restart_pending(void)
{
    return s_restart_at_us != 0;
}

void dronecan_report_bus_off(void)
{
    s_stats.bus_off_count++;
}

void dronecan_report_rx_lost(void)
{
    s_stats.rx_lost++;
}

void dronecan_report_error_warning(void)
{
    s_stats.error_warning_count++;
}

void dronecan_report_error_passive(void)
{
    s_stats.error_passive_count++;
}

void dronecan_get_stats(DroneCanStats *out)
{
    if (out != NULL)
    {
        *out = s_stats;
    }
}

CanardPoolAllocatorStatistics dronecan_get_pool_stats(void)
{
    return canardGetPoolAllocatorStatistics(&s_canard);
}
