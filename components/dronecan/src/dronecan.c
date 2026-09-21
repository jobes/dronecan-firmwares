#include "dronecan.h"

#include <string.h>

#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#include "dronecan_handlers.h"
#include "msgs/msg_node_status.h"
#if DRONECAN_DNA
#include "msgs/msg_dynamic_node_id_allocation.h"
#endif
#if DRONECAN_DNA && DRONECAN_CAN_BITRATE_AUTO
#include "dronecan_can_bitrate.h"
#endif
#if DRONECAN_OTA
#include "dronecan_ota.h"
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
static uint32_t s_data_bitrate = DRONECAN_CANFD_DATA_BITRATE_DEFAULT;

/* The client side of a service: the outstanding requests, each one matched by the data type id
 * and the source node it was sent to. The answer is a transfer of its own, so a foreign answer
 * is refused before libcanard allocates anything for it, and one whose transfer id is not the
 * request's is dropped before its handler runs - libcanard does not compare it, because the RX
 * state of a response is created for the transfer it belongs to. An answer ends its expectation,
 * so a caller that wants the next one arms it again.
 *
 * Node id 0 (CANARD_BROADCAST_NODE_ID) marks a free slot: a request only ever goes to a real
 * node. 16 B per slot, see the field order. */
typedef struct
{
    uint8_t node_id;
    uint8_t transfer_id;
    uint16_t data_type_id;
    uint64_t signature;
    void (*handler)(CanardInstance *, CanardRxTransfer *);
} DroneCanClientSlot;

static DroneCanClientSlot s_clients[DRONECAN_MAX_CLIENT_REQUESTS];

_Static_assert(DRONECAN_MAX_CLIENT_REQUESTS >= 1U, "at least one client request slot");

static void client_slot_clear(DroneCanClientSlot *slot)
{
    slot->handler = NULL;
    slot->node_id = CANARD_BROADCAST_NODE_ID;
    slot->data_type_id = 0U;
    slot->transfer_id = 0U;
    slot->signature = 0U;
}

static DroneCanClientSlot *client_slot_find(uint16_t data_type_id, uint8_t node_id)
{
    for (uint32_t i = 0U; i < DRONECAN_MAX_CLIENT_REQUESTS; i++)
    {
        DroneCanClientSlot *slot = &s_clients[i];
        if ((slot->handler != NULL) && (slot->data_type_id == data_type_id) &&
            (slot->node_id == node_id))
        {
            return slot;
        }
    }
    return NULL;
}

static DroneCanClientSlot *client_slot_arm(uint16_t data_type_id, uint8_t node_id)
{
    /* Re-arming the same request is what a retry does, so it updates the slot in place instead
     * of taking a second one. */
    DroneCanClientSlot *slot = client_slot_find(data_type_id, node_id);
    if (slot != NULL)
    {
        return slot;
    }
    for (uint32_t i = 0U; i < DRONECAN_MAX_CLIENT_REQUESTS; i++)
    {
        if (s_clients[i].handler == NULL)
        {
            return &s_clients[i];
        }
    }
    return NULL;
}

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
#if DRONECAN_OTA
    /* The allocator answered, so this image both transmitted and received: it is proven, see
     * dronecan_ota.h. A no-op unless the bootloader installed it and it is still on probation. */
    dronecan_ota_confirm();
#endif
    /* The periodic schedule was not advanced while anonymous, so the first heartbeat
     * leaves on the next spin instead of up to one period later. */
    return true;
}

static bool should_accept(const CanardInstance *ins, uint64_t *out_signature, uint16_t data_type_id,
                          CanardTransferType transfer_type, uint8_t source_node_id)
{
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

    /* The answer to an outstanding client request. It has no entry in the handler table (that
     * one is keyed by transfer type and data type id only), so the source node is checked here
     * and the signature comes from the caller that is waiting for it. The transfer id is checked
     * before the handler runs, see on_reception(). */
    if (transfer_type == CanardTransferTypeResponse)
    {
        const DroneCanClientSlot *slot = client_slot_find(data_type_id, source_node_id);
        if (slot != NULL)
        {
            *out_signature = slot->signature;
            return true;
        }
    }

#if DRONECAN_OTA
    /* A NodeStatus of another node is the proof that this image hears the bus, which is what an
     * unconfirmed one has to show before it is kept (dronecan_ota.h). The transfer itself is
     * not wanted, so it is only noticed and not accepted: accepting it would cost an RX state
     * per peer on the bus. */
    if ((transfer_type == CanardTransferTypeBroadcast) &&
        (data_type_id == UAVCAN_PROTOCOL_NODESTATUS_ID) && (source_node_id != 0U) &&
        (source_node_id != canardGetLocalNodeID(ins)))
    {
        dronecan_ota_confirm();
    }
#endif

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
    /* A response to an outstanding client request bypasses the handler table for the same reason
     * should_accept() does. Only the request it answers is dispatched: a late answer of one that
     * was retried or abandoned carries another transfer id. */
    if (transfer->transfer_type == CanardTransferTypeResponse)
    {
        DroneCanClientSlot *slot =
            client_slot_find(transfer->data_type_id, transfer->source_node_id);
        if (slot != NULL)
        {
            if (slot->transfer_id == transfer->transfer_id)
            {
                void (*handler)(CanardInstance *, CanardRxTransfer *) = slot->handler;
                /* The answer ends the expectation, before the handler: one that asks the next
                 * question has to find a free slot even when the table is full. */
                client_slot_clear(slot);
                s_stats.transfers_rx++;
                handler(ins, transfer);
            }
            canardReleaseRxTransferPayload(ins, transfer);
            return;
        }
    }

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
    s_data_bitrate = DRONECAN_CANFD_DATA_BITRATE_DEFAULT;
    for (uint32_t i = 0U; i < DRONECAN_MAX_CLIENT_REQUESTS; i++)
    {
        client_slot_clear(&s_clients[i]);
    }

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
    /* After init(): the port's own start up leaves the data phase at the arbitration rate, and
     * this is what makes a non-zero default (or a rate restored by the parameter service) take
     * effect on a running controller. A port that refuses it reports 0 as the rate in force. */
    if ((s_port != NULL) && (s_port->set_data_bitrate != NULL) &&
        !s_port->set_data_bitrate(s_data_bitrate))
    {
        s_data_bitrate = 0U;
    }

    /* Compile time: an unset node ID starts anonymous, the way libcanard initializes the
     * instance, and the allocatee asks the allocator for one; a fixed ID is installed here. */
#if DRONECAN_DNA
    dronecan_dna_init();
#else
    canardSetLocalNodeID(&s_canard, DRONECAN_NODE_ID);
#endif

#if DRONECAN_OTA
    /* After the node identity, and after the port: the probation of an installed image is read
     * from flash and its deadline starts from the port's clock. */
    dronecan_ota_init();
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
#if DRONECAN_DNA && DRONECAN_CAN_BITRATE_AUTO
    /* Before the DNA client: the rate an attempt switches to is then the one the request of
     * this pass leaves at, so no request is wasted on a rate that is being left. */
    dronecan_can_bitrate_spin();
#endif

#if DRONECAN_DNA
    dronecan_dna_spin();
#endif

#if DRONECAN_OTA
    /* The update session runs on its own timer, not as a periodic task: the next chunk is asked
     * for as soon as the previous one arrived, and again only when the answer is overdue. */
    dronecan_ota_spin();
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

bool dronecan_set_canfd_data_bitrate(uint32_t bitrate_bps)
{
#if CANARD_ENABLE_CANFD
    if ((s_port == NULL) || (s_port->set_data_bitrate == NULL))
    {
        return false;
    }
    if (!s_port->set_data_bitrate(bitrate_bps))
    {
        return false;
    }
    s_data_bitrate = bitrate_bps;
    return true;
#else
    /* A classic only build has no data phase to program. */
    (void)bitrate_bps;
    return false;
#endif
}

uint32_t dronecan_canfd_data_bitrate(void)
{
#if CANARD_ENABLE_CANFD
    return s_data_bitrate;
#else
    return 0U;
#endif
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

int16_t dronecan_request(uint8_t destination_node_id, uint64_t signature, uint16_t data_type_id,
                         uint8_t priority, uint8_t *inout_transfer_id, const void *payload,
                         uint16_t payload_len)
{
    /* An anonymous node may not ask anybody anything (libcanard would refuse it as well, but
     * the caller gets the reason instead of a generic error code). */
    if (!dronecan_node_id_is_set())
    {
        return -CANARD_ERROR_NODE_ID_NOT_SET;
    }

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeRequest;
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
    /* A request we originate follows the format of the bus, like a broadcast does. */
    transfer.tao = !s_canfd;
#endif

    const int16_t result = canardRequestOrRespondObj(&s_canard, destination_node_id, &transfer);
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

bool dronecan_client_expect_response(uint8_t node_id, uint16_t data_type_id, uint64_t signature,
                                     uint8_t transfer_id,
                                     void (*handler)(CanardInstance *, CanardRxTransfer *))
{
    if ((handler == NULL) || (node_id < CANARD_MIN_NODE_ID) || (node_id > CANARD_MAX_NODE_ID))
    {
        return false;
    }

    DroneCanClientSlot *slot = client_slot_arm(data_type_id, node_id);
    if (slot == NULL)
    {
        /* Every slot is held by another request. */
        return false;
    }

    slot->node_id = node_id;
    /* A transfer id is 5 bits on the wire (canard.h: 0 to 31), so a caller whose counter is
     * wider still matches the frame the answer arrives in. */
    slot->transfer_id = (uint8_t)(transfer_id & 0x1FU);
    slot->data_type_id = data_type_id;
    slot->signature = signature;
    slot->handler = handler;
    return true;
}

bool dronecan_client_clear_response(uint8_t node_id, uint16_t data_type_id)
{
    DroneCanClientSlot *slot = client_slot_find(data_type_id, node_id);
    if (slot == NULL)
    {
        return false;
    }
    client_slot_clear(slot);
    return true;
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
