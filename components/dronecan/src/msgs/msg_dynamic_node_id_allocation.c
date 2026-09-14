#include "msgs/msg_dynamic_node_id_allocation.h"

#include "dronecan.h"

#if DRONECAN_DNA

#include <string.h>

#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#define DNA_UNIQUE_ID_LEN 16U
#define DNA_MAX_STAGE_LEN \
    ((uint8_t)UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST)

_Static_assert(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_REQUEST_PERIOD_MS >
                   UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS,
               "empty request period range");
_Static_assert(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS >
                   UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_FOLLOWUP_DELAY_MS,
               "empty followup delay range");
_Static_assert(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS <
                   UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_FOLLOWUP_TIMEOUT_MS,
               "followup must land before the allocator drops the stage");

/* unique_id bytes the allocator has confirmed; 0 means the next request is a first stage one.
 * Reset whenever a request goes unanswered, so a lost answer falls back to stage one. */
static uint8_t s_offset;
static uint64_t s_next_request_us;
static uint8_t s_transfer_id;
static uint32_t s_rng;
static uint8_t s_buffer[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];

static uint32_t dna_rand(void)
{
    s_rng ^= s_rng << 13U;
    s_rng ^= s_rng >> 17U;
    s_rng ^= s_rng << 5U;
    return s_rng;
}

/* Rule A/B/C: the request period is randomized within MIN..MAX_REQUEST_PERIOD_MS. */
static void dna_schedule_request_period(void)
{
    const uint32_t span = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_REQUEST_PERIOD_MS -
                          UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS;
    const uint64_t delay_ms = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS +
                              (dna_rand() % span);

    s_next_request_us = dronecan_micros() + (delay_ms * 1000ULL);
}

/* Rule D: the follow up has to reach the allocator while it still holds the stage open,
 * which is shorter than FOLLOWUP_TIMEOUT_MS. */
static void dna_schedule_followup(void)
{
    const uint32_t span = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS -
                          UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_FOLLOWUP_DELAY_MS;
    const uint64_t delay_ms = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_FOLLOWUP_DELAY_MS +
                              (dna_rand() % span);

    s_next_request_us = dronecan_micros() + (delay_ms * 1000ULL);
}

static void dna_send_request(void)
{
    uint8_t unique_id[DNA_UNIQUE_ID_LEN];
    dronecan_fw_info_unique_id(unique_id);

    uint8_t len = (uint8_t)(DNA_UNIQUE_ID_LEN - s_offset);
    if (len > DNA_MAX_STAGE_LEN)
    {
        len = DNA_MAX_STAGE_LEN;
    }

    struct uavcan_protocol_dynamic_node_id_Allocation msg;
    memset(&msg, 0, sizeof(msg));
    msg.node_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ANY_NODE_ID;
    msg.first_part_of_unique_id = (s_offset == 0U);
    msg.unique_id.len = len;
    memcpy(msg.unique_id.data, &unique_id[s_offset], len);

    /* Tail array form has to be used: the request is an anonymous classic single frame, so
     * the 1 + len byte payload must not carry the array length. */
    const uint32_t encoded = uavcan_protocol_dynamic_node_id_Allocation_encode(
        &msg, s_buffer DRONECAN_ENCODE_TAO(true));

    s_offset = 0;
    (void)dronecan_broadcast_anonymous(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
                                       UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                                       CANARD_TRANSFER_PRIORITY_LOW, &s_transfer_id, s_buffer,
                                       (uint16_t)encoded);
}

void dronecan_dna_init(void)
{
    uint8_t unique_id[DNA_UNIQUE_ID_LEN];
    dronecan_fw_info_unique_id(unique_id);

    s_offset = 0;
    s_transfer_id = 0;

    /* FNV-1a over the unique id: two nodes must not walk the same interval sequence. The boot
     * time splits the sequence further, between reboots and between nodes whose unique id
     * cannot be told apart. */
    s_rng = 0U;
    for (uint8_t i = 0; i < DNA_UNIQUE_ID_LEN; i++)
    {
        s_rng = (s_rng ^ unique_id[i]) * 16777619U;
    }
    s_rng ^= (uint32_t)dronecan_micros();
    if (s_rng == 0U)
    {
        s_rng = 1U;
    }

    dna_schedule_request_period();
}

void dronecan_dna_spin(void)
{
    if (dronecan_node_id_is_set() || (dronecan_micros() < s_next_request_us))
    {
        return;
    }

    dna_send_request();
    dna_schedule_request_period();
}

void dronecan_dna_on_allocation(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    if (dronecan_node_id_is_set())
    {
        return;
    }

    /* Rule C: any Allocation message restarts the request timer. */
    dna_schedule_request_period();

    if (transfer->source_node_id == CANARD_BROADCAST_NODE_ID)
    {
        /* Another allocatee asking, not an answer to us; its stage is not ours to continue. */
        s_offset = 0;
        return;
    }

    struct uavcan_protocol_dynamic_node_id_Allocation msg;
    if (uavcan_protocol_dynamic_node_id_Allocation_decode(transfer, &msg))
    {
        s_offset = 0;
        return;
    }

    uint8_t unique_id[DNA_UNIQUE_ID_LEN];
    dronecan_fw_info_unique_id(unique_id);

    if (memcmp(msg.unique_id.data, unique_id, msg.unique_id.len) != 0)
    {
        s_offset = 0;
        return;
    }

    if (msg.unique_id.len >= DNA_UNIQUE_ID_LEN)
    {
        /* Rule E: the whole unique id is confirmed, the allocation is complete. */
        if (msg.node_id != UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ANY_NODE_ID)
        {
            (void)dronecan_set_node_id(msg.node_id);
        }
        return;
    }

    /* Rule D: a confirmed prefix, the allocator holds the stage open for a follow up. */
    if (msg.unique_id.len != 0U)
    {
        s_offset = msg.unique_id.len;
        dna_schedule_followup();
    }
}

#endif
