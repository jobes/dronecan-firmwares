#include "unity.h"

#include <string.h>

#include <uavcan.protocol.param.ExecuteOpcode_req.h>
#include <uavcan.protocol.param.ExecuteOpcode_res.h>
#include <uavcan.protocol.param.GetSet_req.h>
#include <uavcan.protocol.param.GetSet_res.h>

#include "dronecan.h"
#include "dronecan_handlers.h"
#include "dronecan_params.h"
#include "fake_port.h"

#define PEER_NODE_ID 120

/* Wire vectors produced by the reference implementation, dronecan 1.0.27:
 *   dronecan.load_dsdl('DSDL/uavcan'); dronecan.uavcan.protocol.param.GetSet.Request()
 *   request.name = 'airspeed_scale'; bytes(request._pack())
 * The python packer applies the tail array optimization, so the vectors are the classic
 * (tao = true) form. Comparing bytes both ways is what keeps the generated codec honest about
 * the union tags and the void fields of the response. */
/* k_ref_get_by_name: 16 B, dronecan 1.0.27 */
static const uint8_t k_ref_get_by_name[16] = {0x00, 0x00, 0x61, 0x69, 0x72, 0x73, 0x70,
                                              0x65, 0x65, 0x64, 0x5F, 0x73, 0x63, 0x61, 0x6C,
                                              0x65};

/* k_ref_set_real: 20 B, dronecan 1.0.27 */
static const uint8_t k_ref_set_real[20] = {0x00, 0x02, 0x00, 0x00, 0xA0, 0x40, 0x61, 0x69, 0x72,
                                           0x73, 0x70, 0x65, 0x65, 0x64, 0x5F, 0x73, 0x63, 0x61,
                                           0x6C, 0x65};

/* k_ref_set_int_by_index: 10 B, dronecan 1.0.27 */
static const uint8_t k_ref_set_int_by_index[10] = {0x03, 0x01, 0xF9, 0xFF, 0xFF,
                                                   0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* k_ref_set_bool: 9 B, dronecan 1.0.27 */
static const uint8_t k_ref_set_bool[9] = {0x00, 0x03, 0x01, 0x65, 0x6E, 0x61, 0x62, 0x6C, 0x65};

/* k_ref_set_string: 19 B, dronecan 1.0.27 */
static const uint8_t k_ref_set_string[19] = {0x00, 0x04, 0x0B, 0x68, 0x65, 0x6C, 0x6C, 0x6F,
                                             0x20, 0x77, 0x6F, 0x72, 0x6C, 0x64, 0x6C, 0x61,
                                             0x62, 0x65, 0x6C};

/* k_ref_res_real_full: 34 B, dronecan 1.0.27 */
static const uint8_t k_ref_res_real_full[34] = {
    0x02, 0x00, 0x00, 0x48, 0x41, 0x02, 0x00, 0x00, 0x80, 0x3F, 0x02, 0x00,
    0x00, 0x20, 0x41, 0x02, 0xCD, 0xCC, 0xCC, 0x3D, 0x61, 0x69, 0x72, 0x73,
    0x70, 0x65, 0x65, 0x64, 0x5F, 0x73, 0x63, 0x61, 0x6C, 0x65};

/* k_ref_res_string: 18 B, dronecan 1.0.27 */
static const uint8_t k_ref_res_string[18] = {0x04, 0x08, 0x6E, 0x6F, 0x64, 0x65, 0x20, 0x6F, 0x6E,
                                             0x65, 0x00, 0x00, 0x00, 0x6C, 0x61, 0x62, 0x65, 0x6C};

/* k_ref_res_empty: 4 B, dronecan 1.0.27 */
static const uint8_t k_ref_res_empty[4] = {0x00, 0x00, 0x00, 0x00};

/* k_ref_exec_save: 7 B, dronecan 1.0.27 */
static const uint8_t k_ref_exec_save[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

/* k_ref_exec_erase: 7 B, dronecan 1.0.27 */
static const uint8_t k_ref_exec_erase[7] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

/* The table under test: every type, all four flags, a read only entry and one without any
 * optional field. The first entry mirrors what k_ref_res_real_full answers for. */
#define LABEL_DEFAULT "node"
#define SERIAL_READ_ONLY "abc"

static float s_airspeed_scale;
static int32_t s_gain;
static bool s_enable;
static char s_label[32];
static char s_serial[8];
static int32_t s_readonly_int;
static float s_unbounded;

static uint32_t s_rate_changes;
static uint32_t s_enable_changes;

static void on_rate_change(void)
{
    s_rate_changes++;
}

static void on_enable_change(void)
{
    s_enable_changes++;
}

static const DroneCanParamDescriptor s_params[] = {
    {
        .name = "airspeed_scale",
        .type = DRONECAN_PARAM_REAL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.real = 1.0f},
        .min_value = {.real = 0.1f},
        .max_value = {.real = 10.0f},
        .value = &s_airspeed_scale,
        .on_change = on_rate_change,
    },
    {
        .name = "gain",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.integer = 1},
        .min_value = {.integer = -100},
        .max_value = {.integer = 100},
        .value = &s_gain,
    },
    {
        .name = "enable",
        .type = DRONECAN_PARAM_BOOL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.boolean = false},
        .value = &s_enable,
        .on_change = on_enable_change,
    },
    {
        .name = "label",
        .type = DRONECAN_PARAM_STRING,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .string_capacity = sizeof(s_label) - 1U,
        .default_value = {.text = LABEL_DEFAULT},
        .value = s_label,
    },
    {
        .name = "serial",
        .type = DRONECAN_PARAM_STRING,
        .flags = DRONECAN_PARAM_FLAG_READ_ONLY | DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .string_capacity = sizeof(s_serial) - 1U,
        .default_value = {.text = SERIAL_READ_ONLY},
        .value = s_serial,
    },
    {
        /* No optional field at all, so a response for it must leave them empty. */
        .name = "unbounded",
        .type = DRONECAN_PARAM_REAL,
        .value = &s_unbounded,
    },
    {
        /* Read only, and the response reports the value as the default, the minimum and the
         * maximum as well, so a client sees there is nothing to choose. No range here on purpose:
         * the store has to be able to restore any value the firmware found (see the read only
         * parameter of the bit rate detection). The default below is only what ERASE restores. */
        .name = "readonly_int",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_READ_ONLY | DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.integer = 1234},
        .value = &s_readonly_int,
    },
};

#define PARAM_COUNT ((uint16_t)(sizeof(s_params) / sizeof(s_params[0])))

/* A store that behaves like the flash one: save() serializes the table into a buffer, load()
 * puts it back, erase() forgets it. That is the whole contract the core offers a medium, so
 * this covers the round trip, the format and the ordering rules without any hardware. */
static uint8_t s_blob[DRONECAN_PARAM_BLOB_MAX];
static uint16_t s_blob_len;
static uint32_t s_store_saves;
static uint32_t s_store_erases;
static uint32_t s_store_loads;
static bool s_store_save_fails;
static bool s_store_erase_fails;

static bool store_save(void)
{
    s_store_saves++;
    if (s_store_save_fails)
    {
        return false;
    }
    s_blob_len = dronecan_params_serialize(s_blob, (uint16_t)sizeof(s_blob));
    return s_blob_len != 0U;
}

static bool store_load(void)
{
    s_store_loads++;
    if (s_blob_len == 0U)
    {
        return false;
    }
    return dronecan_params_deserialize(s_blob, s_blob_len);
}

static bool store_erase(void)
{
    s_store_erases++;
    s_blob_len = 0U;
    return !s_store_erase_fails;
}

static const DroneCanParamStore s_store = {
    .save = store_save,
    .erase = store_erase,
    .load = store_load,
};

static void setup(void)
{
    fake_port_reset();
    s_airspeed_scale = 5.0f;
    s_gain = 7;
    s_enable = true;
    strcpy(s_label, "before");
    strcpy(s_serial, SERIAL_READ_ONLY);
    s_readonly_int = 42;
    s_unbounded = 0.0f;
    s_rate_changes = 0;
    s_enable_changes = 0;
    s_store_saves = 0;
    s_store_erases = 0;
    s_store_loads = 0;
    s_store_save_fails = false;
    s_store_erase_fails = false;
    s_blob_len = 0U;
    dronecan_params_set_store(NULL);
    dronecan_params_install(s_params, PARAM_COUNT);
    dronecan_init(&fake_port);
}

/* ---------------------------------------------------------------- registry */

static void test_lookup_is_exact_and_length_aware(void)
{
    setup();

    const DroneCanParamDescriptor *gain = dronecan_param_by_name("gain", 4);
    TEST_ASSERT_NOT_NULL(gain);
    TEST_ASSERT_EQUAL_STRING("gain", gain->name);
    TEST_ASSERT_EQUAL_PTR(&s_gain, gain->value);

    TEST_ASSERT_NULL(dronecan_param_by_name("gain", 3));
    TEST_ASSERT_NULL(dronecan_param_by_name("gainx", 5));
    TEST_ASSERT_NULL(dronecan_param_by_name("", 0));
    TEST_ASSERT_NULL(dronecan_param_by_name(NULL, 4));
    /* Longer than the DSDL allows. */
    TEST_ASSERT_NULL(dronecan_param_by_name("gain", 93));
}

static void test_index_access_follows_the_table_order(void)
{
    setup();

    TEST_ASSERT_EQUAL_STRING("airspeed_scale", dronecan_param_by_index(0)->name);
    TEST_ASSERT_EQUAL_STRING("label", dronecan_param_by_index(3)->name);
    TEST_ASSERT_NULL(dronecan_param_by_index(PARAM_COUNT));
    TEST_ASSERT_NULL(dronecan_param_by_index(0xFFFFU));
}

static void test_real_setter_range_and_change_hook(void)
{
    setup();
    const DroneCanParamDescriptor *rate = dronecan_param_by_name("airspeed_scale", 14);

    TEST_ASSERT_TRUE(dronecan_param_set_real(rate, 2.5f));
    TEST_ASSERT_EQUAL_FLOAT(2.5f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_UINT32(1U, s_rate_changes);

    /* Bounds are inclusive, outside them the stored value must survive. */
    TEST_ASSERT_TRUE(dronecan_param_set_real(rate, 0.1f));
    TEST_ASSERT_TRUE(dronecan_param_set_real(rate, 10.0f));
    TEST_ASSERT_EQUAL_UINT32(3U, s_rate_changes);

    TEST_ASSERT_FALSE(dronecan_param_set_real(rate, 0.05f));
    TEST_ASSERT_FALSE(dronecan_param_set_real(rate, 10.01f));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_UINT32(3U, s_rate_changes);

    /* Wrong type, unknown parameter. */
    TEST_ASSERT_FALSE(dronecan_param_set_int(rate, 5));
    TEST_ASSERT_FALSE(dronecan_param_set_real(NULL, 1.0f));
}

static void test_int_bool_and_string_setters(void)
{
    setup();
    const DroneCanParamDescriptor *gain = dronecan_param_by_name("gain", 4);
    const DroneCanParamDescriptor *enable = dronecan_param_by_name("enable", 6);
    const DroneCanParamDescriptor *label = dronecan_param_by_name("label", 5);

    TEST_ASSERT_TRUE(dronecan_param_set_int(gain, -100));
    TEST_ASSERT_EQUAL_INT32(-100, s_gain);
    TEST_ASSERT_FALSE(dronecan_param_set_int(gain, -101));
    TEST_ASSERT_FALSE(dronecan_param_set_int(gain, 101));
    TEST_ASSERT_EQUAL_INT32(-100, s_gain);

    TEST_ASSERT_TRUE(dronecan_param_set_bool(enable, false));
    TEST_ASSERT_FALSE(s_enable);
    TEST_ASSERT_EQUAL_UINT32(1U, s_enable_changes);
    /* A bool has no range, any other type is still refused. */
    TEST_ASSERT_FALSE(dronecan_param_set_bool(gain, true));

    TEST_ASSERT_TRUE(dronecan_param_set_string(label, "hello", 5));
    TEST_ASSERT_EQUAL_STRING("hello", s_label);
    TEST_ASSERT_FALSE(dronecan_param_set_string(label, "0123456789012345678901234567890123", 34));
    TEST_ASSERT_EQUAL_STRING("hello", s_label);
    TEST_ASSERT_EQUAL_UINT8(sizeof(s_label) - 1U, label->string_capacity);
    TEST_ASSERT_FALSE(dronecan_param_set_string(label, NULL, 0));
}

static void test_read_only_parameter_refuses_writes(void)
{
    setup();
    const DroneCanParamDescriptor *serial = dronecan_param_by_name("serial", 6);

    TEST_ASSERT_FALSE(dronecan_param_set_string(serial, "xyz", 3));
    TEST_ASSERT_EQUAL_STRING(SERIAL_READ_ONLY, s_serial);
}

static void test_reset_restores_defaults(void)
{
    setup();
    dronecan_param_set_real(dronecan_param_by_name("airspeed_scale", 14), 2.0f);
    dronecan_param_set_int(dronecan_param_by_name("gain", 4), 50);
    dronecan_param_set_bool(dronecan_param_by_name("enable", 6), false);
    dronecan_param_set_string(dronecan_param_by_name("label", 5), "changed", 7);
    s_unbounded = 3.0f;
    s_rate_changes = 0;
    s_enable_changes = 0;

    dronecan_params_reset_defaults();

    TEST_ASSERT_EQUAL_FLOAT(1.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_INT32(1, s_gain);
    TEST_ASSERT_FALSE(s_enable);
    TEST_ASSERT_EQUAL_STRING(LABEL_DEFAULT, s_label);
    TEST_ASSERT_EQUAL_STRING(SERIAL_READ_ONLY, s_serial);
    /* No default declared means zero, and the change hook runs for the reset value too. */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s_unbounded);
    TEST_ASSERT_EQUAL_UINT32(1U, s_rate_changes);
    TEST_ASSERT_EQUAL_UINT32(1U, s_enable_changes);
}

static void test_install_clears_the_table(void)
{
    setup();
    dronecan_params_install(NULL, PARAM_COUNT);
    TEST_ASSERT_NULL(dronecan_param_by_index(0));
    TEST_ASSERT_NULL(dronecan_param_by_name("gain", 4));

    dronecan_params_install(s_params, 0U);
    TEST_ASSERT_NULL(dronecan_param_by_name("gain", 4));

    dronecan_params_install(s_params, PARAM_COUNT);
    TEST_ASSERT_NOT_NULL(dronecan_param_by_name("gain", 4));
}

/* ------------------------------------------------------------- over the bus */

static CanardInstance s_peer;
static uint8_t s_peer_pool[4096];

static bool s_got_getset;
static bool s_got_opcode;
static struct uavcan_protocol_param_GetSetResponse s_getset;
static struct uavcan_protocol_param_ExecuteOpcodeResponse s_opcode;
static uint16_t s_frames_sent;
static bool s_first_frame_canfd;

static bool peer_accept(const CanardInstance *ins, uint64_t *out_signature, uint16_t data_type_id,
                        CanardTransferType transfer_type, uint8_t source_node_id)
{
    (void)ins;
    (void)source_node_id;

    if (transfer_type != CanardTransferTypeResponse)
    {
        return false;
    }

    switch (data_type_id)
    {
    case UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_ID:
        *out_signature = UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_SIGNATURE;
        return true;
    case UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_ID:
        *out_signature = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_SIGNATURE;
        return true;
    default:
        return false;
    }
}

static void peer_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
    switch (transfer->data_type_id)
    {
    case UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_ID:
        s_got_getset = !uavcan_protocol_param_GetSetResponse_decode(transfer, &s_getset);
        break;
    case UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_ID:
        s_got_opcode = !uavcan_protocol_param_ExecuteOpcodeResponse_decode(transfer, &s_opcode);
        break;
    default:
        break;
    }
    canardReleaseRxTransferPayload(ins, transfer);
}

static void peer_init(void)
{
    memset(&s_peer, 0, sizeof(s_peer));
    memset(s_peer_pool, 0, sizeof(s_peer_pool));
    memset(&s_getset, 0, sizeof(s_getset));
    memset(&s_opcode, 0, sizeof(s_opcode));
    s_got_getset = false;
    s_got_opcode = false;
    s_frames_sent = 0;
    s_first_frame_canfd = false;

    canardInit(&s_peer, s_peer_pool, sizeof(s_peer_pool), peer_reception, peer_accept, NULL);
    canardSetLocalNodeID(&s_peer, PEER_NODE_ID);
}

static void peer_send_request(uint64_t signature, uint16_t data_type_id, const void *payload,
                              uint16_t payload_len, bool canfd)
{
    static uint8_t tid;

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeRequest;
    transfer.data_type_signature = signature;
    transfer.data_type_id = data_type_id;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_MEDIUM;
    transfer.payload = (const uint8_t *)payload;
    transfer.payload_len = payload_len;
    transfer.canfd = canfd;
    transfer.tao = !canfd;
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;

    (void)canardRequestOrRespondObj(&s_peer, DRONECAN_NODE_ID, &transfer);

    const CanardCANFrame *frame;
    while ((frame = canardPeekTxQueue(&s_peer)) != NULL)
    {
        CanardCANFrame copy = *frame;
        TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(&copy));
        canardPopTxQueue(&s_peer);
    }
}

/* The TX path is burst limited on purpose, so pump a few rounds like the main loop does. */
static void pump_to_peer(uint32_t rounds)
{
    for (uint32_t i = 0; i < rounds; i++)
    {
        dronecan_spin_once();

        FakeBus *bus = fake_port_bus();
        if ((bus->count > 0U) && (s_frames_sent == 0U))
        {
            s_first_frame_canfd = bus->frames[0].canfd;
        }
        s_frames_sent = (uint16_t)(s_frames_sent + bus->count);
        fake_port_drain_to(&s_peer);
    }
}

static void boot_node(bool canfd)
{
    setup();
    dronecan_set_canfd(canfd);
    peer_init();
    dronecan_spin_once();
    fake_port_bus_clear();
}

static struct uavcan_protocol_param_GetSetRequest request_by_name(const char *name)
{
    struct uavcan_protocol_param_GetSetRequest request;
    memset(&request, 0, sizeof(request));
    request.name.len = (uint8_t)strlen(name);
    memcpy(request.name.data, name, request.name.len);
    return request;
}

static void send_getset_payload(const void *payload, uint16_t payload_len, bool canfd)
{
    peer_send_request(UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID, payload, payload_len, canfd);
}

static void send_getset(struct uavcan_protocol_param_GetSetRequest *request, bool canfd)
{
    static uint8_t payload[UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE];
    const uint32_t len = uavcan_protocol_param_GetSetRequest_encode(request, payload, !canfd);
    send_getset_payload(payload, (uint16_t)len, canfd);
}

static void send_execute_opcode(uint8_t opcode, int64_t argument, bool canfd)
{
    static uint8_t payload[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE];
    struct uavcan_protocol_param_ExecuteOpcodeRequest request;
    memset(&request, 0, sizeof(request));
    request.opcode = opcode;
    request.argument = argument;
    const uint32_t len =
        uavcan_protocol_param_ExecuteOpcodeRequest_encode(&request, payload, !canfd);
    peer_send_request(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID, payload, (uint16_t)len,
                      canfd);
}

static void test_get_by_name_returns_every_field(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_UINT8(14U, s_getset.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("airspeed_scale", s_getset.name.data, 14U);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE, s_getset.value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(s_airspeed_scale, s_getset.value.real_value);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE,
                          s_getset.default_value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, s_getset.default_value.real_value);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE,
                          s_getset.min_value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, s_getset.min_value.real_value);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE,
                          s_getset.max_value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, s_getset.max_value.real_value);
    TEST_ASSERT_FALSE(s_first_frame_canfd);
    /* The response does not fit a classic frame. */
    TEST_ASSERT_TRUE(s_frames_sent > 1U);
}

static void test_get_by_name_without_optional_fields(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("unbounded");
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_UINT8(9U, s_getset.name.len);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE, s_getset.value.union_tag);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY, s_getset.default_value.union_tag);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY, s_getset.min_value.union_tag);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY, s_getset.max_value.union_tag);
}

static void test_unknown_parameter_answers_empty(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("nope");
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_UINT8(0U, s_getset.name.len);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY, s_getset.value.union_tag);
}

static void test_get_by_index_returns_requested_entry(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request;
    memset(&request, 0, sizeof(request));
    request.index = 3U;
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_UINT8(5U, s_getset.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("label", s_getset.name.data, 5U);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE, s_getset.value.union_tag);
    /* The value in force, which is not the default one. */
    TEST_ASSERT_EQUAL_UINT8(6U, s_getset.value.string_value.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("before", s_getset.value.string_value.data, 6U);
}

static void test_get_by_index_out_of_range_answers_empty(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request;
    memset(&request, 0, sizeof(request));
    request.index = PARAM_COUNT;
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_UINT8(0U, s_getset.name.len);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY, s_getset.value.union_tag);
}

static void test_set_through_the_service(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    request.value.real_value = 2.5f;
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_FLOAT(2.5f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_FLOAT(2.5f, s_getset.value.real_value);
    TEST_ASSERT_EQUAL_UINT8(14U, s_getset.name.len);
}

/* The response always carries the value in force, so a rejected set is visible to the client.
 */
static void test_set_out_of_range_answers_the_current_value(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    request.value.real_value = 11.0f;
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_getset.value.real_value);
}

static void test_set_with_a_foreign_type_is_ignored(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
    request.value.integer_value = 4;
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE, s_getset.value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_getset.value.real_value);
}

static void test_read_only_set_is_refused(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("serial");
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;
    request.value.string_value.len = 3U;
    memcpy(request.value.string_value.data, "xyz", 3U);
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_STRING(SERIAL_READ_ONLY, s_serial);
    TEST_ASSERT_EQUAL_UINT8(3U, s_getset.value.string_value.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(SERIAL_READ_ONLY, s_getset.value.string_value.data, 3U);
}

/* A value nobody can change has exactly one possible value, so the response carries it as the
 * default, the minimum and the maximum as well: that is what tells a client there is nothing to
 * choose, and it is why a read only parameter needs no range of its own. The descriptor's default
 * is a different thing - it is what ERASE restores. */
static void test_read_only_response_repeats_the_value_as_its_range(void)
{
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("readonly_int");
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
    request.value.integer_value = 5;
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    /* The write was refused... */
    TEST_ASSERT_EQUAL_INT32(42, s_readonly_int);

    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE, s_getset.value.union_tag);
    TEST_ASSERT_EQUAL_INT64(42, s_getset.value.integer_value);

    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE,
                          s_getset.default_value.union_tag);
    TEST_ASSERT_EQUAL_INT64(42, s_getset.default_value.integer_value);

    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE,
                          s_getset.min_value.union_tag);
    TEST_ASSERT_EQUAL_INT64(42, s_getset.min_value.integer_value);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE,
                          s_getset.max_value.union_tag);
    TEST_ASSERT_EQUAL_INT64(42, s_getset.max_value.integer_value);

    /* ... and the value in force is the range, not the descriptor's default. */
    dronecan_params_reset_defaults();
    TEST_ASSERT_EQUAL_INT32(1234, s_readonly_int);
}

static void test_canfd_request_is_answered_with_canfd(void)
{
    boot_node(true);
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    send_getset(&request, true);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_TRUE(s_first_frame_canfd);
    /* 34 bytes fit one FD frame, unlike the classic case. */
    TEST_ASSERT_EQUAL_UINT16(1U, s_frames_sent);
}

/* One FD frame means the answer goes out whole, so its bytes can be checked against the
 * python vector. */
static void test_canfd_response_bytes_match_the_reference(void)
{
    boot_node(true);
    /* Outside its declared range on purpose: what is reported is the value in force, and 12.5
     * is what the stock vector carries. */
    s_airspeed_scale = 12.5f;

    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    send_getset(&request, true);

    dronecan_spin_once();
    FakeBus *bus = fake_port_bus();
    TEST_ASSERT_EQUAL_UINT16(1U, bus->count);
    TEST_ASSERT_TRUE(bus->frames[0].canfd);
    /* 35 byte payload plus the tail byte, padded by libcanard to a valid FD frame length. */
    TEST_ASSERT_EQUAL_UINT8(48U, bus->frames[0].data_len);
    /* value, default, max and min as python laid them out, void fields included. The name
     * follows with a length prefix: an FD transfer has no tail array truncation. */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_res_real_full, bus->frames[0].data, 20U);
    TEST_ASSERT_EQUAL_UINT8(0x1CU, bus->frames[0].data[20]);
}

static void test_an_indexed_request_never_writes(void)
{
    /* The DSDL: "Use index only to retrieve the list of parameters", and the reference server
     * in thirdparty/libcanard/examples applies a value only when it came with a name
     * ("p != NULL && req.name.len != 0 && ..."). The value is therefore not applied, and the
     * answer is the value in force. */
    boot_node(false);
    struct uavcan_protocol_param_GetSetRequest request;
    memset(&request, 0, sizeof(request));
    request.index = 3U; /* label */
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;
    request.value.string_value.len = 3U;
    memcpy(request.value.string_value.data, "xyz", 3U);
    send_getset(&request, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_STRING("before", s_label);
    TEST_ASSERT_EQUAL_UINT8(5U, s_getset.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("label", s_getset.name.data, 5U);
    TEST_ASSERT_EQUAL_UINT8(6U, s_getset.value.string_value.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("before", s_getset.value.string_value.data, 6U);
}

static void test_execute_opcode_save_needs_a_store(void)
{
    boot_node(false);
    send_execute_opcode(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0, false);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_got_opcode);
    TEST_ASSERT_FALSE(s_opcode.ok);
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_saves);

    dronecan_params_set_store(&s_store);
    send_execute_opcode(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0, false);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_opcode.ok);
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_saves);

    s_store_save_fails = true;
    send_execute_opcode(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0, false);
    pump_to_peer(4U);
    TEST_ASSERT_FALSE(s_opcode.ok);
}

static void test_execute_opcode_erase_restores_defaults(void)
{
    boot_node(false);
    dronecan_param_set_real(dronecan_param_by_name("airspeed_scale", 14), 2.0f);
    dronecan_param_set_string(dronecan_param_by_name("label", 5), "changed", 7);
    dronecan_params_set_store(&s_store);

    send_execute_opcode(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE, 0, false);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_got_opcode);
    TEST_ASSERT_TRUE(s_opcode.ok);
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_erases);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_STRING(LABEL_DEFAULT, s_label);
}

static void test_execute_opcode_rejects_an_unknown_opcode(void)
{
    boot_node(false);

    send_execute_opcode(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE + 1U, 0, false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_opcode);
    TEST_ASSERT_FALSE(s_opcode.ok);

    /* argument is reserved for opcodes that do not exist yet, so a non zero one does not make
     * a defined opcode fail: the opcode alone decides. */
    dronecan_params_set_store(&s_store);
    dronecan_param_set_real(dronecan_param_by_name("airspeed_scale", 14), 2.0f);
    s_got_opcode = false;
    send_execute_opcode(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 1234, false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_opcode);
    TEST_ASSERT_TRUE(s_opcode.ok);
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_saves);
    /* And the response never carries one. */
    TEST_ASSERT_EQUAL_INT64(0, s_opcode.argument);
}

static void test_handler_lookup_covers_both_services(void)
{
    setup();
    TEST_ASSERT_NOT_NULL(dronecan_handler_lookup(CanardTransferTypeRequest,
                                                 UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID));
    TEST_ASSERT_NOT_NULL(dronecan_handler_lookup(
        CanardTransferTypeRequest, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID));
}

/* ------------------------------------------------------------- persistence */

/* Hand built blobs, so the reader is fed exactly what a damaged or foreign record could hold.
 * Entry: u8 name_len, name, u8 type, value. */
static uint16_t blob_begin(void)
{
    s_blob[0] = DRONECAN_PARAM_BLOB_FORMAT;
    s_blob[1] = 0U;
    return 2U;
}

static uint16_t blob_add(uint16_t offset, const char *name, uint8_t type, const uint8_t *value,
                         uint8_t value_len)
{
    const uint8_t name_len = (uint8_t)strlen(name);

    s_blob[1]++;
    s_blob[offset] = name_len;
    memcpy(&s_blob[offset + 1U], name, name_len);
    s_blob[offset + 1U + name_len] = type;
    memcpy(&s_blob[offset + 2U + name_len], value, value_len);
    return (uint16_t)(offset + 2U + name_len + value_len);
}

static void test_save_then_load_restores_every_type(void)
{
    setup();
    dronecan_params_set_store(&s_store);

    TEST_ASSERT_TRUE(dronecan_param_set_real(dronecan_param_by_name("airspeed_scale", 14), 2.5f));
    TEST_ASSERT_TRUE(dronecan_param_set_int(dronecan_param_by_name("gain", 4), -42));
    TEST_ASSERT_TRUE(dronecan_param_set_bool(dronecan_param_by_name("enable", 6), true));
    TEST_ASSERT_TRUE(dronecan_param_set_string(dronecan_param_by_name("label", 5), "kept", 4U));
    TEST_ASSERT_TRUE(dronecan_params_save());
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_saves);

    /* Back to the defaults, the way a reboot leaves them, then restore. */
    dronecan_params_reset_defaults();
    s_rate_changes = 0;
    s_enable_changes = 0;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_STRING(LABEL_DEFAULT, s_label);

    TEST_ASSERT_TRUE(dronecan_params_load());
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_loads);
    TEST_ASSERT_EQUAL_FLOAT(2.5f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_INT32(-42, s_gain);
    TEST_ASSERT_TRUE(s_enable);
    TEST_ASSERT_EQUAL_STRING("kept", s_label);
    /* A restored value is a change like any other, so the hooks ran. */
    TEST_ASSERT_EQUAL_UINT32(1U, s_rate_changes);
    TEST_ASSERT_EQUAL_UINT32(1U, s_enable_changes);
}

static void test_load_needs_a_store_and_something_in_it(void)
{
    setup();

    TEST_ASSERT_FALSE(dronecan_params_load());
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_loads);

    /* A store with nothing in it answers false too, and the values stay as initialized. */
    dronecan_params_set_store(&s_store);
    TEST_ASSERT_FALSE(dronecan_params_load());
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_loads);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_airspeed_scale);

    /* After an ERASE there is nothing left to load. */
    TEST_ASSERT_TRUE(dronecan_param_set_real(dronecan_param_by_name("airspeed_scale", 14), 2.0f));
    TEST_ASSERT_TRUE(dronecan_params_save());
    TEST_ASSERT_TRUE(dronecan_params_erase());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, s_airspeed_scale);
    TEST_ASSERT_FALSE(dronecan_params_load());
}

static void test_serialize_reports_a_capacity_it_cannot_fit(void)
{
    setup();
    uint8_t small[4];

    TEST_ASSERT_EQUAL_UINT16(0U, dronecan_params_serialize(small, sizeof(small)));
    TEST_ASSERT_EQUAL_UINT16(0U, dronecan_params_serialize(NULL, 64U));

    /* The whole table, with room to spare. */
    const uint16_t length = dronecan_params_serialize(s_blob, (uint16_t)sizeof(s_blob));
    TEST_ASSERT_TRUE(length > 0U);
    TEST_ASSERT_TRUE(length < DRONECAN_PARAM_BLOB_MAX);
}

static void test_deserialize_refuses_a_damaged_blob(void)
{
    setup();
    const uint16_t length = dronecan_params_serialize(s_blob, (uint16_t)sizeof(s_blob));
    TEST_ASSERT_TRUE(length > 0U);

    /* A good blob first, so the failures below are about the damage and not the content. */
    TEST_ASSERT_TRUE(dronecan_params_deserialize(s_blob, length));

    TEST_ASSERT_FALSE(dronecan_params_deserialize(s_blob, 1U));
    s_blob[0] = (uint8_t)(DRONECAN_PARAM_BLOB_FORMAT + 1U);
    TEST_ASSERT_FALSE(dronecan_params_deserialize(s_blob, length));
    s_blob[0] = DRONECAN_PARAM_BLOB_FORMAT;
    TEST_ASSERT_FALSE(dronecan_params_deserialize(s_blob, (uint16_t)(length - 1U)));
    TEST_ASSERT_FALSE(dronecan_params_deserialize(s_blob, (uint16_t)(length + 1U)));
    TEST_ASSERT_FALSE(dronecan_params_deserialize(NULL, length));
    TEST_ASSERT_FALSE(dronecan_params_deserialize(s_blob, 0U));

    /* An entry without a name cannot be stepped over, so the whole blob is refused. */
    s_blob[2] = 0U;
    TEST_ASSERT_FALSE(dronecan_params_deserialize(s_blob, length));
}

static void test_deserialize_skips_unknown_names_and_foreign_types(void)
{
    setup();
    const uint8_t boolean = 1U;
    const uint8_t real[4] = {0U, 0U, 0x40U, 0x40U}; /* 3.0f */
    const uint8_t text[3] = {2U, 'h', 'i'};

    uint16_t offset = blob_begin();
    offset = blob_add(offset, "nope", DRONECAN_PARAM_BOOL, &boolean, 1U);
    offset = blob_add(offset, "gain", DRONECAN_PARAM_REAL, real, 4U);
    offset = blob_add(offset, "label", DRONECAN_PARAM_STRING, text, 3U);

    TEST_ASSERT_TRUE(dronecan_params_deserialize(s_blob, offset));
    TEST_ASSERT_EQUAL_STRING("hi", s_label);
    /* The real sent for an int parameter was skipped, and the unknown name does not exist. */
    TEST_ASSERT_EQUAL_INT32(7, s_gain);
    TEST_ASSERT_NULL(dronecan_param_by_name("nope", 4U));
}

static void test_deserialize_keeps_the_value_it_cannot_accept(void)
{
    setup();
    const uint8_t big[4] = {0x88U, 0x13U, 0U, 0U}; /* 5000, past the declared maximum */

    uint16_t offset = blob_begin();
    offset = blob_add(offset, "gain", DRONECAN_PARAM_INT, big, 4U);

    /* The blob is fine, the value is not: the range check in the setter wins. */
    TEST_ASSERT_TRUE(dronecan_params_deserialize(s_blob, offset));
    TEST_ASSERT_EQUAL_INT32(7, s_gain);
}

/* A read only parameter is storage the firmware owns: the store restores it, which is what makes
 * it usable for a value the firmware itself found (dronecan_can_bitrate.h keeps the detected CAN
 * bit rate in one), while the service still refuses every write to it. */
static void test_deserialize_restores_a_read_only_parameter(void)
{
    setup();
    const uint8_t text[4] = {3U, 'n', 'e', 'w'};

    uint16_t offset = blob_begin();
    offset = blob_add(offset, "serial", DRONECAN_PARAM_STRING, text, sizeof(text));

    TEST_ASSERT_TRUE(dronecan_params_deserialize(s_blob, offset));
    TEST_ASSERT_EQUAL_STRING("new", s_serial);

    TEST_ASSERT_FALSE(dronecan_param_set_string(dronecan_param_by_name("serial", 6U), "x", 1U));
    TEST_ASSERT_EQUAL_STRING("new", s_serial);
}

/* ------------------------------------------------------- reference vectors */

/* Anything but the decoder's own encoder: the python payload goes in as it is. */
static void test_reference_requests_are_decoded(void)
{
    boot_node(false);

    s_airspeed_scale = 1.0f;
    s_enable = false;
    send_getset_payload(k_ref_set_real, sizeof(k_ref_set_real), false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_airspeed_scale);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_getset.value.real_value);

    send_getset_payload(k_ref_set_bool, sizeof(k_ref_set_bool), false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_TRUE(s_enable);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE, s_getset.value.union_tag);
    TEST_ASSERT_EQUAL_UINT8(1U, s_getset.value.boolean_value);

    send_getset_payload(k_ref_set_string, sizeof(k_ref_set_string), false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_STRING("hello world", s_label);

    /* An indexed request must not write, it only enumerates. */
    send_getset_payload(k_ref_set_int_by_index, sizeof(k_ref_set_int_by_index), false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_getset);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("label", s_getset.name.data, 5U);
    TEST_ASSERT_EQUAL_STRING("hello world", s_label);
}

static void test_reference_get_request_answers_every_field(void)
{
    boot_node(false);
    send_getset_payload(k_ref_get_by_name, sizeof(k_ref_get_by_name), false);
    pump_to_peer(8U);
    TEST_ASSERT_TRUE(s_got_getset);

    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE, s_getset.value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_getset.value.real_value);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, s_getset.default_value.real_value);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, s_getset.min_value.real_value);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, s_getset.max_value.real_value);
    TEST_ASSERT_EQUAL_UINT8(14U, s_getset.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("airspeed_scale", s_getset.name.data, 14U);
}

static void test_reference_vectors_round_trip(void)
{
    uint8_t payload[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];

    /* Request, get by name. */
    struct uavcan_protocol_param_GetSetRequest request = request_by_name("airspeed_scale");
    uint32_t len = uavcan_protocol_param_GetSetRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_get_by_name), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_get_by_name, payload, len);

    /* Request, set a real by name. */
    memset(&request, 0, sizeof(request));
    request.name.len = 14U;
    memcpy(request.name.data, "airspeed_scale", 14U);
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    request.value.real_value = 5.0f;
    len = uavcan_protocol_param_GetSetRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_set_real), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_set_real, payload, len);

    /* Request, set a string, the trailing name is what TAO truncates. */
    memset(&request, 0, sizeof(request));
    request.name.len = 5U;
    memcpy(request.name.data, "label", 5U);
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;
    request.value.string_value.len = 11U;
    memcpy(request.value.string_value.data, "hello world", 11U);
    len = uavcan_protocol_param_GetSetRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_set_string), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_set_string, payload, len);

    /* The same message without TAO keeps the name length prefix, so only the string value
     * part is shared with the vector. */
    len = uavcan_protocol_param_GetSetRequest_encode(&request, payload, false);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_set_string) + 1U, len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_set_string, payload, 14U);

    /* Request, no name at all. */
    memset(&request, 0, sizeof(request));
    request.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
    len = uavcan_protocol_param_GetSetRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(2U, len);

    /* Execute opcode. */
    struct uavcan_protocol_param_ExecuteOpcodeRequest opcode;
    memset(&opcode, 0, sizeof(opcode));
    len = uavcan_protocol_param_ExecuteOpcodeRequest_encode(&opcode, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_exec_save), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_exec_save, payload, len);

    opcode.opcode = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE;
    len = uavcan_protocol_param_ExecuteOpcodeRequest_encode(&opcode, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_exec_erase), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_exec_erase, payload, len);

    /* Response, every optional field present. The vector carries 12.5 where the bounds say
     * 0.1 .. 10: a value outside its declared range must still be reported as it is. */
    struct uavcan_protocol_param_GetSetResponse response;
    memset(&response, 0, sizeof(response));
    response.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    response.value.real_value = 12.5f;
    response.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    response.default_value.real_value = 1.0f;
    response.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
    response.max_value.real_value = 10.0f;
    response.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
    response.min_value.real_value = 0.1f;
    response.name.len = 14U;
    memcpy(response.name.data, "airspeed_scale", 14U);
    len = uavcan_protocol_param_GetSetResponse_encode(&response, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_res_real_full), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_res_real_full, payload, len);

    /* Response, string value and nothing else. */
    memset(&response, 0, sizeof(response));
    response.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;
    response.value.string_value.len = 8U;
    memcpy(response.value.string_value.data, "node one", 8U);
    response.name.len = 5U;
    memcpy(response.name.data, "label", 5U);
    len = uavcan_protocol_param_GetSetResponse_encode(&response, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_res_string), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_res_string, payload, len);

    /* Response, "no such parameter". */
    memset(&response, 0, sizeof(response));
    len = uavcan_protocol_param_GetSetResponse_encode(&response, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_res_empty), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_res_empty, payload, len);

    /* And the same vector decoded back, the direction the node sends. */
    CanardRxTransfer transfer;
    memset(&transfer, 0, sizeof(transfer));
    transfer.payload_head = (uint8_t *)k_ref_res_real_full;
    transfer.payload_len = (uint16_t)sizeof(k_ref_res_real_full);
    transfer.tao = true;
    memset(&response, 0, sizeof(response));
    TEST_ASSERT_FALSE(uavcan_protocol_param_GetSetResponse_decode(&transfer, &response));
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE, response.value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(12.5f, response.value.real_value);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, response.default_value.real_value);
    TEST_ASSERT_EQUAL_INT(UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE,
                          response.max_value.union_tag);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, response.max_value.real_value);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, response.min_value.real_value);
    TEST_ASSERT_EQUAL_UINT8(14U, response.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY("airspeed_scale", response.name.data, 14U);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lookup_is_exact_and_length_aware);
    RUN_TEST(test_index_access_follows_the_table_order);
    RUN_TEST(test_real_setter_range_and_change_hook);
    RUN_TEST(test_int_bool_and_string_setters);
    RUN_TEST(test_read_only_parameter_refuses_writes);
    RUN_TEST(test_reset_restores_defaults);
    RUN_TEST(test_install_clears_the_table);
    RUN_TEST(test_get_by_name_returns_every_field);
    RUN_TEST(test_get_by_name_without_optional_fields);
    RUN_TEST(test_unknown_parameter_answers_empty);
    RUN_TEST(test_get_by_index_returns_requested_entry);
    RUN_TEST(test_get_by_index_out_of_range_answers_empty);
    RUN_TEST(test_set_through_the_service);
    RUN_TEST(test_set_out_of_range_answers_the_current_value);
    RUN_TEST(test_set_with_a_foreign_type_is_ignored);
    RUN_TEST(test_read_only_set_is_refused);
    RUN_TEST(test_read_only_response_repeats_the_value_as_its_range);
    RUN_TEST(test_an_indexed_request_never_writes);
    RUN_TEST(test_canfd_request_is_answered_with_canfd);
    RUN_TEST(test_canfd_response_bytes_match_the_reference);
    RUN_TEST(test_execute_opcode_save_needs_a_store);
    RUN_TEST(test_execute_opcode_erase_restores_defaults);
    RUN_TEST(test_execute_opcode_rejects_an_unknown_opcode);
    RUN_TEST(test_handler_lookup_covers_both_services);
    RUN_TEST(test_save_then_load_restores_every_type);
    RUN_TEST(test_load_needs_a_store_and_something_in_it);
    RUN_TEST(test_serialize_reports_a_capacity_it_cannot_fit);
    RUN_TEST(test_deserialize_refuses_a_damaged_blob);
    RUN_TEST(test_deserialize_skips_unknown_names_and_foreign_types);
    RUN_TEST(test_deserialize_keeps_the_value_it_cannot_accept);
    RUN_TEST(test_deserialize_restores_a_read_only_parameter);
    RUN_TEST(test_reference_requests_are_decoded);
    RUN_TEST(test_reference_get_request_answers_every_field);
    RUN_TEST(test_reference_vectors_round_trip);
    return UNITY_END();
}
