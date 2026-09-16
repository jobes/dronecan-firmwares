#include "unity.h"

#include <string.h>

#include "dronecan_param_store.h"

/* The flash record is what stands between a power loss and a lost configuration, and the ring
 * order is what makes an interrupted save harmless, so both are pinned here. Everything is
 * HAL free: the port supplies the erase and the program. */

static uint8_t s_page[DRONECAN_FLASH_PAGE];

static void setup(void)
{
    memset(s_page, 0xFF, sizeof(s_page));
}

/* The medium the generic store is tested through: one array element per slot, i.e. what a flash
 * page holds in RAM, so the whole ring (erase, program, fallback) runs on the host. A real port
 * only has to provide these four operations. */
static uint8_t s_slots[DRONECAN_PARAM_RECORD_SLOTS][DRONECAN_FLASH_PAGE];
static uint32_t s_media_begins;
static uint32_t s_media_ends;
static bool s_erase_fails;
static bool s_program_fails;

static bool medium_read(uint8_t slot, DroneCanParamRecord *out)
{
    return dronecan_param_record_parse(s_slots[slot], DRONECAN_PARAM_RECORD_MAX_PAYLOAD, out);
}

static bool medium_erase(uint8_t slot)
{
    if (s_erase_fails)
    {
        return false;
    }
    memset(s_slots[slot], 0xFF, sizeof(s_slots[slot]));
    return true;
}

static bool medium_program(uint8_t slot, const uint8_t *record, uint16_t record_len)
{
    if (s_program_fails)
    {
        return false;
    }
    memcpy(s_slots[slot], record, record_len);
    return true;
}

static void medium_begin(void)
{
    s_media_begins++;
}

static void medium_end(void)
{
    s_media_ends++;
}

static const DroneCanParamMedium s_medium = {
    .begin = medium_begin,
    .end = medium_end,
    .read = medium_read,
    .erase = medium_erase,
    .program = medium_program,
};

/* The values a save round trips: the store serializes the installed table, so the table has to
 * exist for the tests below. */
static float s_gain;
static int32_t s_period_ms;

static const DroneCanParamDescriptor s_params[] = {
    {
        .name = "gain",
        .type = DRONECAN_PARAM_REAL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.real = 1.0f},
        .value = &s_gain,
    },
    {
        .name = "period_ms",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_HAS_MAX,
        .max_value = {.integer = 1000},
        .value = &s_period_ms,
    },
};

static void setup_medium(void)
{
    memset(s_slots, 0xFF, sizeof(s_slots));
    s_media_begins = 0U;
    s_media_ends = 0U;
    s_erase_fails = false;
    s_program_fails = false;
    s_gain = 0.0f;
    s_period_ms = 0;

    dronecan_params_install(s_params, (uint16_t)(sizeof(s_params) / sizeof(s_params[0])));
    dronecan_params_set_store(&dronecan_param_store);
    dronecan_param_store_attach(&s_medium);
}

static void test_an_erased_page_holds_no_record(void)
{
    setup();
    DroneCanParamRecord record;

    TEST_ASSERT_FALSE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));
}

static void test_round_trip(void)
{
    setup();
    static const uint8_t payload[5] = {1U, 2U, 3U, 4U, 5U};
    dronecan_param_record_build(s_page, 7U, payload, sizeof(payload));

    DroneCanParamRecord record;
    TEST_ASSERT_TRUE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));
    TEST_ASSERT_EQUAL_UINT8(7U, record.sequence);
    TEST_ASSERT_EQUAL_UINT16(sizeof(payload), record.payload_len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, record.payload, sizeof(payload));
    /* Built records stop after the payload, the medium pads what it programs. */
    TEST_ASSERT_EQUAL_UINT8(0xFFU, s_page[DRONECAN_PARAM_RECORD_HEADER_SIZE + sizeof(payload)]);
}

static void test_crc_covers_the_payload(void)
{
    setup();
    static const uint8_t payload[4] = {9U, 9U, 9U, 9U};
    dronecan_param_record_build(s_page, 1U, payload, sizeof(payload));

    DroneCanParamRecord record;
    TEST_ASSERT_TRUE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));

    /* A single flipped payload bit is what a partly written record looks like. */
    s_page[DRONECAN_PARAM_RECORD_HEADER_SIZE + 1U] ^= 0x08U;
    TEST_ASSERT_FALSE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));

    /* The sequence is part of the CRC too: it is what the ring orders by, so a damaged one
     * must not turn an old record into the newest. */
    s_page[DRONECAN_PARAM_RECORD_HEADER_SIZE + 1U] ^= 0x08U;
    s_page[4] ^= 0x01U;
    TEST_ASSERT_FALSE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));

    s_page[4] ^= 0x01U;
    s_page[5] ^= 0x01U;
    TEST_ASSERT_FALSE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));
}

static void test_structurally_invalid_records_are_refused(void)
{
    setup();
    static const uint8_t payload[3] = {1U, 2U, 3U};
    DroneCanParamRecord record;

    dronecan_param_record_build(s_page, 0U, payload, sizeof(payload));

    /* Empty payload. */
    s_page[5] = 0U;
    s_page[6] = 0U;
    TEST_ASSERT_FALSE(
        dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD, &record));

    /* Longer than the medium allows, the caller caps it. */
    dronecan_param_record_build(s_page, 0U, payload, sizeof(payload));
    TEST_ASSERT_FALSE(dronecan_param_record_parse(s_page, 2U, &record));

    /* Wrong magic, and NULL arguments. */
    TEST_ASSERT_FALSE(dronecan_param_record_parse(s_page, DRONECAN_PARAM_RECORD_MAX_PAYLOAD,
                                                  NULL));
    TEST_ASSERT_FALSE(dronecan_param_record_parse(NULL, DRONECAN_PARAM_RECORD_MAX_PAYLOAD,
                                                  &record));
}

static void test_record_size_is_padded_to_the_program_unit(void)
{
    /* Header is 9 bytes, so nothing is exact before 7 payload bytes. */
    TEST_ASSERT_EQUAL_UINT16(16U, dronecan_param_record_size(0U));
    TEST_ASSERT_EQUAL_UINT16(16U, dronecan_param_record_size(7U));
    TEST_ASSERT_EQUAL_UINT16(24U, dronecan_param_record_size(8U));
    TEST_ASSERT_EQUAL_UINT16(0U, dronecan_param_record_size(7U) % DRONECAN_FLASH_PROGRAM_UNIT);
    TEST_ASSERT_EQUAL_UINT16(0U, dronecan_param_record_size(0U) % DRONECAN_FLASH_PROGRAM_UNIT);

    /* The largest payload the record accepts fills a page exactly, so the ring can never
     * write past its slot. */
    TEST_ASSERT_EQUAL_UINT16(DRONECAN_FLASH_PAGE,
                             dronecan_param_record_size(DRONECAN_PARAM_RECORD_MAX_PAYLOAD));
}

static void test_slots_follow_the_sequence(void)
{
    /* A save lands in the slot after the record in force, never on top of it. */
    TEST_ASSERT_EQUAL_UINT8(0U, dronecan_param_record_slot(0U));
    TEST_ASSERT_EQUAL_UINT8(1U, dronecan_param_record_slot(1U));
    TEST_ASSERT_EQUAL_UINT8(7U, dronecan_param_record_slot(255U));
    TEST_ASSERT_EQUAL_UINT8(dronecan_param_record_slot(0U),
                            dronecan_param_record_slot(dronecan_param_record_next_sequence(255U)));
    TEST_ASSERT_EQUAL_UINT8(5U, dronecan_param_record_slot(DRONECAN_PARAM_RECORD_SLOTS + 5U));

    /* Every slot is one page inside the reserved area. */
    for (uint8_t slot = 0U; slot < DRONECAN_PARAM_RECORD_SLOTS; slot++)
    {
        const uint32_t address = DRONECAN_PARAM_RECORD_ADDRESS(slot);
        TEST_ASSERT_TRUE(address >= DRONECAN_OTA_PARAMS_BASE);
        TEST_ASSERT_TRUE((address + DRONECAN_FLASH_PAGE) <=
                         (DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE));
        TEST_ASSERT_EQUAL_UINT32(0U, address % DRONECAN_FLASH_PAGE);
    }
}

static void test_newest_is_the_last_written(void)
{
    const uint8_t sequences[4] = {0U, 1U, 2U, 3U};
    const bool valid[4] = {true, true, true, true};
    TEST_ASSERT_EQUAL_INT32(3, dronecan_param_record_newest(sequences, valid, 4U));

    /* A single valid record is the answer whatever its sequence is. */
    const uint8_t one[3] = {200U, 0U, 0U};
    const bool only_middle[3] = {false, true, false};
    TEST_ASSERT_EQUAL_INT32(1, dronecan_param_record_newest(one, only_middle, 3U));
}

static void test_newest_survives_the_sequence_wrap(void)
{
    /* 254, 255, 0, 1: the ring distance decides, not the numeric value. */
    const uint8_t sequences[4] = {254U, 255U, 0U, 1U};
    const bool valid[4] = {true, true, true, true};
    TEST_ASSERT_EQUAL_INT32(3, dronecan_param_record_newest(sequences, valid, 4U));

    const uint8_t wrapped[3] = {253U, 254U, 255U};
    const bool all[3] = {true, true, true};
    TEST_ASSERT_EQUAL_INT32(2, dronecan_param_record_newest(wrapped, all, 3U));
}

static void test_newest_over_every_ring_position(void)
{
    /* Property: for any run of consecutive sequences ending at last, last is the newest, no
     * matter where the run sits on the byte ring. */
    for (uint32_t last = 0U; last < 256U; last++)
    {
        uint8_t sequences[DRONECAN_PARAM_RECORD_SLOTS];
        bool valid[DRONECAN_PARAM_RECORD_SLOTS];
        for (uint8_t i = 0U; i < DRONECAN_PARAM_RECORD_SLOTS; i++)
        {
            sequences[i] = (uint8_t)(last - (DRONECAN_PARAM_RECORD_SLOTS - 1U - i));
            valid[i] = true;
        }
        TEST_ASSERT_EQUAL_INT32(DRONECAN_PARAM_RECORD_SLOTS - 1,
                                dronecan_param_record_newest(sequences, valid,
                                                             DRONECAN_PARAM_RECORD_SLOTS));
    }
}

static void test_a_damaged_newest_record_falls_back(void)
{
    /* Slot 6 was written after slot 5 and its page went bad: the record in force is the older
     * one, i.e. the configuration is not lost. */
    const uint8_t sequences[3] = {5U, 6U, 0U};
    const bool valid[3] = {true, false, false};
    TEST_ASSERT_EQUAL_INT32(0, dronecan_param_record_newest(sequences, valid, 3U));

    /* Nothing valid at all: no record, the firmware keeps its defaults. */
    const bool none[3] = {false, false, false};
    TEST_ASSERT_EQUAL_INT32(-1, dronecan_param_record_newest(sequences, none, 3U));
}

static void test_a_duplicate_sequence_keeps_the_first(void)
{
    /* Cannot happen with a monotonic counter, but the answer must not depend on scan order. */
    const uint8_t sequences[2] = {9U, 9U};
    const bool valid[2] = {true, true};
    TEST_ASSERT_EQUAL_INT32(0, dronecan_param_record_newest(sequences, valid, 2U));
}

static void test_save_and_load_round_trip(void)
{
    setup_medium();
    s_gain = 2.5f;
    s_period_ms = 300;
    TEST_ASSERT_TRUE(dronecan_param_store_save());

    /* Load overwrites whatever RAM holds, that is the point of the store. */
    s_gain = 0.0f;
    s_period_ms = 0;
    TEST_ASSERT_TRUE(dronecan_param_store_load());
    TEST_ASSERT_EQUAL_FLOAT(2.5f, s_gain);
    TEST_ASSERT_EQUAL_INT32(300, s_period_ms);

    /* The medium was opened once and closed once, for the erase and the program together. */
    TEST_ASSERT_EQUAL_UINT32(1U, s_media_begins);
    TEST_ASSERT_EQUAL_UINT32(1U, s_media_ends);
}

static void test_a_save_never_overwrites_the_record_in_force(void)
{
    setup_medium();
    for (int32_t value = 0; value < 3; value++)
    {
        s_period_ms = value;
        TEST_ASSERT_TRUE(dronecan_param_store_save());
    }

    /* Consecutive slots, the first three of the ring. */
    for (uint8_t slot = 0U; slot < 3U; slot++)
    {
        DroneCanParamRecord record;
        TEST_ASSERT_TRUE(dronecan_param_record_parse(s_slots[slot],
                                                     DRONECAN_PARAM_RECORD_MAX_PAYLOAD,
                                                     &record));
        TEST_ASSERT_EQUAL_UINT8(slot, record.sequence);
    }

    TEST_ASSERT_TRUE(dronecan_param_store_load());
    TEST_ASSERT_EQUAL_INT32(2, s_period_ms);
}

static void test_an_interrupted_save_keeps_the_previous_config(void)
{
    setup_medium();
    s_period_ms = 111;
    TEST_ASSERT_TRUE(dronecan_param_store_save());

    /* Power lost between the erase and the program: the new slot holds nothing and the record
     * in force is untouched. */
    s_period_ms = 222;
    s_program_fails = true;
    TEST_ASSERT_FALSE(dronecan_param_store_save());
    s_program_fails = false;

    s_period_ms = 0;
    TEST_ASSERT_TRUE(dronecan_param_store_load());
    TEST_ASSERT_EQUAL_INT32(111, s_period_ms);
}

static void test_a_damaged_slot_falls_back(void)
{
    setup_medium();
    s_period_ms = 111;
    TEST_ASSERT_TRUE(dronecan_param_store_save());
    s_period_ms = 222;
    TEST_ASSERT_TRUE(dronecan_param_store_save());

    /* The page written last went bad: the ring answers with the record before it. */
    memset(s_slots[1], 0xFF, DRONECAN_PARAM_RECORD_HEADER_SIZE);

    s_period_ms = 0;
    TEST_ASSERT_TRUE(dronecan_param_store_load());
    TEST_ASSERT_EQUAL_INT32(111, s_period_ms);
}

static void test_erase_empties_the_store(void)
{
    setup_medium();
    TEST_ASSERT_TRUE(dronecan_param_store_save());
    TEST_ASSERT_TRUE(dronecan_param_store_erase());
    TEST_ASSERT_FALSE(dronecan_param_store_load());

    /* Every slot in one operation, so the hooks bracket all of them. */
    TEST_ASSERT_EQUAL_UINT32(2U, s_media_begins);
    TEST_ASSERT_EQUAL_UINT32(2U, s_media_ends);
}

static void test_a_failed_operation_is_reported(void)
{
    setup_medium();
    s_erase_fails = true;
    TEST_ASSERT_FALSE(dronecan_param_store_erase());

    /* A medium that fails is still opened and closed, and the hooks are balanced. */
    TEST_ASSERT_EQUAL_UINT32(s_media_begins, s_media_ends);
    TEST_ASSERT_EQUAL_UINT32(1U, s_media_begins);
}

static void test_without_a_medium_the_store_refuses(void)
{
    setup_medium();
    dronecan_param_store_attach(NULL);
    TEST_ASSERT_FALSE(dronecan_param_store_save());
    TEST_ASSERT_FALSE(dronecan_param_store_load());
    TEST_ASSERT_FALSE(dronecan_param_store_erase());
    TEST_ASSERT_EQUAL_UINT32(0U, s_media_begins);

    /* Attaching a medium again is all it takes. */
    dronecan_param_store_attach(&s_medium);
    TEST_ASSERT_TRUE(dronecan_param_store_save());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_an_erased_page_holds_no_record);
    RUN_TEST(test_round_trip);
    RUN_TEST(test_crc_covers_the_payload);
    RUN_TEST(test_structurally_invalid_records_are_refused);
    RUN_TEST(test_record_size_is_padded_to_the_program_unit);
    RUN_TEST(test_slots_follow_the_sequence);
    RUN_TEST(test_newest_is_the_last_written);
    RUN_TEST(test_newest_survives_the_sequence_wrap);
    RUN_TEST(test_newest_over_every_ring_position);
    RUN_TEST(test_a_damaged_newest_record_falls_back);
    RUN_TEST(test_a_duplicate_sequence_keeps_the_first);
    RUN_TEST(test_save_and_load_round_trip);
    RUN_TEST(test_a_save_never_overwrites_the_record_in_force);
    RUN_TEST(test_an_interrupted_save_keeps_the_previous_config);
    RUN_TEST(test_a_damaged_slot_falls_back);
    RUN_TEST(test_erase_empties_the_store);
    RUN_TEST(test_a_failed_operation_is_reported);
    RUN_TEST(test_without_a_medium_the_store_refuses);
    return UNITY_END();
}
