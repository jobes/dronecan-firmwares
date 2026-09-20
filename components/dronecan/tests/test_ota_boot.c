#include "unity.h"

#include <string.h>

#include "dronecan_crc64.h"
#include "dronecan_ota_boot.h"
#include "dronecan_ota_record.h"

/* The boot decision over an in-memory flash. The fake behaves like the hardware: the array is
 * the physical flash and the bank swap decides which half an address lands in, so a flip really
 * moves what the next boot sees and the tests can assert where a boot lands. */

#define FLASH_SIZE DRONECAN_FLASH_SIZE

static uint8_t s_flash[FLASH_SIZE];
static bool s_swap;

static uint32_t s_copy_calls;
static uint32_t s_copy_fail_at; /* 1 based, 0 = never */
static uint32_t s_write_other_calls;
static uint32_t s_write_other_fail_at;
static uint32_t s_clear_other_calls;
static uint32_t s_swap_calls;

static uint32_t physical(uint32_t address)
{
    uint32_t offset = address - DRONECAN_FLASH_BASE;
    return (offset + (s_swap ? DRONECAN_FLASH_BANK_SIZE : 0UL)) % FLASH_SIZE;
}

static void fill(uint32_t address, uint32_t length, uint8_t value)
{
    memset(&s_flash[physical(address)], value, length);
}

static void fill_image(uint32_t address, uint32_t length, uint8_t seed)
{
    uint8_t *bytes = &s_flash[physical(address)];
    for (uint32_t i = 0U; i < length; i++)
    {
        bytes[i] = (uint8_t)(seed + i);
    }
}

static bool region_is(uint32_t address, uint32_t length, uint8_t seed)
{
    const uint8_t *bytes = &s_flash[physical(address)];
    for (uint32_t i = 0U; i < length; i++)
    {
        if (bytes[i] != (uint8_t)(seed + i))
        {
            return false;
        }
    }
    return true;
}

static bool record_read_at(uint32_t base, DroneCanOtaRecord *out)
{
    return dronecan_ota_record_parse(&s_flash[physical(base)], out);
}

static bool record_read(DroneCanOtaRecord *out)
{
    return record_read_at(DRONECAN_OTA_STATE_BASE, out);
}

static bool record_write(const DroneCanOtaRecord *record)
{
    dronecan_ota_record_build(&s_flash[physical(DRONECAN_OTA_STATE_BASE)], record);
    return true;
}

static bool record_clear(void)
{
    fill(DRONECAN_OTA_STATE_BASE, DRONECAN_OTA_STATE_SIZE, 0xFFU);
    return true;
}

static bool record_write_other(const DroneCanOtaRecord *record)
{
    s_write_other_calls++;
    if (s_write_other_calls == s_write_other_fail_at)
    {
        return false;
    }
    dronecan_ota_record_build(&s_flash[physical(DRONECAN_OTA_OTHER_STATE_BASE)], record);
    return true;
}

static bool record_clear_other(void)
{
    s_clear_other_calls++;
    fill(DRONECAN_OTA_OTHER_STATE_BASE, DRONECAN_OTA_STATE_SIZE, 0xFFU);
    return true;
}

/* A copy that erase-programs like the flash does, with one addressable failure to stand in for a
 * power loss. Source and destination never overlap. */
static bool region_copy(uint32_t destination, uint32_t source, uint32_t length)
{
    s_copy_calls++;
    if (s_copy_calls == s_copy_fail_at)
    {
        return false;
    }

    for (uint32_t offset = 0U; offset < length; offset += DRONECAN_FLASH_PAGE)
    {
        const uint32_t remaining = length - offset;
        const uint32_t chunk = (remaining < DRONECAN_FLASH_PAGE) ? remaining : DRONECAN_FLASH_PAGE;
        memmove(&s_flash[physical(destination) + offset], &s_flash[physical(source) + offset],
                chunk);
    }
    return true;
}

static bool image_ok(uint32_t base, uint32_t length, uint64_t crc64)
{
    if ((length == 0U) || (length > DRONECAN_OTA_IMAGE_MAX))
    {
        return false;
    }
    return dronecan_crc64_we(&s_flash[physical(base)], length) == crc64;
}

static bool swap_enabled(void)
{
    return s_swap;
}

static bool swap_set(bool enable)
{
    s_swap_calls++;
    s_swap = enable;
    return true;
}

static const DroneCanOtaBootOps s_ops = {
    .read = record_read,
    .write = record_write,
    .clear = record_clear,
    .write_other = record_write_other,
    .clear_other = record_clear_other,
    .copy = region_copy,
    .image_ok = image_ok,
    .swap_enabled = swap_enabled,
    .swap_set = swap_set,
};

static void setup(void)
{
    memset(s_flash, 0xFF, sizeof(s_flash));
    s_swap = false;
    s_copy_calls = 0U;
    s_copy_fail_at = 0U;
    s_write_other_calls = 0U;
    s_write_other_fail_at = 0U;
    s_clear_other_calls = 0U;
    s_swap_calls = 0U;
}

static bool has_record(void)
{
    DroneCanOtaRecord record;
    return record_read(&record);
}

static void write_record(uint32_t state, uint32_t image_len, uint32_t attempts, uint64_t crc64)
{
    DroneCanOtaRecord record;
    memset(&record, 0, sizeof(record));
    record.state = state;
    record.image_len = image_len;
    record.attempts = attempts;
    record.crc64 = crc64;
    record_write(&record);
}

#define JOINT_IMAGE_LEN 5000U
#define PREVIOUS_IMAGE_LEN 3000U

/* What a download into the other bank looks like when it has arrived: the image bytes and the
 * record the application leaves behind, CRC included. */
static void download_into_other_bank(void)
{
    fill_image(DRONECAN_OTA_OTHER_APP_BASE, JOINT_IMAGE_LEN, 0x30U);
    write_record(DRONECAN_OTA_STATE_INSTALL, JOINT_IMAGE_LEN, 0U,
                 dronecan_crc64_we(&s_flash[physical(DRONECAN_OTA_OTHER_APP_BASE)],
                                   JOINT_IMAGE_LEN));
}

/* The bank a boot starts in, with a running image, bootloader and parameters in it. */
static void run_bank_with_image(uint8_t image_seed)
{
    fill_image(DRONECAN_OTA_BOOT_BASE, DRONECAN_OTA_BOOT_SIZE, 0x77U);
    fill_image(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, image_seed);
    fill_image(DRONECAN_OTA_PARAMS_BASE, DRONECAN_OTA_PARAMS_SIZE, 0x88U);
}

/* --------------------------------------------------------------------------------------------- */

static void test_the_record_round_trips(void)
{
    DroneCanOtaRecord written;
    memset(&written, 0, sizeof(written));
    written.state = DRONECAN_OTA_STATE_INSTALL;
    written.image_len = 1234U;
    written.attempts = 2U;
    written.crc64 = 0x1122334455667788ULL;

    uint8_t bytes[DRONECAN_OTA_RECORD_SIZE];
    dronecan_ota_record_build(bytes, &written);
    TEST_ASSERT_EQUAL_UINT32(0x44U, bytes[0]);
    TEST_ASSERT_EQUAL_UINT32(0x4FU, bytes[1]);
    TEST_ASSERT_EQUAL_UINT32(0x54U, bytes[2]);
    TEST_ASSERT_EQUAL_UINT32(0x41U, bytes[3]);

    DroneCanOtaRecord parsed;
    memset(&parsed, 0, sizeof(parsed));
    TEST_ASSERT_TRUE(dronecan_ota_record_parse(bytes, &parsed));
    TEST_ASSERT_EQUAL_UINT32(written.state, parsed.state);
    TEST_ASSERT_EQUAL_UINT32(written.image_len, parsed.image_len);
    TEST_ASSERT_EQUAL_UINT32(written.attempts, parsed.attempts);
    TEST_ASSERT_EQUAL_UINT64(written.crc64, parsed.crc64);
}

static void test_an_erased_page_and_a_damaged_record_are_the_same(void)
{
    DroneCanOtaRecord record;
    memset(&record, 0, sizeof(record));

    memset(&s_flash[physical(DRONECAN_OTA_STATE_BASE)], 0xFF, DRONECAN_OTA_RECORD_SIZE);
    TEST_ASSERT_FALSE(dronecan_ota_record_parse(&s_flash[physical(DRONECAN_OTA_STATE_BASE)],
                                                &record));

    /* Right magic, an image longer than the region. */
    write_record(DRONECAN_OTA_STATE_INSTALL, DRONECAN_OTA_IMAGE_MAX + 1U, 0U, 0U);
    TEST_ASSERT_FALSE(record_read(&record));

    /* An unknown state. */
    write_record(99U, 1024U, 0U, 0U);
    TEST_ASSERT_FALSE(record_read(&record));

    /* More boots than an unconfirmed image can have. */
    write_record(DRONECAN_OTA_STATE_UNCONFIRMED, 1024U, DRONECAN_OTA_BOOT_ATTEMPTS + 1U, 0U);
    TEST_ASSERT_FALSE(record_read(&record));
}

static void test_no_record_means_nothing_to_do(void)
{
    setup();
    run_bank_with_image(0xA0U);

    dronecan_ota_boot_apply(&s_ops);

    TEST_ASSERT_FALSE(s_swap);
    TEST_ASSERT_EQUAL_UINT32(0U, s_copy_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_swap_calls);
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));
}

/* The whole point: the image the download left in the other bank is what runs after the flip,
 * the image it replaced is still where it was (that is the rollback), and the bank that is
 * flipped to can boot and carries the parameters. */
static void test_an_install_lands_in_the_other_bank_and_prepares_it(void)
{
    setup();
    run_bank_with_image(0xA0U);
    download_into_other_bank();

    dronecan_ota_boot_apply(&s_ops);

    TEST_ASSERT_TRUE(s_swap);
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, JOINT_IMAGE_LEN, 0x30U));
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_OTHER_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));

    /* The boot region and the parameters were copied, so the bank that is now at the flash base
     * can start and finds the configuration. The state page is part of the boot region and holds
     * the record written after the copy, so only the code half still carries the pattern. */
    TEST_ASSERT_TRUE(
        region_is(DRONECAN_OTA_BOOT_BASE, DRONECAN_OTA_BOOT_CODE_SIZE, 0x77U));
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_PARAMS_BASE, DRONECAN_OTA_PARAMS_SIZE, 0x88U));

    /* This bank's own record is the probation, and the one it replaced is gone. */
    DroneCanOtaRecord record;
    TEST_ASSERT_TRUE(record_read(&record));
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_STATE_UNCONFIRMED, record.state);
    TEST_ASSERT_EQUAL_UINT32(JOINT_IMAGE_LEN, record.image_len);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BOOT_ATTEMPTS, record.attempts);
    TEST_ASSERT_EQUAL_UINT64(
        dronecan_crc64_we(&s_flash[physical(DRONECAN_OTA_APP_BASE)], JOINT_IMAGE_LEN),
        record.crc64);
    TEST_ASSERT_FALSE(record_read_at(DRONECAN_OTA_OTHER_STATE_BASE, &record));
}

static void test_an_image_that_does_not_hold_up_costs_the_update_only(void)
{
    setup();
    run_bank_with_image(0xA0U);
    download_into_other_bank();

    /* One byte of the downloaded image changes: the flip must not happen. */
    s_flash[physical(DRONECAN_OTA_OTHER_APP_BASE) + 100U] ^= 0x5AU;
    dronecan_ota_boot_apply(&s_ops);

    TEST_ASSERT_FALSE(s_swap);
    TEST_ASSERT_EQUAL_UINT32(0U, s_copy_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_swap_calls);
    TEST_ASSERT_FALSE(has_record());
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));
}

static void test_a_power_loss_while_preparing_the_other_bank_repeats_itself(void)
{
    setup();
    run_bank_with_image(0xA0U);
    download_into_other_bank();

    s_copy_fail_at = 1U;
    dronecan_ota_boot_apply(&s_ops);
    TEST_ASSERT_FALSE(s_swap);
    TEST_ASSERT_TRUE(has_record());
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));

    s_copy_fail_at = 0U;
    dronecan_ota_boot_apply(&s_ops);
    TEST_ASSERT_TRUE(s_swap);
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, JOINT_IMAGE_LEN, 0x30U));
}

static void test_a_power_loss_before_the_flip_leaves_the_running_image_in_place(void)
{
    setup();
    run_bank_with_image(0xA0U);
    download_into_other_bank();

    /* Both copies went through, the record of the other bank did not. */
    s_write_other_fail_at = 1U;
    dronecan_ota_boot_apply(&s_ops);

    TEST_ASSERT_FALSE(s_swap);
    TEST_ASSERT_TRUE(has_record());
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));

    s_write_other_fail_at = 0U;
    dronecan_ota_boot_apply(&s_ops);
    TEST_ASSERT_TRUE(s_swap);
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, JOINT_IMAGE_LEN, 0x30U));
}

static void test_an_unconfirmed_image_spends_its_boots_and_is_flipped_back(void)
{
    setup();
    s_swap = true;
    fill_image(DRONECAN_OTA_APP_BASE, JOINT_IMAGE_LEN, 0x30U);
    fill_image(DRONECAN_OTA_OTHER_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U);
    write_record(DRONECAN_OTA_STATE_UNCONFIRMED, JOINT_IMAGE_LEN, 2U, 0U);

    DroneCanOtaRecord record;
    dronecan_ota_boot_apply(&s_ops);
    TEST_ASSERT_TRUE(record_read(&record));
    TEST_ASSERT_EQUAL_UINT32(1U, record.attempts);
    TEST_ASSERT_TRUE(s_swap);

    dronecan_ota_boot_apply(&s_ops);
    TEST_ASSERT_TRUE(record_read(&record));
    TEST_ASSERT_EQUAL_UINT32(0U, record.attempts);

    /* The last boot was not confirmed: back to the image that ran before, which is trusted
     * again because it has no record. */
    dronecan_ota_boot_apply(&s_ops);
    TEST_ASSERT_FALSE(s_swap);
    TEST_ASSERT_FALSE(has_record());
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));
    TEST_ASSERT_EQUAL_UINT32(1U, s_clear_other_calls);
    TEST_ASSERT_EQUAL_UINT32(1U, s_swap_calls);
}

static void test_a_revert_flips_back_without_spending_a_boot(void)
{
    setup();
    s_swap = true;
    fill_image(DRONECAN_OTA_APP_BASE, JOINT_IMAGE_LEN, 0x30U);
    fill_image(DRONECAN_OTA_OTHER_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U);
    write_record(DRONECAN_OTA_STATE_REVERT, JOINT_IMAGE_LEN, 0U, 0U);

    dronecan_ota_boot_apply(&s_ops);

    TEST_ASSERT_FALSE(s_swap);
    TEST_ASSERT_FALSE(has_record());
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U));
}

/* A flip back goes to the bank that has the previous image, so the record of the bank that comes
 * up has to be gone before it is flipped in: that is what makes it trusted again. */
static void test_a_flip_back_clears_the_record_it_lands_on(void)
{
    setup();
    s_swap = true;
    fill_image(DRONECAN_OTA_APP_BASE, JOINT_IMAGE_LEN, 0x30U);
    fill_image(DRONECAN_OTA_OTHER_APP_BASE, PREVIOUS_IMAGE_LEN, 0xA0U);
    write_record(DRONECAN_OTA_STATE_UNCONFIRMED, JOINT_IMAGE_LEN, 0U, 0U);

    dronecan_ota_boot_apply(&s_ops);

    TEST_ASSERT_FALSE(s_swap);
    DroneCanOtaRecord record;
    TEST_ASSERT_FALSE(record_read(&record));
    TEST_ASSERT_TRUE(region_is(DRONECAN_OTA_OTHER_APP_BASE, JOINT_IMAGE_LEN, 0x30U));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_record_round_trips);
    RUN_TEST(test_an_erased_page_and_a_damaged_record_are_the_same);
    RUN_TEST(test_no_record_means_nothing_to_do);
    RUN_TEST(test_an_install_lands_in_the_other_bank_and_prepares_it);
    RUN_TEST(test_an_image_that_does_not_hold_up_costs_the_update_only);
    RUN_TEST(test_a_power_loss_while_preparing_the_other_bank_repeats_itself);
    RUN_TEST(test_a_power_loss_before_the_flip_leaves_the_running_image_in_place);
    RUN_TEST(test_an_unconfirmed_image_spends_its_boots_and_is_flipped_back);
    RUN_TEST(test_a_revert_flips_back_without_spending_a_boot);
    RUN_TEST(test_a_flip_back_clears_the_record_it_lands_on);
    return UNITY_END();
}
