#include "unity.h"

#include "dronecan_flash_layout.h"

static void test_geometry(void)
{
    TEST_ASSERT_EQUAL_UINT32(0x08000000UL, DRONECAN_FLASH_BASE);
    TEST_ASSERT_EQUAL_UINT32(256UL * 1024UL, DRONECAN_FLASH_SIZE);
    TEST_ASSERT_EQUAL_UINT32(2UL * 1024UL, DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(128UL, DRONECAN_FLASH_PAGE_COUNT);
    TEST_ASSERT_EQUAL_UINT32(0x20000UL, DRONECAN_FLASH_BANK_SIZE);
    TEST_ASSERT_EQUAL_UINT32(8UL, DRONECAN_FLASH_PROGRAM_UNIT);
}

/* Golden addresses: changing the map must be a deliberate act, not a refactor side effect. */
static void test_map(void)
{
    TEST_ASSERT_EQUAL_UINT32(0x08000000UL, DRONECAN_OTA_BOOT_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08004000UL, DRONECAN_OTA_SLOT_BASE(0));
    TEST_ASSERT_EQUAL_UINT32(0x08020000UL, DRONECAN_OTA_SLOT_BASE(1));
    TEST_ASSERT_EQUAL_UINT32(0x0803C000UL, DRONECAN_OTA_PARAMS_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x0803C000UL, DRONECAN_OTA_SLOT_LIMIT(1));
    TEST_ASSERT_EQUAL_UINT32(0x0803FFFFUL, DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE - 1UL);
}

/* No unassigned flash: the four regions are contiguous and cover the whole chip. */
static void test_map_covers_the_whole_flash(void)
{
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BOOT_SIZE,
                             DRONECAN_OTA_SLOT_BASE(0));
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_SLOT_LIMIT(0), DRONECAN_OTA_SLOT_BASE(1));
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_SLOT_LIMIT(1), DRONECAN_OTA_PARAMS_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE,
                             DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_SIZE,
                             DRONECAN_OTA_BOOT_SIZE + (2UL * DRONECAN_OTA_SLOT_SIZE) +
                                 DRONECAN_OTA_PARAMS_SIZE);
}

/* Config sits in the last pages of flash and runs to the very end. */
static void test_params_are_at_the_end_of_flash(void)
{
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE,
                             DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE);
}

/* A slot that crosses 0x08020000 cannot be written while the other bank executes. */
static void test_slots_stay_inside_one_bank(void)
{
    for (uint32_t bank = 0; bank < 2U; bank++)
    {
        const uint32_t bank_start = DRONECAN_FLASH_BASE + (bank * DRONECAN_FLASH_BANK_SIZE);
        const uint32_t bank_end = bank_start + DRONECAN_FLASH_BANK_SIZE;

        TEST_ASSERT_TRUE(DRONECAN_OTA_SLOT_BASE(bank) >= bank_start);
        TEST_ASSERT_TRUE(DRONECAN_OTA_SLOT_LIMIT(bank) <= bank_end);
    }
}

static void test_params_stay_outside_both_slots(void)
{
    TEST_ASSERT_TRUE(DRONECAN_OTA_PARAMS_BASE >= DRONECAN_OTA_SLOT_LIMIT(0));
    TEST_ASSERT_TRUE(DRONECAN_OTA_PARAMS_BASE >= DRONECAN_OTA_SLOT_LIMIT(1));
    TEST_ASSERT_TRUE((DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE) <=
                     (DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE));
    /* In bank 1: the write is read-while-write clean while slot A (bank 0) runs. */
    TEST_ASSERT_TRUE(DRONECAN_OTA_PARAMS_BASE >= (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE));
    TEST_ASSERT_TRUE(DRONECAN_OTA_PARAMS_SIZE >= (8UL * 1024UL));
    TEST_ASSERT_TRUE(DRONECAN_OTA_PARAMS_SIZE <= (16UL * 1024UL));
}

static void test_slot_and_params_are_page_aligned(void)
{
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_BOOT_SIZE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_SLOT_SIZE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_PARAMS_SIZE % DRONECAN_FLASH_PAGE);
    for (uint32_t bank = 0; bank < 2U; bank++)
    {
        TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_SLOT_BASE(bank) % DRONECAN_FLASH_PAGE);
    }
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_PARAMS_BASE % DRONECAN_FLASH_PAGE);
}

/* Both slots share one size constant, so an image that fits A fits B. */
static void test_slots_are_the_same_size_and_do_not_overlap(void)
{
    TEST_ASSERT_TRUE(DRONECAN_OTA_SLOT_LIMIT(0) <= DRONECAN_OTA_SLOT_BASE(1));
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_SLOT_LIMIT(0) - DRONECAN_OTA_SLOT_BASE(0),
                             DRONECAN_OTA_SLOT_LIMIT(1) - DRONECAN_OTA_SLOT_BASE(1));
}

/* Today the image is 15.6 KB (Release) / 28.2 KB (Debug); a slot needs real headroom on top. */
static void test_slot_leaves_room_to_grow(void)
{
    TEST_ASSERT_TRUE(DRONECAN_OTA_SLOT_SIZE >= (42UL * 1024UL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_geometry);
    RUN_TEST(test_map);
    RUN_TEST(test_map_covers_the_whole_flash);
    RUN_TEST(test_params_are_at_the_end_of_flash);
    RUN_TEST(test_slots_stay_inside_one_bank);
    RUN_TEST(test_params_stay_outside_both_slots);
    RUN_TEST(test_slot_and_params_are_page_aligned);
    RUN_TEST(test_slots_are_the_same_size_and_do_not_overlap);
    RUN_TEST(test_slot_leaves_room_to_grow);
    return UNITY_END();
}
