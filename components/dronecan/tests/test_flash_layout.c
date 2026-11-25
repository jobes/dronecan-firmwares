#include "unity.h"

#include "dronecan_flash_layout.h"

static void test_geometry(void)
{
    TEST_ASSERT_EQUAL_UINT32(0x08000000UL, DRONECAN_FLASH_BASE);
#if DRONECAN_STM32_FLASH_KB == 512
    TEST_ASSERT_EQUAL_UINT32(512UL * 1024UL, DRONECAN_FLASH_SIZE);
    TEST_ASSERT_EQUAL_UINT32(256UL, DRONECAN_FLASH_PAGE_COUNT);
    TEST_ASSERT_EQUAL_UINT32(0x40000UL, DRONECAN_FLASH_BANK_SIZE);
#else
    TEST_ASSERT_EQUAL_UINT32(256UL * 1024UL, DRONECAN_FLASH_SIZE);
    TEST_ASSERT_EQUAL_UINT32(128UL, DRONECAN_FLASH_PAGE_COUNT);
    TEST_ASSERT_EQUAL_UINT32(0x20000UL, DRONECAN_FLASH_BANK_SIZE);
#endif
    TEST_ASSERT_EQUAL_UINT32(2UL * 1024UL, DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(8UL, DRONECAN_FLASH_PROGRAM_UNIT);
}

/* Golden addresses: changing the map must be a deliberate act, not a refactor side effect. */
static void test_map(void)
{
    TEST_ASSERT_EQUAL_UINT32(0x08000000UL, DRONECAN_OTA_BOOT_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08003800UL, DRONECAN_OTA_STATE_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08004000UL, DRONECAN_OTA_APP_BASE);
#if DRONECAN_STM32_FLASH_KB == 512
    TEST_ASSERT_EQUAL_UINT32(0x0803C000UL, DRONECAN_OTA_PARAMS_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08040000UL, DRONECAN_OTA_OTHER_BOOT_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08043800UL, DRONECAN_OTA_OTHER_STATE_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08044000UL, DRONECAN_OTA_OTHER_APP_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x0807C000UL, DRONECAN_OTA_OTHER_PARAMS_BASE);
    TEST_ASSERT_EQUAL_UINT32(224UL * 1024UL, DRONECAN_OTA_IMAGE_MAX);
#else
    TEST_ASSERT_EQUAL_UINT32(0x0801C000UL, DRONECAN_OTA_PARAMS_BASE);

    TEST_ASSERT_EQUAL_UINT32(0x08020000UL, DRONECAN_OTA_OTHER_BOOT_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08023800UL, DRONECAN_OTA_OTHER_STATE_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x08024000UL, DRONECAN_OTA_OTHER_APP_BASE);
    TEST_ASSERT_EQUAL_UINT32(0x0803C000UL, DRONECAN_OTA_OTHER_PARAMS_BASE);

    TEST_ASSERT_EQUAL_UINT32(96UL * 1024UL, DRONECAN_OTA_IMAGE_MAX);
#endif
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_IMAGE_MAX, DRONECAN_OTA_APP_SIZE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_BANK_SIZE, DRONECAN_OTA_BANK_OFFSET);
}

/* One bank: boot (code and state page), image, parameters - contiguous and covering it exactly,
 * so no region crosses the bank boundary an erase is tied to. */
static void test_one_bank_is_covered_exactly(void)
{
    TEST_ASSERT_EQUAL_UINT32(14UL * 1024UL, DRONECAN_OTA_BOOT_CODE_SIZE);
    TEST_ASSERT_EQUAL_UINT32(2UL * 1024UL, DRONECAN_OTA_STATE_SIZE);
    TEST_ASSERT_EQUAL_UINT32(16UL * 1024UL, DRONECAN_OTA_BOOT_SIZE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BOOT_CODE_SIZE,
                             DRONECAN_OTA_STATE_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_STATE_BASE + DRONECAN_OTA_STATE_SIZE,
                             DRONECAN_OTA_APP_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_APP_BASE + DRONECAN_OTA_APP_SIZE,
                             DRONECAN_OTA_PARAMS_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE,
                             DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_BANK_SIZE,
                             DRONECAN_OTA_BOOT_SIZE + DRONECAN_OTA_APP_SIZE +
                                 DRONECAN_OTA_PARAMS_SIZE);
}

/* The two banks carry the same map, which is what lets one build run in either of them: a flip
 * moves the whole bank at once. */
static void test_the_banks_mirror_each_other(void)
{
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BANK_OFFSET,
                             DRONECAN_OTA_OTHER_BOOT_BASE - DRONECAN_OTA_BOOT_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BANK_OFFSET,
                             DRONECAN_OTA_OTHER_STATE_BASE - DRONECAN_OTA_STATE_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BANK_OFFSET,
                             DRONECAN_OTA_OTHER_APP_BASE - DRONECAN_OTA_APP_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_BANK_OFFSET,
                             DRONECAN_OTA_OTHER_PARAMS_BASE - DRONECAN_OTA_PARAMS_BASE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE,
                             DRONECAN_OTA_OTHER_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE);
}

static void test_regions_stay_inside_their_bank(void)
{
    const uint32_t bank_end = DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE;

    TEST_ASSERT_TRUE(DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BOOT_SIZE <= bank_end);
    TEST_ASSERT_TRUE(DRONECAN_OTA_APP_BASE + DRONECAN_OTA_APP_SIZE <= bank_end);
    TEST_ASSERT_TRUE(DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE == bank_end);
    TEST_ASSERT_TRUE(DRONECAN_OTA_OTHER_APP_BASE + DRONECAN_OTA_APP_SIZE <=
                     DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE);
}

static void test_regions_are_page_aligned(void)
{
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_BOOT_BASE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_BOOT_SIZE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_FLASH_PAGE, DRONECAN_OTA_STATE_SIZE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_APP_BASE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_IMAGE_MAX % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_PARAMS_BASE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_PARAMS_SIZE % DRONECAN_FLASH_PAGE);
    TEST_ASSERT_EQUAL_UINT32(0UL, DRONECAN_OTA_OTHER_APP_BASE % DRONECAN_FLASH_PAGE);
}

/* The Debug build of the air data firmwares is around 50 KB and the image maximum is what one
 * bank leaves for it: the update needs real headroom on top of today's image. */
static void test_image_maximum_leaves_room_to_grow(void)
{
    TEST_ASSERT_TRUE(DRONECAN_OTA_IMAGE_MAX >= (56UL * 1024UL));
}

/* Pages are numbered inside their bank, so the same offset has the same page in either bank. */
static void test_page_numbers_are_bank_relative(void)
{
    TEST_ASSERT_EQUAL_UINT32(0UL, dronecan_flash_page_number(DRONECAN_OTA_BOOT_BASE));
    TEST_ASSERT_EQUAL_UINT32(7UL, dronecan_flash_page_number(DRONECAN_OTA_STATE_BASE));
    TEST_ASSERT_EQUAL_UINT32(8UL, dronecan_flash_page_number(DRONECAN_OTA_APP_BASE));
    TEST_ASSERT_EQUAL_UINT32(8UL, dronecan_flash_page_number(DRONECAN_OTA_OTHER_APP_BASE));
    TEST_ASSERT_EQUAL_UINT32((DRONECAN_STM32_FLASH_KB == 512) ? 127UL : 63UL,
                             dronecan_flash_page_number(DRONECAN_OTA_PARAMS_BASE + (14UL * 1024UL)));
    TEST_ASSERT_EQUAL_UINT32(dronecan_flash_page_number(DRONECAN_OTA_STATE_BASE),
                             dronecan_flash_page_number(DRONECAN_OTA_OTHER_STATE_BASE));
    TEST_ASSERT_EQUAL_UINT32(dronecan_flash_page_number(DRONECAN_OTA_PARAMS_BASE),
                             dronecan_flash_page_number(DRONECAN_OTA_OTHER_PARAMS_BASE));
}

/* An erase takes the physical bank while reads, writes and the code fetch follow the swapped
 * address map, so the two disagree exactly when nSWAP_BANK is set. Measured on the board: with
 * the swap on, an erase of "bank 2" took the page visible at 0x0801F800, not the one at
 * 0x0803F800. */
static void test_the_swap_exchanges_the_physical_banks(void)
{
    TEST_ASSERT_EQUAL_UINT32(1UL, dronecan_flash_physical_bank(DRONECAN_OTA_APP_BASE, false));
    TEST_ASSERT_EQUAL_UINT32(2UL, dronecan_flash_physical_bank(DRONECAN_OTA_OTHER_APP_BASE, false));

    TEST_ASSERT_EQUAL_UINT32(2UL, dronecan_flash_physical_bank(DRONECAN_OTA_APP_BASE, true));
    TEST_ASSERT_EQUAL_UINT32(1UL, dronecan_flash_physical_bank(DRONECAN_OTA_OTHER_APP_BASE, true));

    TEST_ASSERT_EQUAL_UINT32(1UL, dronecan_flash_physical_bank(DRONECAN_OTA_BOOT_BASE, false));
    TEST_ASSERT_EQUAL_UINT32(2UL, dronecan_flash_physical_bank(DRONECAN_OTA_BOOT_BASE, true));
    TEST_ASSERT_EQUAL_UINT32(2UL, dronecan_flash_physical_bank(DRONECAN_OTA_OTHER_BOOT_BASE, false));
    TEST_ASSERT_EQUAL_UINT32(1UL, dronecan_flash_physical_bank(DRONECAN_OTA_OTHER_BOOT_BASE, true));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_geometry);
    RUN_TEST(test_map);
    RUN_TEST(test_one_bank_is_covered_exactly);
    RUN_TEST(test_the_banks_mirror_each_other);
    RUN_TEST(test_regions_stay_inside_their_bank);
    RUN_TEST(test_regions_are_page_aligned);
    RUN_TEST(test_image_maximum_leaves_room_to_grow);
    RUN_TEST(test_page_numbers_are_bank_relative);
    RUN_TEST(test_the_swap_exchanges_the_physical_banks);
    return UNITY_END();
}
