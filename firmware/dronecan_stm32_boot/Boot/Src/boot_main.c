#include <stdbool.h>
#include <stdint.h>

#include "dronecan_crc64.h"
#include "dronecan_flash_stm32.h"
#include "dronecan_iwdg.h"
#include "dronecan_ota_boot.h"
#include "dronecan_ota_record.h"
#include "stm32g0xx_hal.h"

/* The bootloader of the STM32G0B1 board, and the only image that is never updated over the bus:
 * it applies the update record (dronecan_ota_boot.c) and then starts the application.
 *
 * It has no DroneCAN stack, so the download itself is the application's (dronecan_ota.c). The
 * bootloader's whole job is the part an application cannot do to itself: making the bank an
 * update landed in bootable, flipping the bank swap over to it, and flipping back when the image
 * there never proves that it works.
 *
 * See components/dronecan/README.md, Firmware update. */

/* The watchdog is re-armed before the application starts, so an application that hangs before it
 * arms its own (or one that faults and ends in the startup file's Default_Handler loop) resets
 * into this bootloader instead of hanging forever. That reset is what makes the boot attempt
 * counter of an unconfirmed image run down. It is armed here as well, so a bootloader that gets
 * stuck while it writes flash is retried too. */
#define BOOT_WATCHDOG_TIMEOUT_MS 4000U

#define IWDG_START_KEY 0xCCCCU
#define IWDG_UNLOCK_KEY 0x5555U
#define IWDG_RELOAD_KEY 0xAAAAU

/* HAL_Init() enables the SysTick interrupt (HAL_GetTick is what the flash driver's timeouts
 * use). The interrupt handler is the bootloader's own, because the one in Core/Src belongs to
 * the application and pulls in the peripheral handles. */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* RM0444 order: enable, unlock, the divider and reload, wait for the update, reload. */
static void watchdog_arm(uint32_t timeout_ms)
{
    const DroneCanIwdgTiming timing = dronecan_iwdg_timing(timeout_ms);

    IWDG->KR = IWDG_START_KEY;
    IWDG->KR = IWDG_UNLOCK_KEY;
    IWDG->PR = timing.prescaler;
    IWDG->RLR = timing.reload;
    while (IWDG->SR != 0U)
    {
    }
    IWDG->KR = IWDG_RELOAD_KEY;
}

static void watchdog_kick(void)
{
    IWDG->KR = IWDG_RELOAD_KEY;
}

static bool flash_unlock(void)
{
    return HAL_FLASH_Unlock() == HAL_OK;
}

static void flash_lock(void)
{
    (void)HAL_FLASH_Lock();
}

static bool record_read(DroneCanOtaRecord *out)
{
    return dronecan_ota_record_parse((const uint8_t *)DRONECAN_OTA_STATE_BASE, out);
}

static bool record_clear(void)
{
    if (!flash_unlock())
    {
        return false;
    }
    const bool ok = dronecan_flash_erase_page(DRONECAN_OTA_STATE_BASE);
    flash_lock();
    return ok;
}

static bool record_write(const DroneCanOtaRecord *record)
{
    uint8_t bytes[DRONECAN_OTA_RECORD_SIZE];
    dronecan_ota_record_build(bytes, record);

    if (!flash_unlock())
    {
        return false;
    }
    bool ok = dronecan_flash_erase_page(DRONECAN_OTA_STATE_BASE);
    if (ok)
    {
        ok = dronecan_flash_program(DRONECAN_OTA_STATE_BASE, bytes, sizeof(bytes));
    }
    flash_lock();
    return ok;
}

/* The record of the other bank, which is what the bank flipped to reads about itself. */
static bool record_write_other(const DroneCanOtaRecord *record)
{
    uint8_t bytes[DRONECAN_OTA_RECORD_SIZE];
    dronecan_ota_record_build(bytes, record);

    if (!flash_unlock())
    {
        return false;
    }
    bool ok = dronecan_flash_erase_page(DRONECAN_OTA_OTHER_STATE_BASE);
    if (ok)
    {
        ok = dronecan_flash_program(DRONECAN_OTA_OTHER_STATE_BASE, bytes, sizeof(bytes));
    }
    flash_lock();
    return ok;
}

/* Erasing it is what makes the image the rollback returns to a trusted one: no record, nothing
 * to do on the next boot. */
static bool record_clear_other(void)
{
    if (!flash_unlock())
    {
        return false;
    }
    const bool ok = dronecan_flash_erase_page(DRONECAN_OTA_OTHER_STATE_BASE);
    flash_lock();
    return ok;
}

/* Page by page: erase the destination page, program it from the source, kick the watchdog. The
 * CPU stalls while a page is erased or programmed (~25 ms), which is why the kicks in between
 * are what keeps a warmed up watchdog from resetting the board in the middle of an install. */
static bool image_copy(uint32_t destination, uint32_t source, uint32_t length)
{
    if (!flash_unlock())
    {
        return false;
    }

    bool ok = true;
    for (uint32_t offset = 0U; ok && (offset < length); offset += DRONECAN_FLASH_PAGE)
    {
        watchdog_kick();

        const uint32_t remaining = length - offset;
        const uint32_t chunk = (remaining < DRONECAN_FLASH_PAGE) ? remaining : DRONECAN_FLASH_PAGE;

        ok = dronecan_flash_erase_page(destination + offset) &&
             dronecan_flash_program(destination + offset, (const uint8_t *)(source + offset), chunk);
    }

    flash_lock();
    return ok;
}

/* The first two words of an image are its initial stack pointer and its reset vector, so an
 * image starts with a stack inside RAM and a thumb address inside the app region. An erased
 * region and half of an installed image both fail that. */
static bool image_is_startable(uint32_t base)
{
    extern const uint8_t _estack[];
    const uint32_t ram_end = (uint32_t)_estack;

    const uint32_t stack = *(const volatile uint32_t *)base;
    const uint32_t entry = *(const volatile uint32_t *)(base + 4U);

    if ((stack < 0x20000000U) || (stack > ram_end) || ((entry & 1U) == 0U))
    {
        return false;
    }

    const uint32_t reset_handler = entry & ~1U;
    /* The image is linked at the application base and runs there whichever bank the flash base
     * maps to, so its reset vector points into that region - not into the region the image
     * physically sits in while it waits for the flip. */
    return (reset_handler >= DRONECAN_OTA_APP_BASE) &&
           (reset_handler < (DRONECAN_OTA_APP_BASE + DRONECAN_OTA_APP_SIZE));
}

/* The image an install flips to is checked here, while a bad one can still be dropped: the
 * record carries the CRC of what the download wrote into the flash. */
static bool image_ok(uint32_t base, uint32_t length, uint64_t crc64)
{
    return image_is_startable(base) && (dronecan_crc64_we((const void *)base, length) == crc64);
}

/* nSWAP_BANK is active low: 0 maps the other bank at the flash base. */
static bool swap_enabled(void)
{
    return (FLASH->OPTR & FLASH_OPTR_nSWAP_BANK) == 0U;
}

/* The whole point of the update: one option byte decides which bank the reset vector runs, so
 * installing an image is a bit change instead of a copy. Launching the option byte reload resets
 * the chip - on success this never returns. */
static bool swap_set(bool enable)
{
    if (enable == swap_enabled())
    {
        return true;
    }

    FLASH_OBProgramInitTypeDef options = {0};
    options.OptionType = OPTIONBYTE_USER;
    options.USERType = OB_USER_BANK_SWAP;
    options.USERConfig = enable ? OB_USER_DUALBANK_SWAP_ENABLE : OB_USER_DUALBANK_SWAP_DISABLE;

    (void)HAL_FLASH_Unlock();
    (void)HAL_FLASH_OB_Unlock();
    /* HAL_FLASH_OB_Unlock() reports an error when the area was already unlocked, so the lock bit
     * itself is what decides whether the write can go through. */
    if (((FLASH->CR & FLASH_CR_OPTLOCK) != 0U) || (HAL_FLASHEx_OBProgram(&options) != HAL_OK))
    {
        flash_lock();
        return false;
    }

    (void)HAL_FLASH_OB_Launch();
    return false;
}

static void start_image(uint32_t base)
{
    const uint32_t stack = *(const volatile uint32_t *)base;
    const uint32_t entry = *(const volatile uint32_t *)(base + 4U);

    __disable_irq();

    /* The application moves its own vector table from SystemInit() (VECT_TAB_OFFSET in the board
     * build); this covers an image that does not. */
    SCB->VTOR = base;

    watchdog_arm(BOOT_WATCHDOG_TIMEOUT_MS);

    /* A reset enters the application with interrupts enabled, so the bootloader has to hand over
     * the same state: PRIMASK survives the jump, and masked interrupts freeze the application's
     * clock (uwTick, and every deadline built on it) at zero. */
    __enable_irq();

    __set_MSP(stack);
    ((void (*)(void))entry)();

    for (;;)
    {
    }
}

int main(void)
{
    HAL_Init();

    /* Before the first flash write, so a bootloader stuck in one is retried as well. */
    watchdog_arm(BOOT_WATCHDOG_TIMEOUT_MS);

    const DroneCanOtaBootOps ops = {
        .read = record_read,
        .write = record_write,
        .clear = record_clear,
        .write_other = record_write_other,
        .clear_other = record_clear_other,
        .copy = image_copy,
        .image_ok = image_ok,
        .swap_enabled = swap_enabled,
        .swap_set = swap_set,
    };
    dronecan_ota_boot_apply(&ops);

    if (image_is_startable(DRONECAN_OTA_APP_BASE))
    {
        start_image(DRONECAN_OTA_APP_BASE);
    }

    /* No image to start: stay here, with the watchdog running, so the board keeps resetting
     * into the bootloader instead of hanging. Recovery is a debugger (the bootloader is at the
     * reset vector and never erases itself), which is also why this loop is safe to reach. */
    for (;;)
    {
        watchdog_kick();
    }
}
