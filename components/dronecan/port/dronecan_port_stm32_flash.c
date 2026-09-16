#include "dronecan_port_stm32_flash.h"

#include <string.h>

#include "dronecan_config.h"
#include "dronecan_iwdg_stm32.h"
#include "dronecan_param_store.h"
#include "stm32g0xx_hal.h"

/* The store itself (the ring, the blob, the order of erase and program) is the core's, see
 * dronecan_param_store.h. This file is only the medium it works through: HAL flash for the pages
 * of the reserved params area, a memory read for load, and the watchdog widened around them. */

/* Watchdog budget while a flash operation runs. The main loop cannot kick during an erase
 * (HAL_FLASHEx_Erase polls the controller and never returns to it), so the medium widens the
 * period for the whole operation and arms the configured one again afterwards. 4000 ms covers
 * the eight page erases of an ERASE with an order of magnitude to spare, and the window in
 * which a hung node takes longer to reset is bounded by the operation itself. */
#define DRONECAN_FLASH_WATCHDOG_TIMEOUT_MS 4000U

/* Set by medium_begin(). The HAL refuses to erase or program while the controller is locked, so
 * an unlock that fails turns the whole operation into a failure instead of a silent no-op. */
static bool s_unlocked;

/* Flash is erased per page, and the page number the HAL takes is relative to the bank only
 * when the option bytes enable dual bank mode; without them it counts over the whole array.
 * The params area is the second half of the array in both modes, so the address is what the
 * arithmetic starts from. */
static void params_page(uint8_t slot, uint32_t *out_bank, uint32_t *out_page)
{
    const uint32_t address = DRONECAN_PARAM_RECORD_ADDRESS(slot);

    if ((FLASH->OPTR & FLASH_OPTR_DUAL_BANK) != 0U)
    {
        *out_bank = FLASH_BANK_2;
        *out_page = (address - (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE)) / DRONECAN_FLASH_PAGE;
    }
    else
    {
        *out_bank = FLASH_BANK_1;
        *out_page = (address - DRONECAN_FLASH_BASE) / DRONECAN_FLASH_PAGE;
    }
}

static void medium_begin(void)
{
    dronecan_iwdg_rearm_ms(DRONECAN_FLASH_WATCHDOG_TIMEOUT_MS);
    s_unlocked = HAL_FLASH_Unlock() == HAL_OK;
}

static void medium_end(void)
{
    (void)HAL_FLASH_Lock();
    dronecan_iwdg_rearm_ms(DRONECAN_WATCHDOG_TIMEOUT_MS);
}

/* The pages are read as memory: no HAL call, no buffer, and an erased page simply fails the
 * magic check. */
static bool medium_read(uint8_t slot, DroneCanParamRecord *out)
{
    return dronecan_param_record_parse((const uint8_t *)DRONECAN_PARAM_RECORD_ADDRESS(slot),
                                       DRONECAN_PARAM_RECORD_MAX_PAYLOAD, out);
}

static bool medium_erase(uint8_t slot)
{
    if (!s_unlocked)
    {
        return false;
    }

    uint32_t bank;
    uint32_t page;
    params_page(slot, &bank, &page);

    FLASH_EraseInitTypeDef erase;
    memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = bank;
    erase.Page = page;
    erase.NbPages = 1U;

    uint32_t faulty_page = 0U;
    return HAL_FLASHEx_Erase(&erase, &faulty_page) == HAL_OK;
}

/* Programs the built record. The tail unit of a record is not a whole double word, so the
 * missing bytes are programed as erased (the page was just erased and the last unit is what
 * completes it). */
static bool medium_program(uint8_t slot, const uint8_t *record, uint16_t record_len)
{
    if (!s_unlocked)
    {
        return false;
    }

    const uint32_t address = DRONECAN_PARAM_RECORD_ADDRESS(slot);
    const uint16_t program_len = dronecan_param_record_pad(record_len);

    for (uint16_t offset = 0U; offset < program_len; offset += DRONECAN_FLASH_PROGRAM_UNIT)
    {
        uint8_t unit[DRONECAN_FLASH_PROGRAM_UNIT];
        memset(unit, 0xFF, sizeof(unit));
        if (offset < record_len)
        {
            uint16_t copy = (uint16_t)(record_len - offset);
            if (copy > sizeof(unit))
            {
                copy = (uint16_t)sizeof(unit);
            }
            memcpy(unit, &record[offset], copy);
        }

        uint64_t word = 0U;
        memcpy(&word, unit, sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + offset, word) != HAL_OK)
        {
            return false;
        }
    }
    return true;
}

const DroneCanParamMedium dronecan_param_medium_stm32_flash = {
    .begin = medium_begin,
    .end = medium_end,
    .read = medium_read,
    .erase = medium_erase,
    .program = medium_program,
};
