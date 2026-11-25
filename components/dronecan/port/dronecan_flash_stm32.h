#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "dronecan_flash_layout.h"
#include "stm32g0xx_hal.h"

/* The two flash operations the ports share: turning an address into the (bank, page) pair
 * HAL_FLASHEx_Erase() wants, and erasing exactly one page. HAL only, no component state, so both
 * the parameter medium (port/dronecan_port_stm32_flash.c) and the update target
 * (port/dronecan_port_stm32_ota.c) use them instead of repeating the bank arithmetic. */

/* Dual bank mode numbers the pages from the start of their bank, single bank mode numbers them
 * over the whole array: the page number follows from the address either way. */
static inline void dronecan_flash_page_of(uint32_t address, uint32_t *out_bank, uint32_t *out_page)
{
    /* nSWAP_BANK is active low. An erase takes the physical bank, while reads, writes and the
     * code fetch follow the swapped address map, so the two disagree whenever it is set - see
     * dronecan_flash_physical_bank(). */
    /* 512 KB parts are always dual bank; DUAL_BANK selects the mode only on CC. */
    const bool bank_swap = ((FLASH->OPTR & FLASH_OPTR_nSWAP_BANK) == 0U) &&
                           ((DRONECAN_STM32_FLASH_KB == 512) ||
                            ((FLASH->OPTR & FLASH_OPTR_DUAL_BANK) != 0U));

    *out_bank = (dronecan_flash_physical_bank(address, bank_swap) == 2U) ? FLASH_BANK_2
                                                                         : FLASH_BANK_1;
    *out_page = dronecan_flash_page_number(address);
}

/* Erases the page the address is in. The caller has unlocked the flash. */
static inline bool dronecan_flash_erase_page(uint32_t address)
{
    uint32_t bank;
    uint32_t page;
    dronecan_flash_page_of(address, &bank, &page);

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = bank;
    erase.Page = page;
    erase.NbPages = 1U;

    uint32_t faulty_page = 0U;
    return HAL_FLASHEx_Erase(&erase, &faulty_page) == HAL_OK;
}

/* Programs length bytes in 64 bit units. The tail unit of a chunk that is not a whole number of
 * units is padded with erased bytes, which is what a just erased page holds. The caller has
 * unlocked the flash. */
static inline bool dronecan_flash_program(uint32_t address, const uint8_t *data, uint32_t length)
{
    for (uint32_t offset = 0U; offset < length; offset += DRONECAN_FLASH_PROGRAM_UNIT)
    {
        uint8_t unit[DRONECAN_FLASH_PROGRAM_UNIT];
        for (uint32_t i = 0U; i < sizeof(unit); i++)
        {
            unit[i] = 0xFFU;
        }

        const uint32_t remaining = length - offset;
        const uint32_t copy = (remaining < sizeof(unit)) ? remaining : (uint32_t)sizeof(unit);
        for (uint32_t i = 0U; i < copy; i++)
        {
            unit[i] = data[offset + i];
        }

        uint64_t word = 0U;
        for (uint32_t i = 0U; i < sizeof(word); i++)
        {
            word |= (uint64_t)unit[i] << (8U * i);
        }
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + offset, word) != HAL_OK)
        {
            return false;
        }
    }
    return true;
}
