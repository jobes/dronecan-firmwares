#pragma once

#include <stdint.h>

/* The DroneCAN unique id is 128 bit, the hardware behind it is usually shorter: 96 bit on an
 * STM32. A port that has only `filled` bytes completes the field with this hash of what it
 * did supply, so the id never reads as "undefined" (all zeros, see
 * uavcan.protocol.HardwareVersion) and never changes for one device. Hash the hardware bytes
 * only: server/Entry and a GCS key a device on this id, so the firmware version must not be
 * part of it.
 *
 * HAL free on purpose, like dronecan_iwdg.h: tests/test_services.c pins the rule. */
static inline void dronecan_unique_id_complete(uint8_t out[16], uint8_t filled)
{
    if ((filled == 0U) || (filled >= 16U))
    {
        return;
    }

    /* FNV-1a 32, the hash the DNA request jitter uses. */
    for (uint8_t round = 0U, at = filled; at < 16U; round++, at = (uint8_t)(at + 4U))
    {
        uint32_t hash = 2166136261UL ^ (uint32_t)round;

        for (uint8_t i = 0U; i < filled; i++)
        {
            hash ^= out[i];
            hash *= 16777619UL;
        }

        for (uint8_t k = 0U; (k < 4U) && ((uint8_t)(at + k) < 16U); k++)
        {
            out[at + k] = (uint8_t)(hash >> (8U * k));
        }
    }
}
