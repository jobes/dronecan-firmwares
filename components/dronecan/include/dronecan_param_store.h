#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "dronecan_params.h"

/* Geometry of the parameter area: page size, program unit and where the area sits. That is a
 * board property, so the board exports a layout header of its own and the build points
 * DRONECAN_FLASH_LAYOUT_HEADER at it (board/stm32g0b1 does), the same way DRONECAN_CONFIG_HEADER
 * points the configuration at a firmware's file. */
#if !defined(DRONECAN_FLASH_LAYOUT_HEADER)
#error "point DRONECAN_FLASH_LAYOUT_HEADER at the board's flash layout header"
#endif
#include DRONECAN_FLASH_LAYOUT_HEADER

#if !defined(DRONECAN_FLASH_PAGE) || !defined(DRONECAN_FLASH_PROGRAM_UNIT) || \
    !defined(DRONECAN_OTA_PARAMS_BASE) || !defined(DRONECAN_OTA_PARAMS_SIZE)
#error "the flash layout must define DRONECAN_FLASH_PAGE, DRONECAN_FLASH_PROGRAM_UNIT, DRONECAN_OTA_PARAMS_BASE and DRONECAN_OTA_PARAMS_SIZE"
#endif

/* On-flash parameter record, the storage half of the parameter service. The params area is
 * used as a ring of one record per page: a save erases the page the next sequence number maps
 * to and programs the record there, so the record in force stays intact until its successor
 * is complete. A power loss in between costs the newest change, never the whole configuration,
 * and a corrupt page falls back to the previous record instead of erasing the parameters.
 *
 * Little endian byte by byte, header 9 bytes:
 *   0  magic    u32   DRONECAN_PARAM_RECORD_MAGIC
 *   4  sequence u8    wraps at 256, the newest record is the one every other one lies behind
 *   5  length   u16   payload bytes, at most DRONECAN_PARAM_RECORD_MAX_PAYLOAD
 *   7  crc16    u16   over the sequence, the length and the payload
 *   9  payload        the core's parameter blob, see dronecan_params.h
 *
 * An erased page reads 0xFF, which fails the magic check, so "no record yet" and "damaged
 * record" are the same, harmless answer. Nothing here touches the hardware: the ring and the
 * blob are medium independent, a platform only provides the operations below. */

#define DRONECAN_PARAM_RECORD_MAGIC 0x52415044UL /* "DPAR" */
#define DRONECAN_PARAM_RECORD_HEADER_SIZE 9U
#define DRONECAN_PARAM_RECORD_MAX_PAYLOAD \
    (DRONECAN_FLASH_PAGE - DRONECAN_PARAM_RECORD_HEADER_SIZE)

/* One page per record, so the ring length follows from the reserved area. */
#define DRONECAN_PARAM_RECORD_SLOTS (DRONECAN_OTA_PARAMS_SIZE / DRONECAN_FLASH_PAGE)

/* Where slot n lives. Slot 0 is the first page of the params area. */
#define DRONECAN_PARAM_RECORD_ADDRESS(slot) \
    (DRONECAN_OTA_PARAMS_BASE + ((uint32_t)(slot) * DRONECAN_FLASH_PAGE))

typedef struct
{
    uint8_t sequence;
    uint16_t payload_len;
    uint16_t crc;
    const uint8_t *payload;
} DroneCanParamRecord;

_Static_assert(DRONECAN_PARAM_RECORD_SLOTS >= 2U, "the ring needs a previous record to fall back on");
_Static_assert(DRONECAN_PARAM_RECORD_MAX_PAYLOAD > 0U, "a record must hold a payload");

/* The field the ring is ordered by, so it only counts up. */
uint8_t dronecan_param_record_next_sequence(uint8_t sequence);

/* Slot a sequence number maps to. Consecutive sequences hit consecutive slots, which is what
 * keeps the record in force alive across a save. */
uint8_t dronecan_param_record_slot(uint8_t sequence);

/* Bytes the medium has to program for a record with this payload: header, payload and the
 * fill up to the flash program unit. */
uint16_t dronecan_param_record_size(uint16_t payload_len);

/* Rounds a length up to the flash program unit, which is what a medium programs in: the tail
 * unit is whatever the built record no longer covers, i.e. erased bytes. */
uint16_t dronecan_param_record_pad(uint16_t length);

/* Writes header and payload, i.e. DRONECAN_PARAM_RECORD_HEADER_SIZE + payload_len bytes; the
 * padding dronecan_param_record_size() adds is the medium's business. */
void dronecan_param_record_build(uint8_t *out, uint8_t sequence, const uint8_t *payload,
                                 uint16_t payload_len);

/* False when the record is erased, damaged or claims more than max_payload bytes. out->payload
 * points into the caller's buffer, nothing is copied. */
bool dronecan_param_record_parse(const uint8_t *record, uint16_t max_payload,
                                 DroneCanParamRecord *out);

/* Index of the newest valid record, or -1 when there is none. Distances are compared on the
 * byte ring, so the sequence wrapping at 256 does not matter. */
int32_t dronecan_param_record_newest(const uint8_t *sequences, const bool *valid, uint8_t count);

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), the one the DSDL toolchain uses for transfers
 * too - no reason to invent a second one. */
uint16_t dronecan_param_record_crc16(const uint8_t *data, uint16_t length);

/* The hardware half, one implementation per platform (port/dronecan_port_<platform>_flash.c):
 * everything above is medium independent and needs exactly these operations. The slot address
 * comes from the layout, see DRONECAN_PARAM_RECORD_ADDRESS(). */
typedef struct
{
    /* Optional (NULL allowed). Called once before the first erase of an operation and once after
     * the last one: a flash operation blocks the main loop and cannot kick the watchdog, so a
     * platform widens the timeout here and narrows it back (the STM32 port does). */
    void (*begin)(void);
    void (*end)(void);
    /* Required. Reads the slot into *out, false when it holds no valid record. out->payload
     * points either into the medium (a memory mapped flash reads the pages as memory) or into a
     * buffer the next read reuses, so it is only valid until the next read. */
    bool (*read)(uint8_t slot, DroneCanParamRecord *out);
    /* Required. Erases one slot, i.e. one page. */
    bool (*erase)(uint8_t slot);
    /* Required. Programs the record the builder wrote, record_len bytes (header + payload), at
     * the slot. Padding to DRONECAN_FLASH_PROGRAM_UNIT is the medium's business. */
    bool (*program)(uint8_t slot, const uint8_t *record, uint16_t record_len);
} DroneCanParamMedium;

/* The medium every operation below goes through. Call it before dronecan_init(), NULL clears
 * it: without one save() and load() fail and erase() leaves the storage alone. */
void dronecan_param_store_attach(const DroneCanParamMedium *medium);

/* The store over the attached medium, for dronecan_params_set_store(). */
extern const DroneCanParamStore dronecan_param_store;

/* The three operations behind it, for a firmware that builds its own store. */
bool dronecan_param_store_save(void);
bool dronecan_param_store_erase(void);
bool dronecan_param_store_load(void);
