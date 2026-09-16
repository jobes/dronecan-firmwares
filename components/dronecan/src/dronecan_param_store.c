#include "dronecan_param_store.h"

#include <string.h>

static uint16_t crc16_add(uint16_t crc, const uint8_t *data, uint16_t length)
{
    for (uint16_t i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((uint16_t)(crc << 1U) ^ 0x1021U)
                                          : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

uint16_t dronecan_param_record_crc16(const uint8_t *data, uint16_t length)
{
    return crc16_add(0xFFFFU, data, length);
}

/* Sequence, length and payload: the CRC covers everything the ring is ordered by and
 * everything it hands out, so a half written header cannot pass as a good record. */
static uint16_t record_crc(uint8_t sequence, uint16_t payload_len, const uint8_t *payload)
{
    const uint8_t prefix[3] = {sequence, (uint8_t)(payload_len & 0xFFU),
                               (uint8_t)(payload_len >> 8U)};
    return crc16_add(crc16_add(0xFFFFU, prefix, sizeof(prefix)), payload, payload_len);
}

uint8_t dronecan_param_record_next_sequence(uint8_t sequence)
{
    return (uint8_t)(sequence + 1U);
}

uint8_t dronecan_param_record_slot(uint8_t sequence)
{
    return (uint8_t)(sequence % DRONECAN_PARAM_RECORD_SLOTS);
}

uint16_t dronecan_param_record_pad(uint16_t length)
{
    const uint16_t remainder = (uint16_t)(length % DRONECAN_FLASH_PROGRAM_UNIT);
    if (remainder == 0U)
    {
        return length;
    }
    return (uint16_t)(length + (DRONECAN_FLASH_PROGRAM_UNIT - remainder));
}

uint16_t dronecan_param_record_size(uint16_t payload_len)
{
    return dronecan_param_record_pad((uint16_t)(DRONECAN_PARAM_RECORD_HEADER_SIZE + payload_len));
}

static void put_u16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xFFU);
    out[1] = (uint8_t)(value >> 8U);
}

static void put_u32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xFFU);
    out[1] = (uint8_t)((value >> 8U) & 0xFFU);
    out[2] = (uint8_t)((value >> 16U) & 0xFFU);
    out[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static uint16_t get_u16(const uint8_t *in)
{
    return (uint16_t)((uint16_t)in[0] | (uint16_t)((uint16_t)in[1] << 8U));
}

static uint32_t get_u32(const uint8_t *in)
{
    return (uint32_t)in[0] | ((uint32_t)in[1] << 8U) | ((uint32_t)in[2] << 16U) |
           ((uint32_t)in[3] << 24U);
}

void dronecan_param_record_build(uint8_t *out, uint8_t sequence, const uint8_t *payload,
                                 uint16_t payload_len)
{
    /* Header and payload only: the medium pads what it programs, so out only has to hold
     * DRONECAN_PARAM_RECORD_HEADER_SIZE + payload_len bytes. */
    put_u32(out, DRONECAN_PARAM_RECORD_MAGIC);
    out[4] = sequence;
    put_u16(&out[5], payload_len);
    put_u16(&out[7], record_crc(sequence, payload_len, payload));
    memcpy(&out[DRONECAN_PARAM_RECORD_HEADER_SIZE], payload, payload_len);
}

bool dronecan_param_record_parse(const uint8_t *record, uint16_t max_payload,
                                 DroneCanParamRecord *out)
{
    if ((record == NULL) || (out == NULL))
    {
        return false;
    }
    if (get_u32(record) != DRONECAN_PARAM_RECORD_MAGIC)
    {
        return false;
    }

    const uint16_t payload_len = get_u16(&record[5]);
    if ((payload_len == 0U) || (payload_len > max_payload))
    {
        return false;
    }
    if (record_crc(record[4], payload_len, &record[DRONECAN_PARAM_RECORD_HEADER_SIZE]) !=
        get_u16(&record[7]))
    {
        return false;
    }

    out->sequence = record[4];
    out->payload_len = payload_len;
    out->crc = get_u16(&record[7]);
    out->payload = &record[DRONECAN_PARAM_RECORD_HEADER_SIZE];
    return true;
}

int32_t dronecan_param_record_newest(const uint8_t *sequences, const bool *valid, uint8_t count)
{
    int32_t newest = -1;

    for (uint8_t i = 0U; i < count; i++)
    {
        if (!valid[i])
        {
            continue;
        }
        if (newest < 0)
        {
            newest = (int32_t)i;
            continue;
        }

        /* Forward distance on the byte ring: a value below 128 means i lies ahead of the
         * current pick, i.e. i was written later. 0 means a duplicate sequence, and the first
         * one wins so the answer does not depend on the scan order. */
        const uint8_t distance = (uint8_t)(sequences[i] - sequences[newest]);
        if ((distance > 0U) && (distance < 0x80U))
        {
            newest = (int32_t)i;
        }
    }
    return newest;
}

/* The blob and the framed record, static because the sizes are fixed and the stack of a sensor
 * node is tight. Platform independent: only the medium below touches the hardware. */
static uint8_t s_blob[DRONECAN_PARAM_BLOB_MAX];
static uint8_t s_record[DRONECAN_PARAM_RECORD_HEADER_SIZE + DRONECAN_PARAM_BLOB_MAX];
static const DroneCanParamMedium *s_medium;

_Static_assert((DRONECAN_PARAM_RECORD_HEADER_SIZE + DRONECAN_PARAM_BLOB_MAX) <=
                   DRONECAN_FLASH_PAGE,
               "a record with the largest blob must fit one slot");

void dronecan_param_store_attach(const DroneCanParamMedium *medium)
{
    s_medium = medium;
}

/* read, erase and program are what the store is built on; begin and end are the optional hooks,
 * so a medium without them is still a medium. */
static bool medium_ready(void)
{
    return (s_medium != NULL) && (s_medium->read != NULL) && (s_medium->erase != NULL) &&
           (s_medium->program != NULL);
}

static void medium_begin(void)
{
    if ((s_medium != NULL) && (s_medium->begin != NULL))
    {
        s_medium->begin();
    }
}

static void medium_end(void)
{
    if ((s_medium != NULL) && (s_medium->end != NULL))
    {
        s_medium->end();
    }
}

/* Sequence numbers and validity of every slot. The newest valid one is the record in force. */
static int32_t newest_record(uint8_t *sequences)
{
    bool valid[DRONECAN_PARAM_RECORD_SLOTS];

    for (uint8_t slot = 0U; slot < DRONECAN_PARAM_RECORD_SLOTS; slot++)
    {
        DroneCanParamRecord record;
        valid[slot] = s_medium->read(slot, &record);
        sequences[slot] = valid[slot] ? record.sequence : 0U;
    }
    return dronecan_param_record_newest(sequences, valid, DRONECAN_PARAM_RECORD_SLOTS);
}

/* Erase the next slot, then program it, with the medium's hooks around both. */
static bool write_record(uint8_t sequence, uint16_t payload_len)
{
    const uint8_t slot = dronecan_param_record_slot(sequence);
    bool ok;

    dronecan_param_record_build(s_record, sequence, s_blob, payload_len);

    medium_begin();
    ok = s_medium->erase(slot) &&
         s_medium->program(slot, s_record,
                           (uint16_t)(DRONECAN_PARAM_RECORD_HEADER_SIZE + payload_len));
    medium_end();
    return ok;
}

bool dronecan_param_store_load(void)
{
    if (!medium_ready())
    {
        return false;
    }

    uint8_t sequences[DRONECAN_PARAM_RECORD_SLOTS];
    const int32_t newest = newest_record(sequences);
    if (newest < 0)
    {
        return false;
    }

    DroneCanParamRecord record;
    if (!s_medium->read((uint8_t)newest, &record))
    {
        return false;
    }
    return dronecan_params_deserialize(record.payload, record.payload_len);
}

bool dronecan_param_store_save(void)
{
    if (!medium_ready())
    {
        return false;
    }

    uint8_t sequences[DRONECAN_PARAM_RECORD_SLOTS];
    const int32_t newest = newest_record(sequences);

    const uint16_t payload_len = dronecan_params_serialize(s_blob, (uint16_t)sizeof(s_blob));
    if (payload_len == 0U)
    {
        return false;
    }

    /* A slot after the newest one, so the record in force is still there if this write is
     * interrupted. Without any valid record the ring starts at sequence 0. */
    const uint8_t sequence =
        (newest < 0) ? 0U : dronecan_param_record_next_sequence(sequences[newest]);
    return write_record(sequence, payload_len);
}

bool dronecan_param_store_erase(void)
{
    if (!medium_ready())
    {
        return false;
    }

    bool ok = true;

    medium_begin();
    /* Every slot, and the remaining ones even after a failure: a page that will not erase must
     * not leave the older records behind. */
    for (uint8_t slot = 0U; slot < DRONECAN_PARAM_RECORD_SLOTS; slot++)
    {
        ok = s_medium->erase(slot) && ok;
    }
    medium_end();
    return ok;
}

const DroneCanParamStore dronecan_param_store = {
    .save = dronecan_param_store_save,
    .erase = dronecan_param_store_erase,
    .load = dronecan_param_store_load,
};
