#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "dronecan_config.h"

/* uavcan.protocol.param.GetSet carries the name as uint8[<=92]. */
#define DRONECAN_PARAM_NAME_MAX 92

/* How many tables the registry holds: the firmware's own plus the shared ones, in the order
 * they were installed. GetSet enumerates them in that order, so a table appended last owns the
 * highest indices. */
#define DRONECAN_PARAM_MAX_TABLES 4U

/* Persistent form of the table, see dronecan_params_serialize(). Inside a flash record, which
 * adds the magic, the sequence and the CRC (dronecan_param_store.h). */
#define DRONECAN_PARAM_BLOB_FORMAT 1U
#define DRONECAN_PARAM_BLOB_MAX 256U

typedef enum
{
    DRONECAN_PARAM_REAL,   /* float */
    DRONECAN_PARAM_INT,    /* int32_t, the DSDL integer_value is int64 */
    DRONECAN_PARAM_BOOL,   /* bool */
    DRONECAN_PARAM_STRING, /* char[string_capacity + 1], NUL terminated */
} DroneCanParamType;

/* The HAS_* flags only decide what a GetSet response reports. The default/min/max values
 * themselves are always in force, so a zero initialized table entry erases to zero/false/empty. */
/* READ_ONLY: the service refuses every write, the answer then carries the value in force. The
 * value is not hidden - a client that enumerates the table still sees it - and the store still
 * saves and restores it like any other, so a read only parameter is firmware owned storage that
 * a user cannot fight over (dronecan_can_bitrate.h stores the detected bit rate in one). What the
 * response reports as its default, minimum and maximum is the value in force, not the descriptors
 * below: a value nobody can change has exactly one possible value, and a client that sees the
 * three of them equal knows there is nothing to choose. */
#define DRONECAN_PARAM_FLAG_READ_ONLY (1U << 0)
#define DRONECAN_PARAM_FLAG_HAS_DEFAULT (1U << 1)
#define DRONECAN_PARAM_FLAG_HAS_MIN (1U << 2) /* REAL and INT only */
#define DRONECAN_PARAM_FLAG_HAS_MAX (1U << 3) /* REAL and INT only */
/* Runtime controls: never saved or restored, but still reset by ERASE. */
#define DRONECAN_PARAM_FLAG_VOLATILE (1U << 4)

/* One union for all four types: bounds and defaults are compile time constants, and the
 * `text` member is what a string parameter erases to. */
typedef union
{
    float real;
    int32_t integer;
    bool boolean;
    const char *text;
} DroneCanParamValue;

typedef struct
{
    const char *name;        /* at most DRONECAN_PARAM_NAME_MAX bytes, no spaces */
    uint8_t type;            /* DroneCanParamType */
    uint8_t flags;           /* DRONECAN_PARAM_FLAG_* */
    uint8_t string_capacity; /* STRING: bytes value holds, terminator excluded */
    DroneCanParamValue default_value;
    DroneCanParamValue min_value;
    DroneCanParamValue max_value;
    void *value;             /* float / int32_t / bool / char[] per type */
    void (*on_change)(void); /* optional, runs after a value was stored */
} DroneCanParamDescriptor;

/* Non volatile storage. Without a store the parameters are volatile, which is what
 * ExecuteOpcode SAVE reports as a failure. The store owns the medium, the core owns the
 * payload: save() and erase() hand over and take back the blob below, load() is called once at
 * boot with the same blob API. */
typedef struct
{
    bool (*save)(void);
    bool (*erase)(void);
    bool (*load)(void);
} DroneCanParamStore;

/* The firmware's table. The table must be static, the pointer escapes to the service.
 * Call it before dronecan_init(); NULL clears it. */
void dronecan_params_install(const DroneCanParamDescriptor *table, uint16_t count);

/* Appends a table after the ones already installed, so a shared set of parameters (the CAN
 * ones, dronecan_can_params.h) does not have to be copied into every firmware's own table.
 * install() clears the list and adds its table, so the firmware's table comes first and owns
 * index 0. At most DRONECAN_PARAM_MAX_TABLES tables, further ones are dropped. */
void dronecan_params_add(const DroneCanParamDescriptor *table, uint16_t count);

void dronecan_params_set_store(const DroneCanParamStore *store);

/* SAVE needs a store and fails without one; ERASE always succeeds, it puts the defaults
 * back in RAM and then wipes the store. */
bool dronecan_params_save(void);
bool dronecan_params_erase(void);

/* Restores the parameters from the store, i.e. store->load(). False when there is no store,
 * when it holds nothing valid or when the blob is damaged; the RAM values are then the ones
 * the firmware initialized, which are the defaults.
 *
 * Call it after dronecan_init(): a restored value runs on_change(), and those callbacks touch
 * state dronecan_init() resets (the CAN FD flag) and the task table (publish_period_ms), so
 * restoring earlier would silently lose them. */
bool dronecan_params_load(void);

/* The blob is what a store saves and loads: format byte, entry count, then one entry per
 * non-volatile parameter with a name (so a table may gain, lose or reorder parameters between firmware
 * versions), its type and its value. Little endian operands, written and read by the same MCU.
 *
 * serialize() returns the bytes written or 0 when it does not fit the capacity.
 * deserialize() refuses a structurally broken or truncated blob without touching the table and
 * skips entries it does not know, entries whose type changed and strings that no longer fit
 * the buffer: those keep their initialized value. Values are applied through the same writers
 * the setters use, minus the read only check: a read only parameter is restored, which is what
 * makes it usable as firmware owned storage, while a value outside a range the firmware
 * narrowed still stays at the default. */
uint16_t dronecan_params_serialize(uint8_t *buffer, uint16_t capacity);
bool dronecan_params_deserialize(const uint8_t *buffer, uint16_t length);

/* Service facing lookup, name comparison is exact and length aware. */
const DroneCanParamDescriptor *dronecan_param_by_name(const char *name, uint8_t name_len);
const DroneCanParamDescriptor *dronecan_param_by_index(uint16_t index);

/* The setters return false on a read only parameter, a value out of range or a string longer
 * than string_capacity, and leave the stored value alone. They run on_change on success. */
bool dronecan_param_set_real(const DroneCanParamDescriptor *param, float value);
bool dronecan_param_set_int(const DroneCanParamDescriptor *param, int32_t value);
bool dronecan_param_set_bool(const DroneCanParamDescriptor *param, bool value);
bool dronecan_param_set_string(const DroneCanParamDescriptor *param, const char *text, uint8_t len);

void dronecan_params_reset_defaults(void);
