#include "dronecan_params.h"

#include <string.h>

/* The registry is a list of tables: the firmware installs its own, shared modules append theirs,
 * and GetSet walks the list in that order. Each table stays a static array where it is declared,
 * so a table a module owns cannot be built by concatenating arrays in the firmware. */
typedef struct
{
    const DroneCanParamDescriptor *table;
    uint16_t count;
} ParamTable;

static ParamTable s_tables[DRONECAN_PARAM_MAX_TABLES];
static uint8_t s_table_count;
static const DroneCanParamStore *s_store;

static uint16_t param_total(void)
{
    uint16_t total = 0U;
    for (uint8_t i = 0U; i < s_table_count; i++)
    {
        total = (uint16_t)(total + s_tables[i].count);
    }
    return total;
}

static const DroneCanParamDescriptor *param_at(uint16_t index)
{
    for (uint8_t i = 0U; i < s_table_count; i++)
    {
        if (index < s_tables[i].count)
        {
            return &s_tables[i].table[index];
        }
        index = (uint16_t)(index - s_tables[i].count);
    }
    return NULL;
}

void dronecan_params_install(const DroneCanParamDescriptor *table, uint16_t count)
{
    s_table_count = 0U;
    dronecan_params_add(table, count);
}

void dronecan_params_add(const DroneCanParamDescriptor *table, uint16_t count)
{
    if ((table == NULL) || (count == 0U) || (s_table_count >= DRONECAN_PARAM_MAX_TABLES))
    {
        return;
    }
    s_tables[s_table_count].table = table;
    s_tables[s_table_count].count = count;
    s_table_count++;
}

void dronecan_params_set_store(const DroneCanParamStore *store)
{
    s_store = store;
}

bool dronecan_params_save(void)
{
    return (s_store != NULL) && (s_store->save != NULL) && s_store->save();
}

bool dronecan_params_load(void)
{
    return (s_store != NULL) && (s_store->load != NULL) && s_store->load();
}

bool dronecan_params_erase(void)
{
    dronecan_params_reset_defaults();
    return (s_store == NULL) || (s_store->erase == NULL) || s_store->erase();
}

const DroneCanParamDescriptor *dronecan_param_by_name(const char *name, uint8_t name_len)
{
    if ((name == NULL) || (name_len == 0U) || (name_len > DRONECAN_PARAM_NAME_MAX))
    {
        return NULL;
    }
    for (uint16_t i = 0U; i < param_total(); i++)
    {
        const DroneCanParamDescriptor *param = param_at(i);
        const char *candidate = param->name;
        if ((candidate != NULL) && (strlen(candidate) == name_len) &&
            (memcmp(candidate, name, name_len) == 0))
        {
            return param;
        }
    }
    return NULL;
}

const DroneCanParamDescriptor *dronecan_param_by_index(uint16_t index)
{
    return param_at(index);
}

static bool number_in_range(const DroneCanParamDescriptor *param, float real, int32_t integer,
                            bool is_real)
{
    if ((param->flags & DRONECAN_PARAM_FLAG_HAS_MIN) != 0U)
    {
        if (is_real ? (real < param->min_value.real) : (integer < param->min_value.integer))
        {
            return false;
        }
    }
    if ((param->flags & DRONECAN_PARAM_FLAG_HAS_MAX) != 0U)
    {
        if (is_real ? (real > param->max_value.real) : (integer > param->max_value.integer))
        {
            return false;
        }
    }
    return true;
}

static bool write_allowed(const DroneCanParamDescriptor *param)
{
    return (param != NULL) && ((param->flags & DRONECAN_PARAM_FLAG_READ_ONLY) == 0U);
}

/* The writers below are the service's write path without the read only check: they are what the
 * setter of a writable parameter and the restore of any parameter go through, so a read only
 * value can come back from the store while no client can ever change it. The caller has a
 * descriptor in hand, so param is never NULL here. */
static bool param_write_real(const DroneCanParamDescriptor *param, float value)
{
    if ((param->type != DRONECAN_PARAM_REAL) || !number_in_range(param, value, 0, true))
    {
        return false;
    }
    *(float *)param->value = value;
    if (param->on_change != NULL)
    {
        param->on_change();
    }
    return true;
}

static bool param_write_int(const DroneCanParamDescriptor *param, int32_t value)
{
    if ((param->type != DRONECAN_PARAM_INT) || !number_in_range(param, 0.0f, value, false))
    {
        return false;
    }
    *(int32_t *)param->value = value;
    if (param->on_change != NULL)
    {
        param->on_change();
    }
    return true;
}

static bool param_write_bool(const DroneCanParamDescriptor *param, bool value)
{
    if (param->type != DRONECAN_PARAM_BOOL)
    {
        return false;
    }
    *(bool *)param->value = value;
    if (param->on_change != NULL)
    {
        param->on_change();
    }
    return true;
}

static bool param_write_string(const DroneCanParamDescriptor *param, const char *text, uint8_t len)
{
    if ((param->type != DRONECAN_PARAM_STRING) || (text == NULL) || (len > param->string_capacity))
    {
        return false;
    }
    char *const dst = (char *)param->value;
    memcpy(dst, text, len);
    dst[len] = '\0';
    if (param->on_change != NULL)
    {
        param->on_change();
    }
    return true;
}

bool dronecan_param_set_real(const DroneCanParamDescriptor *param, float value)
{
    return write_allowed(param) && param_write_real(param, value);
}

bool dronecan_param_set_int(const DroneCanParamDescriptor *param, int32_t value)
{
    return write_allowed(param) && param_write_int(param, value);
}

bool dronecan_param_set_bool(const DroneCanParamDescriptor *param, bool value)
{
    return write_allowed(param) && param_write_bool(param, value);
}

bool dronecan_param_set_string(const DroneCanParamDescriptor *param, const char *text, uint8_t len)
{
    return write_allowed(param) && param_write_string(param, text, len);
}

void dronecan_params_reset_defaults(void)
{
    for (uint16_t i = 0U; i < param_total(); i++)
    {
        const DroneCanParamDescriptor *param = param_at(i);
        switch ((DroneCanParamType)param->type)
        {
        case DRONECAN_PARAM_REAL:
            *(float *)param->value = param->default_value.real;
            break;
        case DRONECAN_PARAM_INT:
            *(int32_t *)param->value = param->default_value.integer;
            break;
        case DRONECAN_PARAM_BOOL:
            *(bool *)param->value = param->default_value.boolean;
            break;
        case DRONECAN_PARAM_STRING:
        {
            const char *text = (param->default_value.text != NULL) ? param->default_value.text : "";
            uint8_t len = (uint8_t)strlen(text);
            if (len > param->string_capacity)
            {
                len = param->string_capacity;
            }
            memcpy(param->value, text, len);
            ((char *)param->value)[len] = '\0';
            break;
        }
        default:
            continue;
        }
        if (param->on_change != NULL)
        {
            param->on_change();
        }
    }
}

/* ------------------------------------------------------------------- the blob */

/* A float that is not four bytes wide would make the value encoding below a lie. */
_Static_assert(sizeof(float) == 4U, "the blob encodes a real as 4 bytes");

/* Blob entries are walked twice (validate, then apply), so the reader is a cursor instead of
 * an index. value_len follows from the type, which is what lets an unknown entry be skipped. */
typedef struct
{
    const uint8_t *cursor;
    const uint8_t *end;
} ParamBlobReader;

static uint16_t value_length(uint8_t type, const uint8_t *value, uint16_t available)
{
    switch ((DroneCanParamType)type)
    {
    case DRONECAN_PARAM_REAL:
    case DRONECAN_PARAM_INT:
        return 4U;
    case DRONECAN_PARAM_BOOL:
        return 1U;
    case DRONECAN_PARAM_STRING:
        if (available < 1U)
        {
            return 0U;
        }
        return (uint16_t)(1U + value[0]);
    default:
        return 0U;
    }
}

/* next() returns the entry the cursor points at and moves past it. False on a truncated or
 * unknown entry, i.e. the blob is not trustworthy from here on. */
static bool blob_next(ParamBlobReader *reader, const char **name, uint8_t *name_len,
                      uint8_t *type, const uint8_t **value, uint16_t *value_len)
{
    if ((size_t)(reader->end - reader->cursor) < 2U)
    {
        return false;
    }

    const uint8_t len = reader->cursor[0];
    if ((len == 0U) || ((size_t)(reader->end - reader->cursor) < (size_t)(2U + len)))
    {
        return false;
    }

    *name = (const char *)&reader->cursor[1];
    *name_len = len;
    *type = reader->cursor[1U + len];

    const uint8_t *const raw = &reader->cursor[2U + len];
    const uint16_t available = (uint16_t)(reader->end - raw);
    const uint16_t raw_len = value_length(*type, raw, available);
    if ((raw_len == 0U) || (raw_len > available))
    {
        return false;
    }

    *value = raw;
    *value_len = raw_len;
    reader->cursor = raw + raw_len;
    return true;
}

static void blob_write_value(uint8_t *out, const DroneCanParamDescriptor *param, uint16_t *offset)
{
    switch ((DroneCanParamType)param->type)
    {
    case DRONECAN_PARAM_REAL:
        memcpy(&out[*offset], param->value, 4U);
        *offset = (uint16_t)(*offset + 4U);
        break;
    case DRONECAN_PARAM_INT:
        memcpy(&out[*offset], param->value, 4U);
        *offset = (uint16_t)(*offset + 4U);
        break;
    case DRONECAN_PARAM_BOOL:
        out[*offset] = (*(bool *)param->value) ? 1U : 0U;
        *offset = (uint16_t)(*offset + 1U);
        break;
    case DRONECAN_PARAM_STRING:
    {
        const char *const text = (const char *)param->value;
        const uint8_t len = (uint8_t)strlen(text);
        out[*offset] = len;
        memcpy(&out[*offset + 1U], text, len);
        *offset = (uint16_t)(*offset + 1U + len);
        break;
    }
    default:
        break;
    }
}

static uint16_t blob_entry_length(const DroneCanParamDescriptor *param)
{
    switch ((DroneCanParamType)param->type)
    {
    case DRONECAN_PARAM_REAL:
    case DRONECAN_PARAM_INT:
        return (uint16_t)(4U + 1U);
    case DRONECAN_PARAM_BOOL:
        return (uint16_t)(1U + 1U);
    case DRONECAN_PARAM_STRING:
        return (uint16_t)(1U + strlen((const char *)param->value) + 1U);
    default:
        return 0U;
    }
}

uint16_t dronecan_params_serialize(uint8_t *buffer, uint16_t capacity)
{
    const uint16_t total = param_total();

    if ((buffer == NULL) || (total > 0xFFU) || (capacity < 2U))
    {
        return 0U;
    }

    uint8_t stored_count = 0U;
    uint16_t offset = 2U;
    for (uint16_t i = 0U; i < total; i++)
    {
        const DroneCanParamDescriptor *param = param_at(i);
        if ((param->flags & DRONECAN_PARAM_FLAG_VOLATILE) != 0U)
        {
            continue;
        }
        const uint8_t name_len = (uint8_t)strlen(param->name);
        const uint16_t entry = (uint16_t)(2U + name_len + blob_entry_length(param));
        if ((uint16_t)(offset + entry) > capacity)
        {
            return 0U;
        }
        offset = (uint16_t)(offset + entry);
        stored_count++;
    }

    buffer[0] = DRONECAN_PARAM_BLOB_FORMAT;
    buffer[1] = stored_count;
    offset = 2U;
    for (uint16_t i = 0U; i < total; i++)
    {
        const DroneCanParamDescriptor *param = param_at(i);
        if ((param->flags & DRONECAN_PARAM_FLAG_VOLATILE) != 0U)
        {
            continue;
        }
        const uint8_t name_len = (uint8_t)strlen(param->name);
        buffer[offset] = name_len;
        memcpy(&buffer[offset + 1U], param->name, name_len);
        buffer[offset + 1U + name_len] = param->type;
        offset = (uint16_t)(offset + 2U + name_len);
        blob_write_value(buffer, param, &offset);
    }
    return offset;
}

bool dronecan_params_deserialize(const uint8_t *buffer, uint16_t length)
{
    if ((buffer == NULL) || (length < 2U) || (buffer[0] != DRONECAN_PARAM_BLOB_FORMAT))
    {
        return false;
    }

    /* The blob is read twice: the structure first, so a truncated tail cannot leave half of
     * the table updated, then for real. */
    for (uint8_t pass = 0U; pass < 2U; pass++)
    {
        ParamBlobReader reader = {.cursor = &buffer[2], .end = &buffer[length]};
        for (uint8_t i = 0U; i < buffer[1]; i++)
        {
            const char *name;
            uint8_t name_len;
            uint8_t type;
            const uint8_t *value;
            uint16_t value_len;
            if (!blob_next(&reader, &name, &name_len, &type, &value, &value_len))
            {
                return false;
            }
            if (pass == 0U)
            {
                continue;
            }

            /* Nothing known by this name or of this type is skipped, not refused: the entry
             * may come from another firmware version. */
            const DroneCanParamDescriptor *param = dronecan_param_by_name(name, name_len);
            if ((param == NULL) || (param->type != type) ||
                ((param->flags & DRONECAN_PARAM_FLAG_VOLATILE) != 0U))
            {
                continue;
            }
            switch ((DroneCanParamType)type)
            {
            case DRONECAN_PARAM_REAL:
            {
                float stored;
                memcpy(&stored, value, sizeof(stored));
                (void)param_write_real(param, stored);
                break;
            }
            case DRONECAN_PARAM_INT:
            {
                int32_t stored;
                memcpy(&stored, value, sizeof(stored));
                (void)param_write_int(param, stored);
                break;
            }
            case DRONECAN_PARAM_BOOL:
                (void)param_write_bool(param, value[0] != 0U);
                break;
            case DRONECAN_PARAM_STRING:
                (void)param_write_string(param, (const char *)&value[1], value[0]);
                break;
            default:
                break;
            }
        }

        if (reader.cursor != reader.end)
        {
            return false;
        }
    }
    return true;
}
