#include "msgs/msg_param_getset.h"

#include <string.h>

#include <uavcan.protocol.param.GetSet_req.h>
#include <uavcan.protocol.param.GetSet_res.h>

#include "dronecan.h"
#include "dronecan_params.h"

/* uavcan.protocol.param.Value carries at most 128 bytes of string. */
#define DRONECAN_PARAM_STRING_VALUE_MAX 128U

static struct uavcan_protocol_param_GetSetRequest s_request;
static struct uavcan_protocol_param_GetSetResponse s_response;
static uint8_t s_buffer[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];

static DroneCanParamValue read_value(const DroneCanParamDescriptor *param)
{
    DroneCanParamValue out;
    memset(&out, 0, sizeof(out));
    switch ((DroneCanParamType)param->type)
    {
    case DRONECAN_PARAM_REAL:
        out.real = *(float *)param->value;
        break;
    case DRONECAN_PARAM_INT:
        out.integer = *(int32_t *)param->value;
        break;
    case DRONECAN_PARAM_BOOL:
        out.boolean = *(bool *)param->value;
        break;
    case DRONECAN_PARAM_STRING:
        out.text = (const char *)param->value;
        break;
    default:
        break;
    }
    return out;
}

static void fill_value(struct uavcan_protocol_param_Value *out, uint8_t type, DroneCanParamValue in)
{
    memset(out, 0, sizeof(*out));
    switch ((DroneCanParamType)type)
    {
    case DRONECAN_PARAM_REAL:
        out->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
        out->real_value = in.real;
        break;
    case DRONECAN_PARAM_INT:
        out->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
        out->integer_value = in.integer;
        break;
    case DRONECAN_PARAM_BOOL:
        out->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE;
        out->boolean_value = in.boolean ? 1U : 0U;
        break;
    case DRONECAN_PARAM_STRING:
    {
        out->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;
        size_t len = 0U;
        if (in.text != NULL)
        {
            len = strlen(in.text);
            if (len > DRONECAN_PARAM_STRING_VALUE_MAX)
            {
                len = DRONECAN_PARAM_STRING_VALUE_MAX;
            }
            memcpy(out->string_value.data, in.text, len);
        }
        out->string_value.len = (uint8_t)len;
        break;
    }
    default:
        break;
    }
}

static void fill_bound(struct uavcan_protocol_param_NumericValue *out,
                       const DroneCanParamDescriptor *param, DroneCanParamValue in)
{
    memset(out, 0, sizeof(*out));
    if (param->type == DRONECAN_PARAM_INT)
    {
        out->union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
        out->integer_value = in.integer;
    }
    else if (param->type == DRONECAN_PARAM_REAL)
    {
        out->union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
        out->real_value = in.real;
    }
}

static void fill_name(const char *name)
{
    size_t len = strlen(name);
    if (len > sizeof(s_response.name.data))
    {
        len = sizeof(s_response.name.data);
    }
    memcpy(s_response.name.data, name, len);
    s_response.name.len = (uint8_t)len;
}

/* Only the type the parameter declares is taken: a client that sends an integer for a real
 * parameter gets the value actually in force back. */
static void apply(const DroneCanParamDescriptor *param,
                  const struct uavcan_protocol_param_Value *value)
{
    switch (value->union_tag)
    {
    case UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE:
        if ((param->type == DRONECAN_PARAM_INT) && (value->integer_value >= INT32_MIN) &&
            (value->integer_value <= INT32_MAX))
        {
            (void)dronecan_param_set_int(param, (int32_t)value->integer_value);
        }
        break;
    case UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE:
        if (param->type == DRONECAN_PARAM_REAL)
        {
            (void)dronecan_param_set_real(param, value->real_value);
        }
        break;
    case UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE:
        if (param->type == DRONECAN_PARAM_BOOL)
        {
            (void)dronecan_param_set_bool(param, value->boolean_value != 0U);
        }
        break;
    case UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE:
        if (param->type == DRONECAN_PARAM_STRING)
        {
            (void)dronecan_param_set_string(param, (const char *)value->string_value.data,
                                            value->string_value.len);
        }
        break;
    default:
        break;
    }
}

void dronecan_param_getset_on_request(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    memset(&s_request, 0, sizeof(s_request));
    if (uavcan_protocol_param_GetSetRequest_decode(transfer, &s_request))
    {
        return;
    }

    memset(&s_response, 0, sizeof(s_response));

    const DroneCanParamDescriptor *param;
    if (s_request.name.len > 0U)
    {
        param = dronecan_param_by_name((const char *)s_request.name.data, s_request.name.len);
        if (param != NULL)
        {
            apply(param, &s_request.value);
        }
    }
    else
    {
        /* The DSDL restricts index access to enumeration, and the reference server in
         * libcanard/examples does the same: a value sent with an index and no name is not
         * applied, the answer carries the value in force. */
        param = dronecan_param_by_index(s_request.index);
    }

    /* An unknown parameter answers with an empty value and an empty name. */
    if (param != NULL)
    {
        const DroneCanParamValue in_force = read_value(param);
        fill_value(&s_response.value, param->type, in_force);
        fill_name(param->name);

        if ((param->flags & DRONECAN_PARAM_FLAG_READ_ONLY) != 0U)
        {
            /* A value nobody can change has exactly one possible value, so it is answered as its
             * own default, minimum and maximum: a client that sees all three equal to the value
             * knows there is nothing to choose, which is what keeps a user from trying to set a
             * value that belongs to the firmware. The default the descriptor carries stays what
             * ERASE restores. */
            fill_value(&s_response.default_value, param->type, in_force);
            fill_bound(&s_response.min_value, param, in_force);
            fill_bound(&s_response.max_value, param, in_force);
        }
        else
        {
            if ((param->flags & DRONECAN_PARAM_FLAG_HAS_DEFAULT) != 0U)
            {
                fill_value(&s_response.default_value, param->type, param->default_value);
            }
            if ((param->flags & DRONECAN_PARAM_FLAG_HAS_MIN) != 0U)
            {
                fill_bound(&s_response.min_value, param, param->min_value);
            }
            if ((param->flags & DRONECAN_PARAM_FLAG_HAS_MAX) != 0U)
            {
                fill_bound(&s_response.max_value, param, param->max_value);
            }
        }
    }

    const uint32_t len = uavcan_protocol_param_GetSetResponse_encode(
        &s_response, s_buffer DRONECAN_ENCODE_TAO(transfer->tao));

    (void)dronecan_respond(transfer, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_SIGNATURE,
                           UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_ID, s_buffer, (uint16_t)len);
}
