#include "msg_indicated_airspeed.h"

#include <uavcan.equipment.air_data.IndicatedAirspeed.h>

#include "dronecan.h"

static uint8_t s_transfer_id;
static uint8_t s_buffer[UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_MAX_SIZE];

static float indicated_airspeed_read(void)
{
    /* Sensor read goes here (differential pressure -> indicated airspeed). */
    return 0.0f;
}

void msg_indicated_airspeed_publish(void)
{
    struct uavcan_equipment_air_data_IndicatedAirspeed msg = {
        .indicated_airspeed = indicated_airspeed_read(),
    };

    const uint32_t len = uavcan_equipment_air_data_IndicatedAirspeed_encode(
        &msg, s_buffer DRONECAN_ENCODE_TAO(!dronecan_canfd_enabled()));

    (void)dronecan_broadcast(UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_SIGNATURE,
                             UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_ID,
                             CANARD_TRANSFER_PRIORITY_MEDIUM, &s_transfer_id, s_buffer,
                             (uint16_t)len);
}
