#include "msg_static_pressure.h"

#include <uavcan.equipment.air_data.StaticPressure.h>

#include "dronecan.h"

static uint8_t s_transfer_id;
static uint8_t s_buffer[UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_MAX_SIZE];

static float static_pressure_read(void)
{
    /* Sensor read goes here (barometer -> static pressure). */
    return 0.0f;
}

void msg_static_pressure_publish(void)
{
    struct uavcan_equipment_air_data_StaticPressure msg = {
        .static_pressure = static_pressure_read(),
    };

    const uint32_t len = uavcan_equipment_air_data_StaticPressure_encode(
        &msg, s_buffer DRONECAN_ENCODE_TAO(!dronecan_canfd_enabled()));

    (void)dronecan_broadcast(UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_SIGNATURE,
                             UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_ID,
                             CANARD_TRANSFER_PRIORITY_MEDIUM, &s_transfer_id, s_buffer,
                             (uint16_t)len);
}
