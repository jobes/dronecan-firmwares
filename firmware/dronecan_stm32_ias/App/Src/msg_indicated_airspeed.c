#include "msg_indicated_airspeed.h"

#include <uavcan.equipment.air_data.IndicatedAirspeed.h>

#include "airspeed.h"
#include "dronecan.h"

static uint8_t s_transfer_id;
static uint8_t s_buffer[UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_MAX_SIZE];

void msg_indicated_airspeed_publish(void)
{
    AirspeedSample sample;

    /* Nothing at all while the sensor has no fresh sample: the consumer times the source out
     * (PX4 after 1 s) and NodeStatus health says why. 0 m/s would be a measurement this node
     * never made. */
    if (!airspeed_sample(&sample))
    {
        return;
    }

    struct uavcan_equipment_air_data_IndicatedAirspeed msg = {
        .indicated_airspeed = sample.airspeed_mps,
        .indicated_airspeed_variance = sample.variance_m2s2,
    };

    const uint32_t len = uavcan_equipment_air_data_IndicatedAirspeed_encode(
        &msg, s_buffer DRONECAN_ENCODE_TAO(!dronecan_canfd_enabled()));

    (void)dronecan_broadcast(UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_SIGNATURE,
                             UAVCAN_EQUIPMENT_AIR_DATA_INDICATEDAIRSPEED_ID,
                             CANARD_TRANSFER_PRIORITY_MEDIUM, &s_transfer_id, s_buffer,
                             (uint16_t)len);
}
