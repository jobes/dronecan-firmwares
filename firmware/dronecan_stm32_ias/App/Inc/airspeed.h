#pragma once

#include <stdbool.h>

/* The airspeed sensor of this node: an XGZP6897D (CFSensor) differential pressure sensor on the
 * board's I2C bus, P1 to the pitot tube (total pressure) and P2 to the static port. */

/* One sample, what the publisher of this node needs. */
typedef struct
{
    float airspeed_mps;  /* indicated airspeed, signed: a swapped pitot and static pair, or a
                            sensor below its zero, reads negative instead of 0 */
    float variance_m2s2; /* 1 sigma of that airspeed, squared */
} AirspeedSample;

/* Runs from app_init(): configures the sensor. Best effort, airspeed_spin() retries until it
 * answers, so a sensor that is not there yet is picked up later. */
void airspeed_init(void);

/* One step of the conversion cycle, non blocking, from app_spin(). Keeps NodeStatus health in
 * step with the sensor: WARNING while its reads fail, ERROR when it stays away, back to OK when
 * it answers again. */
void airspeed_spin(void);

/* Fills *out with the newest sample and returns true. False means there is nothing to publish:
 * no reading yet, or the newest one is older than 200 ms (a dead sensor or a stalled bus). The
 * publisher then sends nothing at all - every consumer of this message times an airspeed source
 * out on its own (PX4 after 1 s) - and NodeStatus health says the sensor is in trouble. A 0 m/s
 * would be a measurement this node never made, and a GCS could not tell it
 * from a sensor that works. */
bool airspeed_sample(AirspeedSample *out);
