#pragma once

#include <stdbool.h>
#include <stdint.h>

/* A master I2C bus of the board, the way DroneCanPort is a CAN controller of the board: the
 * implementation lives in port/ and the board's dronecan_board.h names it, so an application
 * talks to a sensor without knowing the MCU.
 *
 * Addresses are the 7 bit ones a datasheet prints, registers are 8 bit. A read is a burst: the
 * register byte and the following data are one transaction (repeated start), which is what an
 * I2C device with an address pointer needs to return a block.
 *
 * Both calls block for the transfer (about 0.5 ms for 5 bytes at 100 kHz). False means the
 * device did not acknowledge or the bus did not settle in time; the bus is left able to try
 * again, so a polling caller recovers by itself. */
typedef struct
{
    bool (*write_register)(uint8_t address, uint8_t reg, uint8_t value);
    bool (*read_register)(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length);
} DroneCanI2c;
