#include "dronecan_port_stm32_i2c.h"

#include "i2c.h"

/* Blocking HAL transfers. The timing of this board's I2C1 is about 100 kHz, so a 5 byte burst
 * takes ~0.5 ms and this leaves an order of magnitude of margin for a slow device. A device
 * that does not answer at all fails on its address NACK, i.e. long before the timeout, and the
 * HAL is left in its READY state either way (I2C_IsErrorOccurred resets the handle and clears
 * the flags), which is what lets the caller poll a sensor that is not there yet. */
#define DRONECAN_I2C_STM32_TIMEOUT_MS 10U

static bool i2c_stm32_write_register(uint8_t address, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)address << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U,
                             DRONECAN_I2C_STM32_TIMEOUT_MS) == HAL_OK;
}

static bool i2c_stm32_read_register(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t)address << 1, reg, I2C_MEMADD_SIZE_8BIT, data, length,
                            DRONECAN_I2C_STM32_TIMEOUT_MS) == HAL_OK;
}

const DroneCanI2c dronecan_i2c_stm32 = {
    .write_register = i2c_stm32_write_register,
    .read_register = i2c_stm32_read_register,
};
