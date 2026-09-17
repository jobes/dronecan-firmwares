#pragma once

#include <stddef.h>
#include <stdint.h>

/* CRC-64-WE, the hash the DSDL recommends for SoftwareVersion.image_crc and the one the DSDL
 * signatures use. Poly 0x42F0E1EBA9EA3693, init and xorout all ones, no bit reflection.
 * Check value 0x62EC59E3F1A4F00A over "123456789". */
uint64_t dronecan_crc64_we(const void *data, size_t len);
