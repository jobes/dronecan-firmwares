#include "dronecan_crc64.h"

/* Nibble table instead of a byte wide one: 128 B of flash against 2 KB. The image scan is a
 * single pass, so the second lookup per byte is the cheaper trade. */
static const uint64_t s_nibble[16] = {
    0x0000000000000000ULL,
    0x42F0E1EBA9EA3693ULL,
    0x85E1C3D753D46D26ULL,
    0xC711223CFA3E5BB5ULL,
    0x493366450E42ECDFULL,
    0x0BC387AEA7A8DA4CULL,
    0xCCD2A5925D9681F9ULL,
    0x8E224479F47CB76AULL,
    0x9266CC8A1C85D9BEULL,
    0xD0962D61B56FEF2DULL,
    0x17870F5D4F51B498ULL,
    0x5577EEB6E6BB820BULL,
    0xDB55AACF12C73561ULL,
    0x99A54B24BB2D03F2ULL,
    0x5EB4691841135847ULL,
    0x1C4488F3E8F96ED4ULL,
};

uint64_t dronecan_crc64_we(const void *data, size_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint64_t crc = ~(uint64_t)0;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint64_t)bytes[i] << 56;
        crc = (crc << 4) ^ s_nibble[(crc >> 60) & 0xFU];
        crc = (crc << 4) ^ s_nibble[(crc >> 60) & 0xFU];
    }

    return crc ^ ~(uint64_t)0;
}
