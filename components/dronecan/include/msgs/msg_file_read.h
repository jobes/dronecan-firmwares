#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <canard.h>
#include <uavcan.protocol.file.Read_res.h>

/* Client side of uavcan.protocol.file.Read, the service the node pulls its firmware image
 * through. The request is a uint40 offset plus the path, the response is an error code plus up
 * to 256 bytes of file content; a short (possibly empty) array is the end of the file, which is
 * how the DSDL defines it. */

/* Sends one request to node_id. inout_transfer_id points to a persistent variable. Returns the
 * frames enqueued, or a negative libcanard error code. */
int16_t dronecan_file_read_request(uint8_t node_id, uint32_t offset, const uint8_t *path,
                                   uint16_t path_len, uint8_t *inout_transfer_id);

/* Decodes the response into out (the decoder copies out of the transfer, so out has to stay
 * alive while its data is used). False when the transfer is not a valid response. */
bool dronecan_file_read_response_decode(CanardRxTransfer *transfer,
                                        struct uavcan_protocol_file_ReadResponse *out);
