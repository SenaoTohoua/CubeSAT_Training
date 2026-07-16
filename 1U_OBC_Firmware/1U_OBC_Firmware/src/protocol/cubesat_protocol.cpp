#include "cubesat_protocol.h"
#include "utils/logger.h"
#include <string.h>

bool cubesat_build_telemetry(const lora_cubesat_payload_t* payload,
                             uint16_t obc_id, uint16_t dst_id, uint8_t seq,
                             uint8_t* out_buf, size_t out_size, size_t* out_len) {
    if (payload == nullptr || out_buf == nullptr || out_len == nullptr)
        return false;
    if (sizeof(lora_cubesat_payload_t) > LORA_MAX_PAYLOAD) return false;

    lora_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.header.magic[0]     = LORA_MAGIC_0;
    pkt.header.magic[1]     = LORA_MAGIC_1;
    pkt.header.version      = LORA_PROTOCOL_VERSION;
    pkt.header.type         = PACKET_CUBESAT;
    pkt.header.src_id       = obc_id;
    pkt.header.dst_id       = dst_id;
    pkt.header.seq_num      = seq;
    pkt.header.chunk_idx    = 0;
    pkt.header.total_chunks = 1;
    pkt.header.payload_len  = (uint8_t)sizeof(lora_cubesat_payload_t);

    memcpy(pkt.payload, payload, sizeof(lora_cubesat_payload_t));

    // Compute CRC (manual build).
    size_t data_len = sizeof(lora_header_t) + pkt.header.payload_len;
    pkt.crc = lora_crc16((const uint8_t*)&pkt, data_len, CRC_MODE_SOFTWARE);

    size_t packed = lora_pack_for_tx(&pkt, out_buf, out_size);
    if (packed == 0) return false;
    *out_len = packed;
    return true;
}
