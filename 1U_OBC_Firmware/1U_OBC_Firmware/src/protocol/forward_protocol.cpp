#include "forward_protocol.h"
#include "utils/logger.h"
#include <string.h>

bool forward_wrap_edge_packet(const uint8_t* edge_bytes, size_t edge_len,
                              uint16_t obc_id, uint16_t dst_id, uint8_t seq,
                              uint8_t* out_buf, size_t out_size, size_t* out_len) {

    if (edge_bytes == nullptr || out_buf == nullptr || out_len == nullptr)
        return false;

    // Chunking boundary: the whole edge packet becomes the payload.
    if (edge_len > FORWARD_MAX_WRAPPED) {
        Logger::log(log_level::ERROR,
            "[forward] edge pkt %u bytes exceeds wrap capacity %u — chunking needed",
            (unsigned)edge_len, (unsigned)FORWARD_MAX_WRAPPED);
        return false;
    }

    // Build the forward packet. Set the header manually so type = PACKET_RELAY
    // and src = OBC, then copy the entire edge packet in as the payload.
    lora_packet_t fwd;
    memset(&fwd, 0, sizeof(fwd));

    fwd.header.magic[0]     = LORA_MAGIC_0;
    fwd.header.magic[1]     = LORA_MAGIC_1;
    fwd.header.version      = LORA_PROTOCOL_VERSION;
    fwd.header.type         = PACKET_RELAY;
    fwd.header.src_id       = obc_id;            // OBC is the forwarder
    fwd.header.dst_id       = dst_id;            // ground station
    fwd.header.seq_num      = seq;
    fwd.header.chunk_idx    = 0;
    fwd.header.total_chunks = 1;                 // single, no fragmentation
    fwd.header.payload_len  = (uint8_t)edge_len;

    // The entire edge packet — its header, payload, and CRC — verbatim.
    memcpy(fwd.payload, edge_bytes, edge_len);

    size_t data_len = sizeof(lora_header_t) + fwd.header.payload_len;
    fwd.crc = lora_crc16((const uint8_t*)&fwd, data_len, CRC_MODE_SOFTWARE);
    
    // Pack to wire bytes (computes the forward packet's own CRC).
    size_t packed = lora_pack_for_tx(&fwd, out_buf, out_size);
    if (packed == 0) {
        Logger::log(log_level::ERROR, "[forward] pack_for_tx failed");
        return false;
    }

    *out_len = packed;
    return true;
}