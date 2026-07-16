#include "lora_protocol.h"
#include <string.h>
#include "esp_rom_crc.h"

// CRC-CCITT software implementation
// polynomial: 0x1021
// initial value: 0xFFFF
static uint16_t _crc16_ccitt_sw(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x8000)
            {
                crc = (crc << 1) ^ 0x1021;
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

uint16_t lora_crc16(const uint8_t *data, size_t len, crc_mode_t mode)
{
    if (mode == CRC_MODE_HARDWARE)
    {
        return esp_rom_crc16_be(0xFFFF, data, len); // be for big endian and le for little endian
        // value: 0x1234
        // memory: [0x12] [0x34]
        //            ↑ MSB stored first (big endian)

        // value: 0x1234
        // memory: [0x34] [0x12]
        //            ↑ LSB stored first (little endian)
    }

    return _crc16_ccitt_sw(data, len);
}

static void _build_header(
    lora_header_t *header,
    uint8_t type,
    uint16_t src_id,
    uint16_t dst_id,
    uint8_t seq_num,
    uint8_t payload_len)
{
    header->magic[0] = LORA_MAGIC_0;
    header->magic[1] = LORA_MAGIC_1;
    header->version = LORA_PROTOCOL_VERSION;
    header->type = type;
    header->src_id = src_id;
    header->dst_id = dst_id;
    header->seq_num = seq_num;
    header->chunk_idx = 0;    // single packet
    header->total_chunks = 1; // single packet
    header->payload_len = payload_len;
}

static void _append_crc(lora_packet_t *pkt, crc_mode_t crc_mode)
{
    // CRC covers header + payload bytes only
    size_t data_len = sizeof(lora_header_t) + pkt->header.payload_len;
    pkt->crc = lora_crc16((const uint8_t *)pkt, data_len, crc_mode);
}

void lora_build_telemetry(
    lora_packet_t *pkt,
    uint16_t src_id,
    uint16_t dst_id,
    uint8_t seq_num,
    const lora_telemetry_payload_t *payload,
    crc_mode_t crc_mode)
{
    if (pkt == nullptr || payload == nullptr)
        return;

    // zero entire packet first -no stale data
    memset(pkt, 0, sizeof(lora_packet_t)); // zero the entire packet first, prevent stale data
    // build header
    _build_header(
        &pkt->header,
        PACKET_TELEMETRY,
        src_id,
        dst_id,
        seq_num,
        sizeof(lora_telemetry_payload_t));

    memcpy(pkt->payload, payload, sizeof(lora_telemetry_payload_t));

    _append_crc(pkt, crc_mode);
}

size_t lora_pack_for_tx(const lora_packet_t* pkt, uint8_t* out_buf, size_t out_buf_size) {
    if (pkt == nullptr || out_buf == nullptr) return 0;

    size_t total_len = sizeof(lora_header_t) + pkt->header.payload_len + LORA_CRC_SIZE;
    if (total_len > out_buf_size) return 0;

    size_t offset = 0;
    memcpy(out_buf + offset, &pkt->header, sizeof(lora_header_t));
    offset += sizeof(lora_header_t);

    memcpy(out_buf + offset, pkt->payload, pkt->header.payload_len);
    offset += pkt->header.payload_len;

    memcpy(out_buf + offset, &pkt->crc, LORA_CRC_SIZE);
    offset += LORA_CRC_SIZE;

    return offset; // total bytes written
}


bool lora_unpack_from_rx(const uint8_t* in_buf, size_t in_len, lora_packet_t* pkt) {
    if (in_buf == nullptr || pkt == nullptr) return false;
    if (in_len < sizeof(lora_header_t) + LORA_CRC_SIZE) return false;

    memset(pkt, 0, sizeof(lora_packet_t));

    memcpy(&pkt->header, in_buf, sizeof(lora_header_t));

    if (pkt->header.payload_len > LORA_MAX_PAYLOAD) return false;
    if (in_len < sizeof(lora_header_t) + pkt->header.payload_len + LORA_CRC_SIZE) return false;

    size_t offset = sizeof(lora_header_t);
    memcpy(pkt->payload, in_buf + offset, pkt->header.payload_len);
    offset += pkt->header.payload_len;

    memcpy(&pkt->crc, in_buf + offset, LORA_CRC_SIZE);

    return true;
}

void lora_build_command(
    lora_packet_t *pkt,
    uint16_t src_id,
    uint16_t dst_id,
    uint8_t seq_num,
    const lora_command_payload_t *payload,
    crc_mode_t crc_mode)
{
    if (pkt == nullptr || payload == nullptr)
        return;

    memset(pkt, 0, sizeof(lora_packet_t));

    _build_header(
        &pkt->header,
        PACKET_COMMAND,
        src_id,
        dst_id,
        seq_num,
        sizeof(lora_command_payload_t));

    memcpy(pkt->payload, payload, sizeof(lora_command_payload_t));
    _append_crc(pkt, crc_mode);
}

bool lora_validate_packet(const lora_packet_t *pkt, crc_mode_t crc_mode)
{
    if (pkt == nullptr)
        return false;

    // check magic bytes
    if (pkt->header.magic[0] != LORA_MAGIC_0 || pkt->header.magic[1] != LORA_MAGIC_1)
    {
        return false;
    }

    // check version
    if (pkt->header.version != LORA_PROTOCOL_VERSION)
    {
        // consider a fallback mechanism implementation
        return false;
    }

    // check payload length is within bounds
    if (pkt->header.payload_len > LORA_MAX_PAYLOAD)
    {
        return false;
    }

    // recompute crc over header + payload
    size_t data_len = sizeof(lora_header_t) + pkt->header.payload_len;
    uint16_t computed = lora_crc16((const uint8_t *)pkt, data_len, crc_mode);
    uint16_t received = pkt->crc;

    return computed == received;
}

bool lora_extract_telemetry(
    const lora_packet_t*      pkt,
    lora_telemetry_payload_t* out)
{
    if (pkt == nullptr || out == nullptr) return false;
    if (pkt->header.type != PACKET_TELEMETRY) return false;
    if (pkt->header.payload_len != sizeof(lora_telemetry_payload_t)) return false;

    memcpy(out, pkt->payload, sizeof(lora_telemetry_payload_t));
    return true;
}

bool lora_extract_command(
    const lora_packet_t *pkt,
    lora_command_payload_t *out)
{
    if (pkt == nullptr || out == nullptr)
        return false;
    if (pkt->header.type != PACKET_COMMAND)
        return false;
    if (pkt->header.payload_len != sizeof(lora_command_payload_t))
        return false;

    memcpy(out, pkt->payload, sizeof(lora_command_payload_t));
    return true;
}
