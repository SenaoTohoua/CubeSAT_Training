#ifndef LORA_PROTOCOL_H
#define LORA_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

// protocol constants
#define LORA_MAGIC_0 0xAA
#define LORA_MAGIC_1 0xBB
#define LORA_PROTOCOL_VERSION 0x01

#define LORA_BROADCAST_ID 0xFFFF // send to all nodes
#define LORA_GATEWAY_ID 0x0001   // gateway — configurable at deploy time
#define LORA_MAX_PAYLOAD 238     // 255 - 12 header - 2 CRC - 3 margin
#define LORA_HEADER_SIZE 12
#define LORA_CRC_SIZE 2
#define LORA_MAX_PACKET 255

// Sensor Status Bitmask 1 if OKay, 0 if failed
// |BIT 7 |BIT 6 |BIT 5 |BIT 4 |BIT 3|BIT 2 |BIT 1 |BIT 0 |
// |0     |0     |0     |0     |0    |1     | 1    |1     |
#define SENSOR_STATUS_BME280_OK (1 << 0) // BIT 0
#define SENSOR_STATUS_DHT_OK (1 << 1)    // BIT 1
#define SENSOR_STATUS_GPS_OK (1 << 2)    // BIT 2

// Command flags Bitmask
#define CMD_FLAG_SET_DURATION (1 << 0) // BIT 0
#define CMD_FLAG_SET_INTERVAL (1 << 1) // BIT 1
#define CMD_FLAG_SET_MODE (1 << 2)     // BIT 2

// Command targets
typedef enum : uint8_t
{
    CMD_TARGET_RELAY = 0x01,
    CMD_TARGET_SYSTEM = 0x02,
} lora_cmd_target_t;

// Packet types
typedef enum : uint8_t
{
    PACKET_TELEMETRY = 0x01, // node → gateway
    PACKET_COMMAND = 0x02,   // gateway → node
    PACKET_HEARTBEAT = 0x03, // node alive signal
    PACKET_DISCOVERY = 0x04, // gateway announces itself
    PACKET_ACK = 0x05,       // reserved for later
} lora_packet_type_t;

// CRC mode
typedef enum : uint8_t
{
    CRC_MODE_SOFTWARE = 0, // CRC16-CCITT software
    CRC_MODE_HARDWARE = 1, // ESP32 hardware CRC
} crc_mode_t;

// Packet Header - 12 bytes
struct __attribute__((packed)) lora_header_t
{
    uint8_t magic[2];     // 0xAA, 0xBB
    uint8_t version;      // LoRa protocol version
    uint8_t type;         // lora_packet_type_t
    uint16_t src_id;      // source node ID
    uint16_t dst_id;      // destination node ID
    uint8_t seq_num;      // sequence number
    uint8_t chunk_idx;    // chunk index — 0 for single packet
    uint8_t total_chunks; // total chunks — 1 for single packet
    uint8_t payload_len;  // payload length in bytes
};

// Static assert to catch accidental size change
static_assert(sizeof(lora_header_t) == 12, "lora_header_t must be 12 bytes"); // Prevent overflow or overfill

// Telemetry payload - 28 bytes
// node to gateway payload
struct __attribute__((packed)) lora_telemetry_payload_t
{
    int16_t bme_temp;       // °C   × 100  (e2654 = 26.54°C)
    uint16_t bme_humidity;  // %    × 100  (e.g. 5398 = 53.98%)
    uint32_t bme_pressure;  // hPa  × 100  (e.g. 81678 = 816.78hPa)
    int16_t dht_temp;       // °C   × 100
    uint16_t dht_humidity;  // %    × 100
    int32_t gps_lat;        // °    × 100000 (e.g. -128638 = -1.28638°)
    int32_t gps_lon;        // °    × 100000
    int32_t gps_alt;        // m    × 100
    uint8_t gps_satellites; // satellite count
    uint8_t gps_fix;        // 0 = no fix, 1 = fix
    uint8_t relay_active;   // 0 = off, 1 = on
    uint8_t sensor_status;  // bitmask — SENSOR_STATUS_*
};
static_assert(sizeof(lora_telemetry_payload_t) == 28, "lora_telemetry_payload_t must be 28 bytes");

// Command payload - 11 bytes
// gateway -> node only
struct __attribute__((packed)) lora_command_payload_t
{
    uint8_t target;  // lora_cmd_target_t
    uint8_t cmd;     // actuator_cmd_t
    uint32_t param1; // duration_ms
    uint32_t param2; // interval_ms
    uint8_t flags;   // CMD_FLAG_* bitmask
};
static_assert(sizeof(lora_command_payload_t) == 11, "lora_command_payload_t must be 11 bytes");

// Full payload packet
struct __attribute__((packed)) lora_packet_t
{
    lora_header_t header;              // 12 bytes
    uint8_t payload[LORA_MAX_PAYLOAD]; // up to 238 bytes -> Consider using a flexible array member for variable payload sizes
    uint16_t crc;                      // 2 bytes
};

// CRC
uint16_t lora_crc16(const uint8_t *data, size_t len, crc_mode_t mode);

// Packet builder
void lora_build_telemetry(
    lora_packet_t *pkt,
    uint16_t src_id,
    uint16_t dst_id,
    uint8_t seq_num,
    const lora_telemetry_payload_t *payload,
    crc_mode_t crc_mode);

size_t lora_pack_for_tx(const lora_packet_t* pkt, uint8_t* out_buf, size_t out_buf_size);
bool lora_unpack_from_rx(const uint8_t* in_buf, size_t in_len, lora_packet_t* pkt);
void lora_build_command(
    lora_packet_t *pkt,
    uint16_t src_id,
    uint16_t dst_id,
    uint8_t seq_num,
    const lora_command_payload_t *payload,
    crc_mode_t crc_mode);

// Packet validation
bool lora_validate_packet(const lora_packet_t *pkt, crc_mode_t crc_mode);

// Payload extraction helpers
bool lora_extract_telemetry(
    const lora_packet_t *pkt,
    lora_telemetry_payload_t *out);

bool lora_extract_command(
    const lora_packet_t *pkt,
    lora_command_payload_t *out);

// stateless protocol functions. They take data in, transform it and return a result
// We do not have state to maintain between calls.
//
#endif // LORA_PROTOCOL_H