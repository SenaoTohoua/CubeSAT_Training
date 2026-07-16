#ifndef CUBESAT_PROTOCOL_H
#define CUBESAT_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include "protocol/lora_protocol.h"

#define PACKET_CUBESAT   0x11    // OBC's own health telemetry (unwrapped)

// CubeSat sensor status (16-bit) — the satellite's fuller sensor suite.
// BME/DHT/GPS kept at bits 0/1/2 to match the edge device's scheme.
#define CSAT_STATUS_BME280    (1 << 0)
#define CSAT_STATUS_DHT       (1 << 1)
#define CSAT_STATUS_GPS       (1 << 2)
#define CSAT_STATUS_MPU6050   (1 << 3)
#define CSAT_STATUS_HMC       (1 << 4)
#define CSAT_STATUS_CURR_SOL  (1 << 5)
#define CSAT_STATUS_CURR_LOAD (1 << 6)
#define CSAT_STATUS_VOLTAGE   (1 << 7)
#define CSAT_STATUS_GUVA      (1 << 8)
#define CSAT_STATUS_LIGHT     (1 << 9)

// CubeSat's own telemetry — DERIVED state, not raw sensor dumps.
// ADCS fields are derived attitude/rate (raw IMU consumed onboard, not sent).
struct __attribute__((packed)) lora_cubesat_payload_t {
    int16_t  attitude_roll;     // deg ×100
    int16_t  attitude_pitch;
    int16_t  attitude_yaw;
    uint16_t angular_rate;      // deg/s ×100 — tumble magnitude
    uint8_t  adcs_mode;         // 0=idle 1=detumble 2=pointing
    int32_t  gps_lat, gps_lon, gps_alt;
    uint8_t  gps_sats, gps_fix;
    int32_t  bme_altitude;
    int16_t  dht_temp;
    uint16_t dht_humidity;
    int16_t  current_solar, current_load;
    uint16_t voltage;
    uint16_t uv_guva, light;
    uint16_t sensor_status;
    uint8_t  mode;
};

bool cubesat_build_telemetry(const lora_cubesat_payload_t* payload,
                             uint16_t obc_id, uint16_t dst_id, uint8_t seq,
                             uint8_t* out_buf, size_t out_size, size_t* out_len);

#endif