#ifndef SENSOR_STORES_H
#define SENSOR_STORES_H

#include <stdint.h>

// SlowSensorData — the slow-domain shared store.
//
// Written by slow_sensor_task (one owner of the slow sensors), read by
// cubesat_telemetry_task and (later) eps_task. Protected by a mutex.
//
// Every value carries a shared timestamp so consumers can detect staleness:
// if timestamp_ms is too old, the slow sensor task has stopped updating and
// the data should not be trusted. (Flight-software freshness = a property of
// the data via timestamp, not of the scheduling.)

struct SlowSensorData {
    // thermal
    float    temperature;      // °C   (DHT, preferred over BME280 if healthy)
    float    humidity;         // %RH  (DHT)
    float    bme_altitude;     // m    (derived from BME pressure)
    float    bme_pressure;      // Pa  (BME280)

    // position (GPS)
    float    gps_lat;          // decimal degrees
    float    gps_lon;          // decimal degrees
    float    gps_alt;          // m
    uint8_t  gps_sats;
    uint8_t  gps_fix;

    // power (ADC — populated in a later step)
    float    current_solar;    // mA
    float    current_load;     // mA
    float    voltage;          // mV

    // environment (ADC — populated in a later step)
    float    uv;               // UV index
    float    light;            // lux / raw

    // meta
    uint64_t timestamp_ms;     // last update time (staleness detection)
    uint16_t sensor_status;    // CSAT_STATUS_* bits of healthy sensors
};

#endif // SENSOR_STORES_H