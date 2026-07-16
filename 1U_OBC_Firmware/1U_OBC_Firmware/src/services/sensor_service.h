#ifndef SENSOR_SERVICE_H
#define SENSOR_SERVICE_H

#include "sensors/sensors.h"
#include "stdint.h"

static constexpr uint8_t MAX_SENSORS = 8;
static constexpr uint8_t MAX_FAIL_COUNT = 3;

enum sensor_service_status_t: unsigned int { // STATUS
    SENSOR_SERVICE_OKAY,
    SENSOR_SERVICE_DEGRADED,
    SENSOR_SERVICE_FAILED
};

enum sensor_service_errors_t: unsigned int {
    SENSOR_SERVICE_OK,
    SENSOR_SERVICE_ERROR
};

enum sensor_service_state: unsigned int {
    SENSOR_IDLE = 0,
    SENSOR_ACTIVE,
    MAX_STATES
};

struct SensorEntry {
    ISensor* sensor;
    unsigned long interval_ms;
    unsigned long last_read_ms;
    unsigned long last_read_duration_ms;
    sensor_errors_t last_status;
    uint8_t fail_count;
    bool enabled;
};

class SensorService {
public:
    SensorService();
    ~SensorService();
    static SensorService* get_default_instance();
    sensor_service_errors_t register_sensor(ISensor* sensor, unsigned long interval_ms);
    sensor_errors_t init();
    void run();
    sensor_service_status_t get_status() const;
    bool is_healthy() const;
    const SensorEntry* get_entry(uint8_t index) const;
    uint8_t get_sensor_count() const;
    sensor_errors_t recover();

private:
    void _read_sensor(SensorEntry& entry);
    void _update_status();

    SensorEntry _sensors[MAX_SENSORS];
    uint8_t _count = 0;
    sensor_service_status_t _status = SENSOR_SERVICE_FAILED;


};


#endif // SENSOR_SERVICE_H