#include "sensor_service.h"
#include "utils/logger.h"
#include "esp_timer.h"
#include <stdint.h>

SensorService::SensorService()
{
}

SensorService::~SensorService()
{
}
sensor_service_errors_t SensorService::register_sensor(ISensor *sensor, unsigned long interval_ms)
{
    if (_count >= MAX_SENSORS || sensor == nullptr)
    {
        Logger::log(log_level::ERROR, "[SensorService] Registration failed for %s", sensor ? sensor->name() : "null");
        return sensor_service_errors_t::SENSOR_SERVICE_ERROR;
    }

    _sensors[_count] = {
        .sensor = sensor,
        .interval_ms = interval_ms,
        .last_read_ms = 0,
        .last_read_duration_ms = 0,
        .last_status = SENSORS_NOT_INITIALIZED,
        .fail_count = 0,
        .enabled = true,
    };

    Logger::log(log_level::INFO, "[SensorService] Registered %s @ %lums",
                sensor->name(), interval_ms);
    _count++;

    return sensor_service_errors_t::SENSOR_SERVICE_OK;
}

sensor_errors_t SensorService::init()
{
    uint8_t failed = 0;

    for (uint8_t i = 0; i < _count; i++)
    {
        SensorEntry &entry = _sensors[i];
        sensor_errors_t result = entry.sensor->init();

        if (result != SENSORS_OK)
        {
            Logger::log(log_level::ERROR, "[SensorService] %s init failed",
                        entry.sensor->name());
            entry.enabled = false;
            entry.last_status = result;
            failed++;
        }
        else
        {
            Logger::log(log_level::INFO, "[SensorService] %s init OK",
                        entry.sensor->name());
            entry.last_read_ms = esp_timer_get_time() / 1000;
        }
    }

    _update_status();

    if (failed == _count)
    {
        Logger::log(log_level::ERROR, "[SensorService] All sensors failed init");
        return SENSORS_ERROR;
    }

    return SENSORS_OK;
}

void SensorService::run()
{
    uint64_t now = esp_timer_get_time() / 1000;
    for (uint8_t i = 0; i < _count; i++)
    {
        SensorEntry &entry = _sensors[i];
        if (!entry.enabled)
        {
            continue;
        }
        // Logger::log(log_level::ERROR, "[SensorService] Running sensor read for %s at interval %lums", entry.sensor->name(), entry.interval_ms);
        uint64_t delta = now - entry.last_read_ms;
        // Logger::log(
        //     log_level::ERROR,
        //     "now=%llu last=%lu delta=%llu interval=%lu",
        //     now,
        //     entry.last_read_ms,
        //     now - entry.last_read_ms,
        //     entry.interval_ms);
        if (delta >= entry.interval_ms)
        {
            Logger::log(
                log_level::INFO,
                "READ TRIGGERED %s",
                entry.sensor->name());

            _read_sensor(entry);

            entry.last_read_ms = now;
        }
    }

    _update_status();
}

void SensorService::_read_sensor(SensorEntry &entry)
{
    uint64_t start = esp_timer_get_time() / 1000;
    sensor_errors_t result = entry.sensor->read();
    Logger::log(log_level::DEBUG, "[SensorService] %s read result: %d", entry.sensor->name(), result);
    uint64_t end = esp_timer_get_time() / 1000;

    entry.last_read_duration_ms = end - start;
    entry.last_status = result;

    if (result != SENSORS_OK)
    {
        entry.fail_count++;
        Logger::log(log_level::WARN, "[SensorService] %s read failed (%d/%d)",
                    entry.sensor->name(), entry.fail_count, MAX_FAIL_COUNT);
        if (entry.fail_count >= MAX_FAIL_COUNT)
        {
            entry.enabled = false;
            Logger::log(log_level::ERROR, "[SensorService] %s disabled — max fails reached",
                        entry.sensor->name());
        }
    }
    else
    {
        entry.fail_count = 0;
    }
}

void SensorService::_update_status()
{
    uint8_t failed = 0;
    uint8_t healthy = 0;

    for (uint8_t i = 0; i < _count; i++)
    {
        if (!_sensors[i].enabled)
            continue;
        if (_sensors[i].fail_count >= MAX_FAIL_COUNT)
        {
            failed++;
        }
        else
        {
            healthy++;
        }
    }

    if (failed == 0)
    {
        _status = sensor_service_status_t::SENSOR_SERVICE_OKAY;
    }
    else if (healthy > 0)
    {
        _status = sensor_service_status_t::SENSOR_SERVICE_DEGRADED;
    }
    else
    {
        _status = sensor_service_status_t::SENSOR_SERVICE_FAILED;
    }
}

sensor_errors_t SensorService::recover()
{
    uint8_t failed = 0;

    for (uint8_t i = 0; i < _count; i++)
    {
        SensorEntry &entry = _sensors[i];

        if (entry.fail_count < MAX_FAIL_COUNT)
            continue; // healthy, skip

        Logger::log(log_level::WARN, "[SensorService] Attempting recovery of %s",
                    entry.sensor->name());

        sensor_errors_t result = entry.sensor->init();
        if (result == SENSORS_OK)
        {
            entry.fail_count = 0;
            entry.enabled = true;
            entry.last_status = SENSORS_OK;
            Logger::log(log_level::INFO, "[SensorService] %s recovered",
                        entry.sensor->name());
        }
        else
        {
            failed++;
        }
    }

    _update_status();
    return (failed == 0) ? SENSORS_OK : SENSORS_ERROR;
}

sensor_service_status_t SensorService::get_status() const
{
    return _status;
}

bool SensorService::is_healthy() const
{
    return _status != SENSOR_SERVICE_FAILED;
}

const SensorEntry *SensorService::get_entry(uint8_t index) const
{
    if (index >= _count)
    {
        return nullptr; // IS THIS SAFE TO DO
    }

    return &_sensors[index];
}

uint8_t SensorService::get_sensor_count() const
{
    return _count;
}

SensorService *SensorService::get_default_instance()
{
    static SensorService instance;
    return &instance;
}