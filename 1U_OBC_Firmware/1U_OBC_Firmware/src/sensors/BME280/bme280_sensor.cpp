#include "bme280_sensor.h"
#include "utils/logger.h"
#include <Wire.h>

#define I2C_ADDRESS 0x76

BME280Sensor::BME280Sensor() {};
BME280Sensor::~BME280Sensor() {};

sensor_errors_t BME280Sensor::init() {
    if (_initialized) {
        Logger::log(log_level::WARN, "[BME280] Already initialized, skipping Wire.begin()");
        return sensor_errors_t::SENSORS_OK;
    }
    Wire.begin(38, 39);
    if (!_bme.begin(I2C_ADDRESS)) {
        Logger::log(log_level::ERROR, "[BME280] Initialization failed ");
        return sensor_errors_t::SENSORS_NOT_INITIALIZED;
    }

    _initialized = true;
    _last_status = SENSORS_OK;
    Logger::log(log_level::DEBUG, "[BME280] Init OK");
    return sensor_errors_t::SENSORS_OK;

};

sensor_errors_t BME280Sensor::read() {
    if (!_initialized) {
        _last_status = SENSORS_NOT_INITIALIZED;
        Logger::log(log_level::ERROR, "[BME280] Read called before init");
        return sensor_errors_t::SENSORS_NOT_INITIALIZED;
    }

    _data.temperature = _bme.readTemperature();
    _data.humidity = _bme.readHumidity();
    _data.pressure =  _bme.readPressure();
    Logger::log(log_level::DEBUG, "[BME280] Read values: Temp=%.2f C, Hum=%.2f %%, Pres=%.2f hPa",
                _data.temperature, _data.humidity, _data.pressure / 100.0);

    return sensor_errors_t::SENSORS_OK;
};


BME280Sensor* BME280Sensor::get_default_instance() {
    static BME280Sensor instance;
    return &instance;
}