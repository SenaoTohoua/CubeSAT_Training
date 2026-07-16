#include "analog_sensor.h"
#include "utils/logger.h"
#include <Arduino.h>

AnalogSensor::AnalogSensor(uint8_t pin, float scale, float offset, const char* name)
    : _pin(pin), _scale(scale), _offset(offset), _name(name) {}

AnalogSensor::~AnalogSensor() {}

sensor_errors_t AnalogSensor::init() {
    pinMode(_pin, INPUT);
    // ESP32 ADC: 12-bit (0–4095), attenuation for full 0–3.3V range.
    analogReadResolution(12);
    analogSetPinAttenuation(_pin, ADC_11db);   // ~0–3.3V range
    _initialized = true;
    _last_status = SENSORS_OK;
    Logger::log(log_level::DEBUG, "[%s] Init OK (pin %u)", _name, _pin);
    return SENSORS_OK;
}

sensor_errors_t AnalogSensor::read() {
    if (!_initialized) {
        _last_status = SENSORS_NOT_INITIALIZED;
        return SENSORS_NOT_INITIALIZED;
    }
    _data.raw   = analogRead(_pin);
    _data.value = _data.raw * _scale + _offset;
    _last_status = SENSORS_OK;
    return SENSORS_OK;
}