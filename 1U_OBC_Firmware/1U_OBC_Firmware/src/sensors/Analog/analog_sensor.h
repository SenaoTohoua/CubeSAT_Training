#ifndef ANALOG_SENSOR_H
#define ANALOG_SENSOR_H

#include "../sensors.h"
#include <stdint.h>

struct AnalogData {
    uint16_t raw;        // raw ADC count (0–4095 on ESP32 12-bit)
    float    value;      // scaled engineering value (mA, mV, index, lux)
};

// Generic analog (ADC) sensor. One class, many instances — each configured
// with its pin, a scale factor, and an offset. Reads the ADC and converts:
//   value = raw * scale + offset
// The scale/offset are chosen per sensor to turn raw counts into real units.
class AnalogSensor : public SensorBase<AnalogData> {
public:
    AnalogSensor(uint8_t pin, float scale, float offset, const char* name);
    ~AnalogSensor();

    sensor_errors_t init() override;
    sensor_errors_t read() override;
    const char* name() const override { return _name; }

private:
    uint8_t     _pin;
    float       _scale;
    float       _offset;
    const char* _name;
};

#endif