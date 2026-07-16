#ifndef BME280Sensor_H
#define BME280Sensor_H

#include "../sensors.h"
#include <Adafruit_BME280.h>


enum bme_errors_t: unsigned int {
    BME_OK,
    BME_ERROR
};

struct BME280Data {
    float temperature;   // °C
    float humidity;      // %RH
    float pressure;      // hPa
};

class BME280Sensor:public SensorBase<BME280Data> {
    public:
    BME280Sensor();
    ~BME280Sensor();
    sensor_errors_t init() override;
    sensor_errors_t read() override;
    static BME280Sensor* get_default_instance();
    static constexpr unsigned long READ_INTERVAL_MS = 5000;
        const char* name() const override { return "BME280"; }
    private:
    Adafruit_BME280 _bme;

};

#endif // BME280Sensor_H