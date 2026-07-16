#ifndef DHT_SENSOR_H
#define DHT_SENSOR_H

#include "../sensors.h"
#include <DHT.h>

/**
 * @brief Data structure to store temperature and humidity
 * 
 */
struct DHT_Data
{
    float temp = {};
    float hum = {};
};

/**
 * @brief DHT Sensor class
 * 
 */
class DHTSensor:public SensorBase<DHT_Data>
{
public:
    /**
     * @brief Construct a new DHTSensor object
     * 
     */
    DHTSensor(int pin, int type);
    /**
     * @brief Destroy the DHTSensor object
     * 
     */
    ~DHTSensor();
    /**
     * @brief Initialize the DHT sensor
     * 
     */
    sensor_errors_t init() override;
    /**
     * @brief Read the temperature and humidity from the DHT sensor
     * 
     * @return DHT_Data 
     */
    sensor_errors_t read() override;

    const char* name() const override { return "DHT"; }
    /**
     * @brief Get the default instance of the DHT sensor
     * @return DHTSensor
     */
    static DHTSensor* get_default_instance();

    static constexpr unsigned long READ_INTERVAL_MS = 2000;
private:
    int _pin;
    int _type;
    DHT _dht;

};
#endif