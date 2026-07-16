#include "sensors/sensors.h"
#include "dht_sensor.h"
#include "utils/logger.h"

DHTSensor::DHTSensor(int pin = 8, int type=11):_pin(pin), _type(type), _dht(_pin, _type){
}
DHTSensor::~DHTSensor(){
    
}

sensor_errors_t DHTSensor::init() {
    if (_initialized) {
        Logger::log(log_level::WARN, "[DHT] Already initialized, skipping _dht.begin()");
    }
    _dht.begin();
    _initialized = true;
    _last_status = sensor_errors_t::SENSORS_OK;
    Logger::log(log_level::DEBUG, "[DHT] Init OK");
    return sensor_errors_t::SENSORS_OK;
}

sensor_errors_t DHTSensor::read(){

    if (!_initialized) {
        _last_status = SENSORS_NOT_INITIALIZED;
        return sensor_errors_t::SENSORS_NOT_INITIALIZED;
    }
    _data.temp =  _dht.readTemperature();
    _data.hum = _dht.readHumidity();

    Logger::log(log_level::DEBUG, "[DHT] Read values: Temp=%.2f C, Hum=%.2f %%", _data.temp, _data.hum);

    if (isnan(_data.temp) || isnan(_data.hum)) {
        _data.temp = -1;
        _data.hum = -1;
        _last_status = SENSORS_ERROR;
        Logger::log(log_level::ERROR, "[DHT] Read failed");
        return sensor_errors_t::SENSORS_ERROR;  // Error reading from the sensor
    }
    _last_status = SENSORS_OK;
    return sensor_errors_t::SENSORS_OK;
}
DHTSensor* DHTSensor::get_default_instance(){
    static DHTSensor instance(8, 11);
    return &instance;
}