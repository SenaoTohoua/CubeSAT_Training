#ifndef SENSORS_SENSORS_H
#define SENSORS_SENSORS_H

enum sensor_errors_t : unsigned int {
    SENSORS_OK,
    SENSORS_ERROR,
    SENSORS_NO_FIX,
    SENSORS_NOT_INITIALIZED
};

class ISensor {
    // Provides an untemplated sensor interface
public:
    virtual ~ISensor() = default;
    virtual sensor_errors_t init() = 0;
    virtual sensor_errors_t read() = 0;
    virtual bool is_healthy() const = 0;
    virtual const char* name() const = 0;

};

template<typename DataType>
class SensorBase: public ISensor {
public:

    const DataType& get_latest() const {
        return _data;
    }
    bool is_healthy() const override {
        return _initialized && _last_status == SENSORS_OK;
    }

protected:
    DataType _data{};
    bool _initialized = false;
    sensor_errors_t _last_status = sensor_errors_t::SENSORS_NOT_INITIALIZED;
};

#endif // SENSORS_SENSORS_H