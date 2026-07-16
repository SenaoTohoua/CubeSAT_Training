#ifndef ACTUATORS_H
#define ACTUATORS_H
#include <stdint.h>
#include <Arduino.h>

enum actuators_errors_t : unsigned int
{
    ACTUATORS_OK,
    ACTUATOR_INITIALIZED,
    ACTUATORS_ERROR
};

enum actuator_mode_t : unsigned int
{
    ACTUATOR_MODE_COMMAND,
    ACTUATOR_MODE_AUTO,
};

struct actuator_cmd_params_t
{
    uint64_t duration_ms;
    uint64_t interval_ms;
    actuator_mode_t mode;
    bool set_duration;
    bool set_interval;
    bool set_mode;
};

enum actuator_cmd_t
{
    ACTUATOR_CMD_CONFIGURE,
    ACTUATOR_ACTIVATE,
    ACTUATOR_DEACTIVATE,
    ACTUATOR_SET_INTERVAL,
    ACTUATOR_SET_RUNTIME,
    ACTUATOR_SET_MODE_AUTO,
    ACTUATOR_SET_MODE_CMD
};

class IActuator
{
public:
    virtual ~IActuator() = default;
    virtual actuators_errors_t init() = 0;
    virtual void run() = 0;
    virtual actuators_errors_t execute(actuator_cmd_t cmd, actuator_cmd_params_t params) = 0;
    virtual bool is_active() const = 0;
    virtual bool is_healthy() const = 0;

    virtual const char *name() const = 0;

protected:
    virtual actuators_errors_t activate() = 0;
    virtual actuators_errors_t deactivate() = 0;
};

class ActuatorBase : public IActuator
{
public:
    bool is_healthy() const override
    {
        return _initialized && (_last_status == ACTUATORS_OK || _last_status == ACTUATOR_INITIALIZED);
    }

    bool is_active() const override
    {
        return _is_active;
    }
    void set_interval(uint64_t interval_ms, uint64_t duration_ms)
    {
        _interval_ms = interval_ms;
        _duration_ms = duration_ms;
    }

protected:
    bool _initialized = false;
    bool _is_active = false;
    actuators_errors_t _last_status = ACTUATORS_ERROR;
    actuator_mode_t _mode = ACTUATOR_MODE_COMMAND;
    uint64_t _interval_ms = 0;
    uint64_t _duration_ms = 0;
    uint64_t _temp_runtime_ms = 0;
    uint64_t _temp_interval_ms = 0;
    bool _using_temp = false;
};

#endif // ACTUATORS_H