#include "relay.h"
#include "Arduino.h"
#include "utils/logger.h"

RELAY::RELAY(int relayPin) : _relayPin(relayPin) {};
RELAY::~RELAY() {};

actuators_errors_t RELAY::init()
{
    if (_initialized)
    {
        _last_status = actuators_errors_t::ACTUATOR_INITIALIZED;
        return actuators_errors_t::ACTUATOR_INITIALIZED;
    }
    pinMode(_relayPin, OUTPUT);
    deactivate();
    _last_status = actuators_errors_t::ACTUATORS_OK;
    _initialized = true;

    Logger::log(log_level::INFO, "[RELAY] init done — initialized:%d status:%d",
                _initialized, _last_status);

    return actuators_errors_t::ACTUATORS_OK;
}
actuators_errors_t RELAY::activate()
{
    digitalWrite(_relayPin, HIGH);
    _is_active = true;
    _activated_at_ms = esp_timer_get_time() / 1000;
    _last_status = actuators_errors_t::ACTUATORS_OK;

    return actuators_errors_t::ACTUATORS_OK;
};

actuators_errors_t RELAY::deactivate()
{
    digitalWrite(_relayPin, LOW);
    _is_active = false;
    _using_temp = false;
    _mode = _previous_mode;
    _last_activated_ms = esp_timer_get_time() / 1000;
    _activated_at_ms = 0;
    _last_status = ACTUATORS_OK;
    return ACTUATORS_OK;
};

actuators_errors_t RELAY::execute(actuator_cmd_t cmd, actuator_cmd_params_t params)
{
    switch (cmd)
    {
    case ACTUATOR_CMD_CONFIGURE:
        if (params.set_duration)
            _duration_ms = params.duration_ms;
        if (params.set_interval)
            _interval_ms = params.interval_ms;
        if (params.set_mode)
            _mode = params.mode;
        break;

    case ACTUATOR_ACTIVATE:
    {
        uint64_t temp_runtime = params.set_duration ? params.duration_ms : _duration_ms;
        uint64_t temp_interval = params.set_interval ? params.interval_ms : _interval_ms;

        _previous_mode = _mode;
        _mode = ACTUATOR_MODE_COMMAND; // override auto temporarily
        activate();

        _temp_runtime_ms = temp_runtime;
        _temp_interval_ms = temp_interval;
        _using_temp = true; // flag to indicate temp values are active
    }
    break;

    case ACTUATOR_DEACTIVATE:
        deactivate();
        break;

    case ACTUATOR_SET_INTERVAL:
        if (params.set_interval)
            _interval_ms = params.interval_ms;
        break;

    case ACTUATOR_SET_RUNTIME:
        if (params.set_duration)
            _duration_ms = params.duration_ms;
        break;

    case ACTUATOR_SET_MODE_AUTO:
        _mode = ACTUATOR_MODE_AUTO;
        break;

    case ACTUATOR_SET_MODE_CMD:
        _mode = ACTUATOR_MODE_COMMAND;
        deactivate();
        break;

    default:
        return ACTUATORS_ERROR;
    }
    return ACTUATORS_OK;
}

void RELAY::run()
{
    if (!_initialized)
        return;

    uint64_t now = esp_timer_get_time() / 1000;
    uint64_t effective_runtime = _using_temp ? _temp_runtime_ms : _duration_ms;
    uint64_t effective_interval = _using_temp ? _temp_interval_ms : _interval_ms;

    if (_mode == ACTUATOR_MODE_AUTO)
    {
        if (!_is_active && (now - _last_activated_ms) >= (uint64_t)effective_interval)
        {
            activate();
        }

        if (_is_active && (now - _activated_at_ms) >= (uint64_t)effective_runtime)
        {
            deactivate();
            _last_activated_ms = now;
        }
    }

    if (_mode == ACTUATOR_MODE_COMMAND)
    {
        if (_is_active && _duration_ms > 0 && now - _activated_at_ms >= (uint64_t)effective_runtime)
        {
            deactivate();
        }
    }
}

actuators_errors_t RELAY::activateForInterval(uint64_t interval_ms, uint64_t duration_ms)
{
    _interval_ms = interval_ms;
    _duration_ms = duration_ms;
    _mode = ACTUATOR_MODE_AUTO;
    _last_activated_ms = 0;
    return ACTUATORS_OK;
}

RELAY *RELAY::get_default_instance()
{
    static RELAY instance(6);
    return &instance;
}
