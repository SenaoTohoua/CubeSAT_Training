// src/services/actuator_service.cpp
#include "actuator_service.h"
#include "utils/logger.h"
#include <string.h>

static constexpr uint8_t MAX_ACT_FAIL_COUNT = 3;

ActuatorService *ActuatorService::get_default_instance()
{
    static ActuatorService instance;
    return &instance;
}

bool ActuatorService::register_actuator(IActuator *actuator)
{
    if (_count >= MAX_ACTUATORS || actuator == nullptr)
    {
        Logger::log(log_level::ERROR, "[ActuatorService] Registration failed for %s",
                    actuator ? actuator->name() : "null");
        return false;
    }

    _actuators[_count] = {
        .actuator = actuator,
        .last_status = ACTUATORS_ERROR,
        .fail_count = 0,
        .enabled = true,
    };

    Logger::log(log_level::INFO, "[ActuatorService] Registered %s", actuator->name());
    _count++;
    return true;
}

actuators_errors_t ActuatorService::init()
{
    uint8_t failed = 0;

    for (uint8_t i = 0; i < _count; i++)
    {
        ActuatorEntry &entry = _actuators[i];
        actuators_errors_t result = entry.actuator->init();

        if (result != ACTUATORS_OK)
        {
            Logger::log(log_level::ERROR, "[ActuatorService] %s init failed",
                        entry.actuator->name());
            entry.enabled = false;
            entry.last_status = result;
            failed++;
        }
        else
        {
            Logger::log(log_level::INFO, "[ActuatorService] %s init OK",
                        entry.actuator->name());
            entry.last_status = ACTUATORS_OK;
        }
    }

    _update_status();

    if (failed == _count)
    {
        Logger::log(log_level::ERROR, "[ActuatorService] All actuators failed init");
        return ACTUATORS_ERROR;
    }

    return ACTUATORS_OK;
}

void ActuatorService::run()
{
    for (uint8_t i = 0; i < _count; i++)
    {
        ActuatorEntry &entry = _actuators[i];

        if (!entry.enabled)
            continue;

        entry.actuator->run();

        // update health based on is_healthy()
        if (!entry.actuator->is_healthy())
        {
            entry.fail_count++;
            Logger::log(log_level::WARN, "[ActuatorService] %s unhealthy (%d/%d)",
                        entry.actuator->name(), entry.fail_count, MAX_ACT_FAIL_COUNT);

            if (entry.fail_count >= MAX_ACT_FAIL_COUNT)
            {
                entry.enabled = false;
                Logger::log(log_level::ERROR, "[ActuatorService] %s disabled",
                            entry.actuator->name());
            }
        }
        else
        {
            entry.fail_count = 0;
        }
    }

    _update_status();
}

actuators_errors_t ActuatorService::recover()
{
    uint8_t failed = 0;

    for (uint8_t i = 0; i < _count; i++)
    {
        ActuatorEntry &entry = _actuators[i];

        if (entry.enabled)
            continue; // healthy, skip

        Logger::log(log_level::WARN, "[ActuatorService] Recovering %s",
                    entry.actuator->name());

        actuators_errors_t result = entry.actuator->init();
        if (result == ACTUATORS_OK)
        {
            entry.fail_count = 0;
            entry.enabled = true;
            entry.last_status = ACTUATORS_OK;
            Logger::log(log_level::INFO, "[ActuatorService] %s recovered",
                        entry.actuator->name());
        }
        else
        {
            failed++;
        }
    }

    _update_status();
    return (failed == 0) ? ACTUATORS_OK : ACTUATORS_ERROR;
}

actuators_errors_t ActuatorService::execute(const char *name, actuator_cmd_t cmd,
                                            actuator_cmd_params_t params)
{
    for (uint8_t i = 0; i < _count; i++)
    {
        if (strcmp(_actuators[i].actuator->name(), name) == 0)
        {
            return _actuators[i].actuator->execute(cmd, params);
        }
    }
    Logger::log(log_level::ERROR, "[ActuatorService] Actuator %s not found", name);
    return ACTUATORS_ERROR;
}

void ActuatorService::_update_status()
{
    uint8_t failed = 0;
    uint8_t healthy = 0;

    for (uint8_t i = 0; i < _count; i++)
    {
        if (!_actuators[i].enabled)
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
        _status = ACTUATOR_SERVICE_OK;
    }
    else if (healthy > 0)
    {
        _status = ACTUATOR_SERVICE_DEGRADED;
    }
    else
    {
        _status = ACTUATOR_SERVICE_FAILED;
    }
}

actuator_service_status_t ActuatorService::get_status() const { return _status; }
bool ActuatorService::is_healthy() const { return _status != ACTUATOR_SERVICE_FAILED; }
const ActuatorEntry *ActuatorService::get_entry(uint8_t index) const
{
    if (index >= _count)
        return nullptr;
    return &_actuators[index];
}
uint8_t ActuatorService::get_actuator_count() const { return _count; }