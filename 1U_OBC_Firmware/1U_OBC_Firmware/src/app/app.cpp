#include "app.h"
#include "utils/logger.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include <chrono>
#include "actuators/Relay/relay.h"

#define MAX_RECOVERY_RETRIES 3

AppController::AppController()
{
}

AppController::~AppController()
{
}

app_errors_t AppController::init()
{
    // Initializes all services ready for run
    Logger::log(log_level::INFO, "Starting apps...");

    // Self test
    // TODO: define self test to be performed if needed
    // Register sensors
    SensorService *sensors = SensorService::get_default_instance();
    sensors->register_sensor(DHTSensor::get_default_instance(), DHTSensor::READ_INTERVAL_MS);
    sensors->register_sensor(BME280Sensor::get_default_instance(), BME280Sensor::READ_INTERVAL_MS);
    sensors->register_sensor(GPSModule::get_default_instance(), GPSModule::READ_INTERVAL_MS);

    // Init sensor service
    if (sensors->init() != SENSORS_OK)
    {
        if (!sensors->is_healthy())
        {
            _set_error(app_errors_t::APP_ERR_INIT_FAIL);
            _set_state(APP_SAFE_STATE);
            _run_state_machine(); // to run APP_SAFE_STATE
            return app_errors_t::APP_ERR_INIT_FAIL;
        }
        // Degraded but still operable
        Logger::log(log_level::WARN, "[App] sensor service degraded, continuing");
    }

    // Register Actuator
    ActuatorService *actuators = ActuatorService::get_default_instance();
    actuators->register_actuator(RELAY::get_default_instance());

    if (actuators->init() != ACTUATORS_OK)
    {
        if (!actuators->is_healthy())
        {
            _set_error(APP_ERR_INIT_FAIL);
            _set_state(APP_SAFE_STATE);
            _run_state_machine();
            return APP_ERR_INIT_FAIL;
        }
        Logger::log(log_level::WARN, "[App] Actuator service degraded, continuing");
    }
    _set_state(APP_RUNNING);
    Logger::log(log_level::INFO, "[App] init complete");

    // Initialize actuators
    // Initialize comms
    LoRaService *lora = LoRaService::get_default_instance();

    if (lora->init() != LORA_SERVICE_OK)
    {
        Logger::log(log_level::ERROR, "[App] LoRa service failed init, continuing");
        // node can still continuing collecting data
        // @TODO Recovery??
    }
    return app_errors_t::APP_OK;
}
app_errors_t AppController::run()
{
    // Initializes all services ready for run
    // Logger::log(log_level::INFO, "Running apps...");

    if (_state == APP_SAFE_STATE)
    {
        Logger::log(log_level::INFO, "[App] APP in safe state. Won't run");
        return app_errors_t::APP_ERROR;
    } // fails to run
    _run_state_machine();
    return app_errors_t::APP_OK;
}

void AppController::_run_state_machine()
{
    switch (_state)
    {
    case APP_RUNNING:
        _feed_watch_dog();
        SensorService::get_default_instance()->run();
        ActuatorService::get_default_instance()->run();
        LoRaService::get_default_instance()->run();
        {
            sensor_service_status_t current = SensorService::get_default_instance()->get_status();
            // if (current != _last_sensor_status)
            // {

            // Serial.println("Sensor service status: " + String(current));
            switch (current)
            {
            case sensor_service_status_t::SENSOR_SERVICE_DEGRADED:

                if (get_state_elapsed_time() >= LOG_INTERVAL_MS)
                {
                    Logger::log(log_level::WARN, "[App] sensor service degraded");
                }
                break;
            case sensor_service_status_t::SENSOR_SERVICE_FAILED:
                _set_error(APP_ERR_SERVICE_FAULT);
                _set_state(APP_RECOVERY);
                Logger::log(log_level::ERROR, "[App] sensor service fault. Entering recovery mode..");
                break;
            case sensor_service_status_t::SENSOR_SERVICE_OKAY:
                // _set_error(APP_OK);
                break;
            default:
                break;
            }
            _last_sensor_status = current;
            // }
        }
        break;
    case APP_RECOVERY:
    {
        int64_t now = esp_timer_get_time() / 1000;

        if ((now - _recovery_last_attempt_ms) < RECOVERY_INTERVAL_MS)
        {
            break; // not time yet, do nothing this tick
        }

        _recovery_last_attempt_ms = now;
        _recovery_retries++;

        Logger::log(log_level::WARN, "[App] recovery attempt %d/%d",
                    _recovery_retries, MAX_RECOVERY_RETRIES);

        if (_recovery_retries >= MAX_RECOVERY_RETRIES)
        {
            _set_error(APP_ERR_MAX_RETRIES);
            _set_state(APP_SAFE_STATE);
            break;
        }

        if (SensorService::get_default_instance()->recover() == SENSORS_OK)
        {
            _recovery_retries = 0;
            _set_state(APP_RUNNING);
        }
    }
    break;
    case APP_SAFE_STATE:
        Logger::log(log_level::ERROR, "[App] Safe state - error %d", _last_error);
        _trigger_watchdog_reset(); // restart machines
        break;
    }
}

app_state_t AppController::get_state()
{
    return _state;
}

void AppController::_set_state(app_state_t new_state)
{
    Logger::log(log_level::INFO, "App transition: %d -> %d", _state, new_state);
    _state = new_state;
    _state_entered_at = esp_timer_get_time() / 1000; // milliseconds millis() overflows after 49 days
}
void AppController::_set_error(app_errors_t err)
{
    _last_error = err;
    Logger::log(log_level::ERROR, "[App] error %d", err);
}

void AppController::_feed_watch_dog()
{
    esp_task_wdt_reset();
}

void AppController::_trigger_watchdog_reset()
{
    Logger::log(log_level::ERROR, "[App] watchdog reset triggered");
    while (true)
    {
        vTaskDelay(portMAX_DELAY);
    }
}
int64_t AppController::get_state_elapsed_time()
{                                                             // esp_timer_get_time-> microseconds
    return (esp_timer_get_time() / 1000) - _state_entered_at; // milliseconds
}
AppController *AppController::get_default_instance()
{
    static AppController app;

    return &app;
}