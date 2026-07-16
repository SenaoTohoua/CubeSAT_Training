#ifndef APP_H
#define APP_H
#include "stdint.h"
#include "services/sensor_service.h"
#include "sensors/BME280/bme280_sensor.h"
#include "sensors/DHT/dht_sensor.h"
#include "sensors/GPS/gps.h"
#include "actuators/actuators.h"
#include "services/sensor_service.h"
#include "services/actuator_service.h"
#include "services/lora_service.h"


enum app_errors_t: unsigned int {
    APP_OK = 0,
    APP_ERR_INIT_FAIL,
    APP_ERR_SERVICE_FAULT,
    APP_ERR_MAX_RETRIES,
    APP_ERROR,
};

typedef enum: unsigned int {
    APP_RUNNING = 0,
    APP_RECOVERY,
    APP_SAFE_STATE,
    APP_MAX_STATES,

} app_state_t;
/**
 * 
 */
class AppController {

    public:

    AppController();
    ~AppController();
    // void init();
    app_errors_t init();
    app_errors_t run();
    app_state_t get_state();
    app_errors_t get_last_error();

    static AppController* get_default_instance();

    private:
    void _set_error(app_errors_t err);
    int64_t get_state_elapsed_time();
    void _run_state_machine();
    void _set_state(app_state_t state);
    void _feed_watch_dog();
    void _trigger_watchdog_reset();

    app_state_t _state = APP_RUNNING;
    unsigned long long _state_entered_at = 0;
    unsigned int _recovery_retries = 0;
    app_errors_t _last_error;
    sensor_service_status_t _last_sensor_status = SENSOR_SERVICE_OKAY;
    static constexpr int64_t LOG_INTERVAL_MS = 3000;
    int64_t _recovery_last_attempt_ms = 0;
    static constexpr int64_t RECOVERY_INTERVAL_MS = 5000;


};

#endif // APP_H
