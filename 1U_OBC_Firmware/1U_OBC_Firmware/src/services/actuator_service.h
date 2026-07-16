#ifndef ACTUATOR_SERVICE_H
#define ACTUATOR_SERVICE_H

#include "actuators/actuators.h"
#include <string.h>
static  constexpr uint8_t MAX_ACTUATORS = 4;

enum actuator_service_status_t: unsigned int {
    ACTUATOR_SERVICE_OK = 0,
    ACTUATOR_SERVICE_DEGRADED = 1,
    ACTUATOR_SERVICE_FAILED = 2,
};

struct ActuatorEntry {
    IActuator* actuator;
    actuators_errors_t last_status;
    uint8_t fail_count;
    bool enabled;
};

class ActuatorService {
public:
    static ActuatorService* get_default_instance();
    bool register_actuator(IActuator* actuator);
    actuators_errors_t init();
    void run();
    actuators_errors_t recover();
    actuator_service_status_t get_status() const;
    bool is_healthy() const;
    const ActuatorEntry* get_entry(uint8_t index) const;
    uint8_t  get_actuator_count() const;

    actuators_errors_t execute(const char* name, actuator_cmd_t cmd, actuator_cmd_params_t params);
private:
    ActuatorService() {};
    ~ActuatorService() {};

    void _update_status();

    ActuatorEntry _actuators[MAX_ACTUATORS];
    uint8_t _count = 0;
    actuator_service_status_t _status = ACTUATOR_SERVICE_FAILED;
};

#endif // ACTUATOR_SERVICE_H