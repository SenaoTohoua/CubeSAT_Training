#ifndef RELAY_H
#define RELAY_H

#include "../actuators.h"

class RELAY: public ActuatorBase {
public:
    RELAY(int relayPin);
    ~RELAY();
    actuators_errors_t init() override;
    void run() override;
    actuators_errors_t execute(actuator_cmd_t cmd, actuator_cmd_params_t params) override;
    actuators_errors_t activateForInterval(uint64_t interval_ms, uint64_t duration_ms);
    const char* name() const override { return "RELAY"; }

    static RELAY* get_default_instance();

    private:
    actuators_errors_t activate() override;
    actuators_errors_t deactivate() override;
    int _relayPin = 6;
    uint64_t _last_activated_ms = 0;
    uint64_t _activated_at_ms = 0;
    actuator_mode_t _previous_mode = ACTUATOR_MODE_COMMAND;
};

#endif // RELAY_H