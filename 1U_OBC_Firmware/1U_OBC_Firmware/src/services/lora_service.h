#ifndef LORA_SERVICE_H
#define LORA_SERVICE_H

#include "connectivity/LoRaComms/LoRaComms.h"
#include "actuators/actuators.h"
#include "config/config.h"
#include "protocol/lora_protocol.h"

typedef enum : unsigned int {
    LORA_SERVICE_OK = 0,
    LORA_SERVICE_DEGRADED = 1,
    LORA_SERVICE_FAILED = 2,
} lora_service_status_t;

typedef enum: unsigned int {
    LORA_STATE_LISTENING = 0, 
    LORA_STATE_RECEIVING = 1,
    LORA_STATE_TRANSMITTING  = 2,
} lora_service_state_t;

class LoRaService {
    public:
    static LoRaService* get_default_instance();
    lora_service_status_t init();
    void run();
    lora_service_status_t get_status() const;
    bool is_healthy() const;
    lora_service_state_t get_state() const;

    private:
    LoRaService() {};
    ~LoRaService(){};

    void _run_state_machine();
    void _set_state(lora_service_state_t new_state);

    void _handle_listening();
    void _handle_receiving();
    void _handle_transmitting();

    void _collect_and_send_telemetry();
    void _build_telemetry_payload();
    void _dispatch_command(const char* buffer, size_t len);
    void _forward_command(const lora_command_payload_t& cmd);

    lora_service_state_t _state = LORA_STATE_LISTENING;
    lora_service_status_t _status = LORA_SERVICE_FAILED;
    bool _initialized = false;


    int64_t _last_telemetry_ms = 0;
    static constexpr int64_t TELEMETRY_INTERVAL_MS = 300000;//1s for TX; // 30s for RX

    static constexpr size_t RX_BUFFER_SIZE = 255;
    static constexpr size_t TX_BUFFER_SIZE = 255;
    uint8_t _seq_num = 0;     // increments 
    lora_packet_t _tx_packet; // packet buffer - no heap
    lora_packet_t _rx_packet; // receive packet buffer
    int _packet_ready_count = 0; // count of packets received since last run

};

#endif