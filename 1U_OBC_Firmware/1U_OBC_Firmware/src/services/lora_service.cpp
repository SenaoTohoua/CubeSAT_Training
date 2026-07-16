// src/services/lora_service.cpp
#include "lora_service.h"
#include "sensor_service.h"
#include "actuator_service.h"
#include "sensors/BME280/bme280_sensor.h"
#include "sensors/DHT/dht_sensor.h"
#include "sensors/GPS/gps.h"
#include "actuators/Relay/relay.h"
#include "utils/logger.h"
#include "esp_timer.h"
#include <string.h>
#include <stdio.h>

LoRaService *LoRaService::get_default_instance()
{
    static LoRaService instance;
    return &instance;
}

lora_service_status_t LoRaService::init()
{
    LoRaComms *lora = LoRaComms::getDefaultInstance();

    // start in RX mode — always listening by default
    if (lora->begin(false) != lora_comms_error_t::LORA_COMMS_OK)
    {
        Logger::log(log_level::ERROR, "[LoRaService] init failed");
        _status = LORA_SERVICE_FAILED;
        return _status;
    }
    
    _initialized = true;
    _status = LORA_SERVICE_OK;
    _last_telemetry_ms = esp_timer_get_time() / 1000;

    _set_state(LORA_STATE_LISTENING);
    Logger::log(log_level::INFO, "[LoRaService] init OK node ID: 0x%08X",
                LoRaComms::get_node_id());
    return _status;
}

void LoRaService::run()
{
    if (!_initialized)
        return;
    _run_state_machine();
}

void LoRaService::_run_state_machine()
{
    switch (_state)
    {
    case LORA_STATE_LISTENING:
        _handle_listening();
        break;
    case LORA_STATE_RECEIVING:
        _handle_receiving();
        break;
    case LORA_STATE_TRANSMITTING:
        _handle_transmitting();
        break;
    }
}

void LoRaService::_set_state(lora_service_state_t new_state)
{
    if (new_state == _state)
        return; // no change, no log
    Logger::log(log_level::DEBUG, "[LoRaService] state %d -> %d", _state, new_state);
    _state = new_state;
}

void LoRaService::_handle_listening()
{
    LoRaComms *lora = LoRaComms::getDefaultInstance();

#if INTERRUPT_DRIVEN_RX
    // interrupt mode — only attempt receive if ISR flagged a packet
    bool should_receive = lora->is_packet_ready();
#else
    // polling mode — always attempt receive (parsePacket checks internally)
    bool should_receive = true;
#endif

    if (should_receive)
    {
        int rssi = 0;
        float snr = 0.0f;
        size_t bytes_read = 0;
        uint8_t rx_buf[LORA_MAX_PACKET];

        lora_comms_error_t result = lora->receive(
            (char *)rx_buf, &rssi, &snr, sizeof(rx_buf), &bytes_read);

        if (result == lora_comms_error_t::LORA_COMMS_OK && bytes_read > 0)
        {
            Logger::log(log_level::INFO, "[LoRaService] packet received RSSI:%d SNR:%.2f bytes:%d",
                        rssi, snr, bytes_read);
            _dispatch_command((const char *)rx_buf, bytes_read);
        }
    }

    // telemetry interval check (both modes)
    int64_t now = esp_timer_get_time() / 1000;
    if ((now - _last_telemetry_ms) >= TELEMETRY_INTERVAL_MS)
    {
        _set_state(LORA_STATE_TRANSMITTING);
    }
}

void LoRaService::_handle_receiving()
{
    LoRaComms *lora = LoRaComms::getDefaultInstance();
    Logger::log(log_level::DEBUG, "[LoRaService] packet ready count: %d", _packet_ready_count);
    int rssi = 0;
    float snr = 0.0f;
    size_t bytes_read = 0;
    uint8_t rx_buf[LORA_MAX_PACKET];

    lora_comms_error_t result = lora->receive(
        (char *)rx_buf, &rssi, &snr, sizeof(rx_buf), &bytes_read);

    if (result == lora_comms_error_t::LORA_COMMS_OK)
    {
        Logger::log(log_level::INFO, "[LoRaService] packet received RSSI:%d SNR:%.2f bytes:%d",
                    rssi, snr, bytes_read);
        _dispatch_command((const char*)rx_buf, bytes_read);
    }
    else
    {
        Logger::log(log_level::WARN, "[LoRaService] receive failed");
    }

    _set_state(LORA_STATE_LISTENING);
}
void LoRaService::_handle_transmitting()
{
    _collect_and_send_telemetry();
    _last_telemetry_ms = esp_timer_get_time() / 1000;

    // always return to listening after transmit
    _set_state(LORA_STATE_LISTENING);
}

void LoRaService::_collect_and_send_telemetry()
{
    LoRaComms *lora = LoRaComms::getDefaultInstance();

    _build_telemetry_payload();

    uint8_t tx_buf[LORA_MAX_PACKET];
    size_t tx_len = lora_pack_for_tx(&_tx_packet, tx_buf, sizeof(tx_buf));

    if (tx_len == 0) {
        Logger::log(log_level::ERROR, "[LoRaService] pack_for_tx failed");
        _status = LORA_SERVICE_DEGRADED;
        return;
    }

    lora_comms_error_t result = lora->send(tx_buf, tx_len);

    Logger::log(log_level::DEBUG, "[LoRaService] TX bytes (%d):", tx_len);
    for (size_t i = 0; i < tx_len; i++) {
        Serial.printf("%02X ", tx_buf[i]);
    }
    Serial.println();

    if (result != lora_comms_error_t::LORA_COMMS_OK) {
        Logger::log(log_level::ERROR, "[LoRaService] telemetry send failed");
        _status = LORA_SERVICE_DEGRADED;
    } else {
        Logger::log(log_level::INFO, "[LoRaService] telemetry sent seq:%d size:%d",
                     _seq_num - 1, tx_len);
        _status = LORA_SERVICE_OK;
    }
}
void LoRaService::_build_telemetry_payload()
{
    // collect from sensors
    BME280Data bme = BME280Sensor::get_default_instance()->get_latest();
    DHT_Data dht = DHTSensor::get_default_instance()->get_latest();
    GPSData gps = GPSModule::get_default_instance()->get_latest();

    // collect actuator state
    bool relay_active = RELAY::get_default_instance()->is_active();

    // collect service health
    // sensor_service_status_t sensor_status =
    //     SensorService::get_default_instance()->get_status();
    // Build sensor status bitmask
    uint8_t sensor_status = 0;
    if (BME280Sensor::get_default_instance()->is_healthy())
        sensor_status |= SENSOR_STATUS_BME280_OK;
    if (DHTSensor::get_default_instance()->is_healthy())
        sensor_status |= SENSOR_STATUS_DHT_OK;
    if (GPSModule::get_default_instance()->is_healthy())
        sensor_status |= SENSOR_STATUS_GPS_OK;

    // binary protocol will replace this once packet protocol is built
    // scale floats to integers — no floats in protocol
    lora_telemetry_payload_t payload;
    payload.bme_temp = (int16_t)(bme.temperature * 100);
    payload.bme_humidity = (uint16_t)(bme.humidity);
    payload.bme_pressure = (uint32_t)(bme.pressure * 100);
    payload.dht_temp = (int16_t)(dht.temp * 100);
    payload.dht_humidity = (uint16_t)(dht.hum * 100);
    payload.gps_lat = (int32_t)(gps.latitude * 100000);
    payload.gps_lon = (int32_t)(gps.longitude * 100000);
    payload.gps_alt = (int32_t)(gps.altitude * 100);
    payload.gps_satellites = gps.satellites;
    payload.gps_fix = gps.isFixed ? 1 : 0;
    payload.relay_active = relay_active ? 1 : 0;
    payload.sensor_status = sensor_status;

    // build binary packet
    lora_build_telemetry(
        &_tx_packet,
        LoRaComms::get_node_id() & 0xFFFF, // truncate to uint16_t
        LORA_BROADCAST_ID,
        _seq_num++,
        &payload,
        CRC_MODE_SOFTWARE // swappable to crc_mode_hardware
    );
}

void LoRaService::_dispatch_command(const char *buffer, size_t len)
{
    Logger::log(log_level::DEBUG, "[LoRaService] dispatch: len=%d", len);

    if (buffer == nullptr || len == 0)
        return;

    if (len < sizeof(lora_header_t) + LORA_CRC_SIZE)
    {
        Logger::log(log_level::WARN, "[LoRaService] packet too short %d bytes", len);
        return;
    }

    lora_packet_t pkt;
    if (!lora_unpack_from_rx((const uint8_t*)buffer, len, &pkt)) {
        Logger::log(log_level::WARN, "[LoRaService] unpack failed");
        return;
    }

    if (!lora_validate_packet(&pkt, CRC_MODE_SOFTWARE))
    {
        Logger::log(log_level::WARN, "[LoRaService] invalid packet - dropped");
        return;
    }

    uint16_t this_node_id = LoRaComms::get_node_id() & 0xFFFF;
    if (pkt.header.dst_id != this_node_id && pkt.header.dst_id != LORA_BROADCAST_ID)
    {
        Logger::log(log_level::DEBUG, "[LoRaService] packet not for us — ignored");
        return;
    }

    Logger::log(log_level::DEBUG, "[LoRaService] valid packet type:0x%02X src:0x%04X",
                pkt.header.type, pkt.header.src_id);

    switch (pkt.header.type)
    {
    case PACKET_COMMAND:
    {
        lora_command_payload_t cmd_payload;
        if (!lora_extract_command(&pkt, &cmd_payload))
        {
            Logger::log(log_level::WARN, "[LoRaService] command extract failed");
            return;
        }
        _forward_command(cmd_payload);
        break;
    }
    case PACKET_HEARTBEAT:
        Logger::log(log_level::DEBUG, "[LoRaService] heartbeat from 0x%04X", pkt.header.src_id);
        break;
    case PACKET_DISCOVERY:
        Logger::log(log_level::INFO, "[LoRaService] gateway discovered 0x%04X", pkt.header.src_id);
        break;
    case PACKET_TELEMETRY: {
        lora_telemetry_payload_t telemetry;

        if (!lora_extract_telemetry(&pkt, &telemetry)) {
            Logger::log(log_level::WARN, "[LoRaService] telemetry extract failed");
            return;
        }

        Logger::log(log_level::INFO, "[LoRaService] telemetry from 0x%04X and seq_num %d: BME Temp:%.2f°C Humidity:%.2f%% Pressure:%.2fhPa DHT Temp:%.2f°C Humidity:%.2f%% GPS Lat:%.5f Lon:%.5f Alt:%.2fm Satellites:%d Fix:%d Relay:%d SensorStatus:0x%02X",
                    pkt.header.src_id,
                    pkt.header.seq_num,
                    telemetry.bme_temp / 100.0f,
                    telemetry.bme_humidity / 100.0f,
                    telemetry.bme_pressure / 100.0f,
                    telemetry.dht_temp / 100.0f,
                    telemetry.dht_humidity / 100.0f,
                    telemetry.gps_lat / 100000.0f,
                    telemetry.gps_lon / 100000.0f,
                    telemetry.gps_alt / 100.0f,
                    telemetry.gps_satellites,
                    telemetry.gps_fix,
                    telemetry.relay_active,
                    telemetry.sensor_status);
    }
    break;
    default:
        Logger::log(log_level::WARN, "[LoRaService] unknown packet type 0x%02X", pkt.header.type);
        break;
    }
}

void LoRaService::_forward_command(const lora_command_payload_t &cmd)
{

    // build actuator params from protocol payload
    actuator_cmd_params_t params;
    memset(&params, 0, sizeof(actuator_cmd_params_t));

    // extract flags
    params.set_duration = (cmd.flags & CMD_FLAG_SET_DURATION) != 0;
    params.set_interval = (cmd.flags & CMD_FLAG_SET_INTERVAL) != 0;
    params.set_mode = (cmd.flags & CMD_FLAG_SET_MODE) != 0;

    // apply params if flagged
    if (params.set_duration)
        params.duration_ms = cmd.param1;
    if (params.set_interval)
        params.interval_ms = cmd.param2;

    switch (cmd.target)
    {
    case CMD_TARGET_RELAY:
        Logger::log(log_level::INFO, "[LoRaService] relay cmd:0x%02X", cmd.cmd);
        ActuatorService::get_default_instance()->execute(
            "RELAY",
            (actuator_cmd_t)cmd.cmd,
            params);
        break;

    case CMD_TARGET_SYSTEM:
        Logger::log(log_level::INFO, "[LoRaService] system cmd:0x%02X", cmd.cmd);
        // TODO: system commands — reboot, config update etc
        break;

    default:
        Logger::log(log_level::WARN, "[LoRaService] unknown target 0x%02X", cmd.target);
        break;
    }
}
lora_service_status_t LoRaService::get_status() const { return _status; }
bool LoRaService::is_healthy() const { return _status != LORA_SERVICE_FAILED; }
lora_service_state_t LoRaService::get_state() const { return _state; }