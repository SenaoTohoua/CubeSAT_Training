#include "obc_controller.h"
#include "protocol/lora_protocol.h"
#include "protocol/forward_protocol.h"
#include "protocol/cubesat_protocol.h"
#include "sensors/sensors.h"
#include "sensors/BME280/bme280_sensor.h"
#include "sensors/DHT/dht_sensor.h"
#include "sensors/GPS/gps.h"
#include "sensors/Analog/analog_sensor.h"
#include "utils/logger.h"
#include "obc_types.h"
#include "esp_timer.h"
#include <esp_task_wdt.h>
#include "pipeline_types.h"
#include "connectivity/LoRaComms/LoRaComms.h"  // à ajouter en haut de obc_controller.cpp

// Five analog sensors file scoped for the slow sensor task.
// ANA1 - io1 SOLAR cURRENT OUT
// ANA2 - io2 LOAD CURRENT  --- light Dependent Sensor
// ANA3 - io3 SOLAR VOLTAGE
// UV - io4 
// LIGHT - shares ANA2 collision

//     AnalogSensor(uint8_t pin, float scale, float offset, const char* name);
static AnalogSensor g_curr_solar(1, 1.0f, 0.0f, "CURR_SOL");
static AnalogSensor g_curr_load (2, 1.0f, 0.0f, "CURR_LOAD");
static AnalogSensor g_voltage   (3, 1.0f, 0.0f, "VOLTAGE");
static AnalogSensor g_guva      (4, 1.0f, 0.0f, "GUVA");
static AnalogSensor g_light     (5, 1.0f, 0.0f, "LIGHT");

QueueHandle_t OBCController::_telemetry_queue = nullptr;
QueueHandle_t OBCController::_forward_queue = nullptr;
SemaphoreHandle_t OBCController::_event_semaphore = nullptr;
hw_timer_t *OBCController::_event_timer = nullptr;
EventGroupHandle_t OBCController::_system_events = nullptr;
EventGroupHandle_t OBCController::_heartbeat_events = nullptr;
SlowSensorData    OBCController::_slow_data = {};
SemaphoreHandle_t OBCController::_slow_data_mutex = nullptr;

OBCController *OBCController::get_default_instance()
{
    static OBCController instance;
    return &instance;
};

void OBCController::init()
{
    Logger::log(log_level::INFO, "[OBC] Initializing OBC Controller...");
    PacketStore::get_default_instance()->init(SD_FS::get_default_instance());
    Logger::log(log_level::INFO, "[OBC] sensor queue created (depth %d, item %d bytes)",
                SENSOR_QUEUE_DEPTH, (int)sizeof(SensorReading));
    
    _telemetry_queue = xQueueCreate(TELEMETRY_QUEUE_DEPTH, sizeof(PacketBlob));

    if (_telemetry_queue == nullptr) {
        Logger::log(log_level::ERROR, "[OBC] Failed to create telemetry_queue");
        return;
    }
    _forward_queue = xQueueCreate(FORWARD_QUEUE_DEPTH, sizeof(PacketBlob));
    if (_forward_queue == nullptr) {
        Logger::log(log_level::ERROR, "[OBC] Failed to create forward_queue");
        return;
    }
    Logger::log(log_level::INFO, "[OBC] telemetry and forward queues created (depth %d, item %d bytes)",
                TELEMETRY_QUEUE_DEPTH, (int)sizeof(PacketBlob));

    _event_semaphore = xSemaphoreCreateBinary();

    if (_event_semaphore == nullptr)
    {
        Logger::log(log_level::ERROR, "[OBC] failed to create event semaphore");
    }

    Logger::log(log_level::INFO, "[OBC] event semaphore created");

    _system_events = xEventGroupCreate();

    if (_system_events == nullptr)
    {
        Logger::log(log_level::ERROR, "[OBC] failed to create event group");
        return;
    }

    _heartbeat_events = xEventGroupCreate();

    if (_heartbeat_events == nullptr)
    {
        Logger::log(log_level::ERROR, "[OBC] failed to create heartbeat group");
        return;
    }

    Logger::log(log_level::INFO, "[OBC] system and heartbeat event groups created");

    _slow_data_mutex = xSemaphoreCreateMutex();

    if (_slow_data_mutex == nullptr)
    {
        Logger::log(log_level::ERROR, "[OBC] failed to create slow data mutex");
        return;
    }

    _event_timer = timerBegin(0, 80, true);
    // pass the function pointer (do not call the function)
    timerAttachInterrupt(_event_timer, &OBCController::_on_timer, true);

    timerAlarmWrite(_event_timer, TIMER_INTERVAL_US, true);

    timerAlarmEnable(_event_timer);

    Logger::log(log_level::INFO, "[OBC] event timer armed (%d us)", TIMER_INTERVAL_US);

    // Create housekeeping task
    // xTaskCreate(
    //   task function   — the function the task runs (must never return)
    //   name            — human-readable, for debugging
    //   stack size      — in words (4 bytes each on ESP32)
    //   parameters      — passed to the task as void* (nullptr here)
    //   priority        — higher number runs preferentially
    //   handle          — output: lets us reference this task later
    // )
    xTaskCreate(
        _housekeeping_task,
        "housekeeping",
        STACK_SIZE_HOUSEKEEPING,
        nullptr,
        PRIORITY_HOUSEKEEPING,
        &_housekeeping_task_handle);

    xTaskCreate(_comms_rx_task,
                "comms_rx",
                STACK_SIZE_COMMS,
                nullptr,
                PRIORITY_COMMS,
                &_comms_rx_task_handle);
    xTaskCreate(_comms_tx_task,
                "comms_tx",
                STACK_SIZE_COMMS,
                nullptr,
                2,
                &_comms_tx_task_handle);
    xTaskCreate(_forward_task,
                "forward",
                STACK_SIZE_FORWARD,
                nullptr,
                PRIORITY_FORWARD,
                &_forward_task_handle);

    xTaskCreate(_storage_task, 
                "storage", 
                STACK_SIZE_STORAGE,
                nullptr,
                PRIORITY_STORAGE,
                &_storage_handle);

    xTaskCreate(_event_task,
                "event",
                STACK_SIZE_EVENT,
                nullptr,
                PRIORITY_EVENT,
                &_event_handle);

    xTaskCreate(_eps_task,
                "eps",
                STACK_SIZE_EPS,
                nullptr,
                PRIORITY_EVENT,
                &_eps_handle);

    xTaskCreate(_watchdog_task,
                "watchdog",
                STACK_WATCHDOG,
                nullptr,
                PRIORITY_WATCHDOG,
                &_watchdog_handle);
    xTaskCreate(_cubesat_telemetry_task,
                "cubesat_tlm",
                STACK_SIZE_CUBESAT,
                nullptr,
                PRIORITY_CUBESAT,
                &_cubesat_task_handle);

    xTaskCreate(_slow_sensor_task,
                "slow_sensor",
                STACK_SIZE_SLOW_SENSOR,
                nullptr,
                PRIORITY_SLOW_SENSOR,
                &_slow_sensor_task_handle);

    Logger::log(log_level::INFO, "[OBC] OBC Init complete - 9 tasks completed");
}

void OBCController::_housekeeping_task(void *params)
{
    Logger::log(log_level::INFO, "[housekeeping] task started");

    uint32_t tick = 0;

    while (true)
    {
        tick++;
        Logger::log(log_level::INFO, "[housekeeping] tick=%u free_heap=%u stack_hwm=%u",
                    tick,
                    (unsigned)xPortGetFreeHeapSize(),                // total free heap size in bytes watches for leaks
                    (unsigned)uxTaskGetStackHighWaterMark(nullptr)); // minimum amount of stack space that has remained for the task since it started (in words) - watches for stack overflows
        
        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_HOUSEKEEPING);
        vTaskDelay(pdMS_TO_TICKS(INTERVAL_HOUSEKEEPING_MS));
    }
    // unreachable code
    vTaskDelete(nullptr); // delete self if we ever exit the loop
}

// void OBCController::_comms_rx_task(void *params)
// {
//     Logger::log(log_level::DEBUG, "[COMMS] task started (consumer)");

//     SensorReading reading;

//     uint8_t edge_seq = 0;
//     uint16_t mock_edge_id = 0xA078; // Assume this device's ID


//     while (true)
//     {
//         // build a realistic edge telemetry payload
//         lora_telemetry_payload_t tlm;

//         memset(&tlm, 0, sizeof(tlm));
//         tlm.bme_temp = 2654; // 26.54*c
//         tlm.bme_humidity  = 5398;     // 53.98 %
//         tlm.bme_pressure  = 81678;    // 816.78 hPa
//         tlm.dht_temp      = 2600;     // 26.00 °C
//         tlm.dht_humidity  = 5500;     // 55.00 %
//         tlm.gps_lat       = 0;
//         tlm.gps_lon       = 0;
//         tlm.gps_alt       = 0;
//         tlm.gps_satellites = 0;
//         tlm.gps_fix       = 0;
//         tlm.relay_active  = 0;
//         tlm.sensor_status = SENSOR_STATUS_BME280_OK | SENSOR_STATUS_DHT_OK;  // 0x03

//         // Build the full packet using your edge protocol
//         lora_packet_t edge_pkt;
//         lora_build_telemetry(&edge_pkt, 
//             mock_edge_id, 
//             LORA_GATEWAY_ID, 
//             edge_seq++, 
//             &tlm, 
//             CRC_MODE_SOFTWARE);
        
//         // uint8_t wire[LORA_MAX_PACKET];
//         PacketBlob blob;
//         size_t packed = lora_pack_for_tx(&edge_pkt, blob.data, sizeof(blob.data));
//         if (packed == 0) {
//             Logger::log(log_level::ERROR, "[comms_rx] pack failed");

//         } else {
//             blob.len = (uint16_t)packed;

//             Logger::log(log_level::INFO, "[Comms_rx] received edge pkt src=0x%04X seq=%u (%u bytes)",
//                 mock_edge_id, edge_seq-1, (unsigned)blob.len
//             );

//             if (xQueueSend(_telemetry_queue, &blob, 0) != pdTRUE) {
//                 Logger::log(log_level::WARN, "[comms_rx] telemetry_queue FULL - dropped");
//             }
//         }
//         xEventGroupSetBits(_heartbeat_events, HEARTBEAT_COMMS_RX);
//         vTaskDelay(pdMS_TO_TICKS(4000)); // a packet every 4s

//     }
// }

void OBCController::_comms_rx_task(void *params)
{
    Logger::log(log_level::INFO, "[COMMS_RX] Task started - Real LoRa Reception with LoRaComms");

    LoRaComms *lora = LoRaComms::getDefaultInstance();
    uint32_t packet_count = 0;

    while (true)
    {
#if INTERRUPT_DRIVEN_RX
        // Interrupt-driven RX remains available but is disabled by config for now.
        if (!lora->is_packet_ready()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
#endif

        int rssi = 0;
        float snr = 0.0f;
        size_t bytes_read = 0;
        uint8_t rx_buf[LORA_MAX_PACKET] = {0};

        // Réception inspirée de ton code existant
        lora_comms_error_t result = lora->receive(
            (char *)rx_buf, &rssi, &snr, sizeof(rx_buf), &bytes_read);

        // Logger::log(log_level::INFO,
        //             "[COMMS_RX] receive result=%d bytes=%u RSSI=%d SNR=%.2f",
        //             (int)result,
        //             (unsigned)bytes_read,
        //             rssi,
        //             snr);

        if (result == lora_comms_error_t::LORA_COMMS_OK && bytes_read > 0)
        {
            packet_count++;

            const char* packet_type = "UNKNOWN";
            uint16_t src_addr = 0;
            lora_packet_t pkt;
            if (lora_unpack_from_rx(rx_buf, bytes_read, &pkt)) {
                src_addr = pkt.header.src_id;
                switch (pkt.header.type) {
                    case PACKET_TELEMETRY:
                        packet_type = "TELEMETRY";
                        break;
                    case PACKET_COMMAND:
                        packet_type = "COMMAND";
                        break;
                    case PACKET_HEARTBEAT:
                        packet_type = "HEARTBEAT";
                        break;
                    case PACKET_DISCOVERY:
                        packet_type = "DISCOVERY";
                        break;
                    case PACKET_ACK:
                        packet_type = "ACK";
                        break;
                    default:
                        packet_type = "OTHER";
                        break;
                }
            }
            
            Logger::log(log_level::INFO, 
                "[COMMS_RX] ✓ Packet #%u received | type=%s | src=0x%04X | RSSI:%d dBm | SNR:%.2f dB | %u bytes",
                packet_count, packet_type, src_addr, rssi, snr, (unsigned)bytes_read);

            // Création du blob pour le pipeline (storage + forward)
            PacketBlob blob;
            blob.len = (uint16_t)bytes_read;
            if (bytes_read <= sizeof(blob.data)) {
                memcpy(blob.data, rx_buf, bytes_read);
            }

            // Envoi dans la queue pour traitement (stockage, forward, etc.)
            if (xQueueSend(_telemetry_queue, &blob, pdMS_TO_TICKS(100)) == pdTRUE) {
                Logger::log(log_level::DEBUG, "[COMMS_RX] Packet sent to telemetry queue");
            } else {
                Logger::log(log_level::WARN, "[COMMS_RX] Telemetry queue full → packet dropped");
            }

            // Dispatch des commandes si c'est un paquet de commande
            // _dispatch_command((const char*)rx_buf, bytes_read);   // Décommente si besoin
        }
        // else if (result != lora_comms_error_t::LORA_COMMS_OK)
        // {
        //     Logger::log(log_level::DEBUG, "[COMMS_RX] No packet or receive error");
        // }
        
        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_COMMS_RX);
        vTaskDelay(pdMS_TO_TICKS(20)); // a packet every 4s
        // Pause selon le mode (polling ou interrupt)
        //vTaskDelay(pdMS_TO_TICKS(INTERRUPT_DRIVEN_RX ? 10 : 50));
    }
}

void OBCController::_event_task(void *params)
{
    Logger::log(log_level::DEBUG, "[EVENT] task started (waits on ISR signal)");

    uint32_t event_count = 0;

    while (true)
    {
        if (xSemaphoreTake(_event_semaphore, portMAX_DELAY) == pdTRUE)
        {
            event_count++;
            Logger::log(log_level::INFO,
                        "[EVENT] woken by ISR — event #%u  stack_hwm=%u",
                        event_count,
                        (unsigned)uxTaskGetStackHighWaterMark(nullptr));
        }
    }
}

void OBCController::_eps_task(void *param)
{
    Logger::log(log_level::DEBUG, "[EPS] task started (safe-mode authority)");
    // Simulated battery level that drains then recovers
    int battery = 100;
    int direction = -5;

    while (true)
    {
        battery += direction;

        if (battery <= 10)
            direction = +5;
        if (battery >= 100)
            direction = -5;

        if (battery < EPS_SAFE_MODE_THRESHOLD)
        {
            xEventGroupSetBits(_system_events, EVENT_SAFE_MODE);
            Logger::log(log_level::WARN, "[EPS] Battery = %d%% - SAFE Mode engaged", battery);
        }
        else
        {
            xEventGroupClearBits(_system_events, EVENT_SAFE_MODE);
            Logger::log(log_level::INFO, "[EPS] Battery = %d%% - nominal", battery);
        }
        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_EPS);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void OBCController::_watchdog_task(void *params)
{
    Logger::log(log_level::INFO, "[watchdog] task started (priority %d)", PRIORITY_WATCHDOG);

    while (true)
    {

        // This feed the hardware watchdog
        vTaskDelay(pdMS_TO_TICKS(WATCHDOG_CHECK_MS));

        EventBits_t bits = xEventGroupGetBits(_heartbeat_events);

        bool all_alive = true;

        if (!(bits & HEARTBEAT_HOUSEKEEPING))
        {
            Logger::log(log_level::ERROR, "[watchdog] HouseKeeping task SILENT — no heartbeat");
            all_alive = false;
        }
        if (!(bits & HEARTBEAT_COMMS_RX))
        {
            Logger::log(log_level::ERROR, "[watchdog] COMMS_RX task SILENT — no heartbeat");
            all_alive = false;
        }
        if (!(bits & HEARTBEAT_EPS))
        {
            Logger::log(log_level::ERROR, "[watchdog] EPS task SILENT — no heartbeat");
            all_alive = false;
        }
        if (all_alive)
        {
            Logger::log(log_level::INFO,
                        "[watchdog] all tasks alive (0x%02X) — system healthy",
                        (unsigned)bits);

            // Feed the hardware watchdog — only when software is confirmed healthy.
            esp_task_wdt_reset();
        }
        else
        {
            Logger::log(log_level::WARN,
                        "[watchdog] FAULT detected — heartbeat bits 0x%02X (expected 0x%02X)",
                        (unsigned)bits, (unsigned)HEARTBEAT_ALL);
            // Progressive escalation strategy
            // 1. log fault
            // 2. Attempt to restart the silent task
            // 3. Enter safe mode (set EVENT_SAFE_MODE)
            // 4. Last resort is stop feeding the hardware watchdog to reset whole system

            // Enter safe mode
            xEventGroupSetBits(_system_events, EVENT_SAFE_MODE);

            Logger::log(log_level::WARN, "[watchdog] entered SAFE MODE due to task fault");
        }
        xEventGroupClearBits(_heartbeat_events, HEARTBEAT_ALL);
    }
}

void OBCController::_storage_task(void* params) {
    Logger::log(log_level::INFO, "[storage] task started");
    PacketStore* store = PacketStore::get_default_instance();
    PacketBlob blob;

    while (true) {
        if (xQueueReceive(_telemetry_queue, &blob, pdMS_TO_TICKS(STORAGE_RX_TIMEOUT_MS)) == pdTRUE) {
            uint32_t id = 0;

            store_result_t r = store->store_packet(blob.data, blob.len, &id);

            if (r != STORE_OK) {
                Logger::log(log_level::WARN, "[storage] store_packet failed (%d)", r);
            }

            // store_packet already logs "stored record N (pending M)" on success
        }
        // heartbeat every loop (fires on store or on timeout)
        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_STORAGE);
    }
}

void OBCController::_forward_task(void* params) {
    Logger::log(log_level::INFO, "[forward] task started");
    PacketStore* store = PacketStore::get_default_instance();
    uint8_t fwd_seq = 0;

    while (true) {
        uint8_t edge_raw[STORE_MAX_PACKET];
        size_t  edge_len = 0;
        store_record_ref ref;

        if (store->read_next_pending(edge_raw, sizeof(edge_raw), &edge_len, &ref) == STORE_OK) {
            PacketBlob blob;
            size_t fwd_len = 0;
            lora_packet_t pkt;
            bool parsed = lora_unpack_from_rx(edge_raw, edge_len, &pkt);

            if (parsed && pkt.header.type == PACKET_COMMAND) {
                // Block 1: command packets from GS to edge device.
                // Preserve the original source/destination addresses from the command.
                lora_packet_t command_packet;
                memset(&command_packet, 0, sizeof(command_packet));
                command_packet.header.magic[0] = LORA_MAGIC_0;
                command_packet.header.magic[1] = LORA_MAGIC_1;
                command_packet.header.version = LORA_PROTOCOL_VERSION;
                command_packet.header.type = PACKET_COMMAND;
                command_packet.header.src_id = pkt.header.src_id;      // GS -> OBC forwarding preserves GS as source
                command_packet.header.dst_id = pkt.header.dst_id;      // edge device is the real destination
                command_packet.header.seq_num = pkt.header.seq_num;
                command_packet.header.chunk_idx = 0;
                command_packet.header.total_chunks = 1;
                command_packet.header.payload_len = pkt.header.payload_len;
                memcpy(command_packet.payload, pkt.payload, pkt.header.payload_len);
                command_packet.crc = lora_crc16((const uint8_t*)&command_packet,
                                               sizeof(lora_header_t) + command_packet.header.payload_len,
                                               CRC_MODE_SOFTWARE);

                size_t packed_len = lora_pack_for_tx(&command_packet, blob.data, sizeof(blob.data));
                if (packed_len > 0) {
                    blob.len = (uint16_t)packed_len;
                    if (xQueueSend(_forward_queue, &blob, pdMS_TO_TICKS(100)) == pdTRUE) {
                        store->mark_forwarded(ref);
                        Logger::log(log_level::INFO,
                            "[forward] command packet forwarded src=0x%04X dst=0x%04X → tx queue",
                            command_packet.header.src_id, command_packet.header.dst_id);
                    } else {
                        Logger::log(log_level::WARN,
                            "[forward] tx queue full — command record %u stays pending",
                            (unsigned)ref.record_id);
                    }
                }
            } else {
                // Block 2: other packets from IOT edge devices to OBC/GS.
                // Wrap them as relay packets for ground-station downlink.
                if (forward_wrap_edge_packet(edge_raw, edge_len,
                                             OBC_NODE_ID, GROUND_STATION_ID,
                                             fwd_seq++, blob.data, sizeof(blob.data), &fwd_len)) {
                    blob.len = (uint16_t)fwd_len;

                    if (xQueueSend(_forward_queue, &blob, pdMS_TO_TICKS(100)) == pdTRUE) {
                        store->mark_forwarded(ref);
                        Logger::log(log_level::INFO,
                            "[forward] record %u wrapped (%u bytes) → tx queue",
                            (unsigned)ref.record_id, (unsigned)fwd_len);
                    } else {
                        Logger::log(log_level::WARN,
                            "[forward] tx queue full — record %u stays pending",
                            (unsigned)ref.record_id);
                    }
                }
            }
        }
        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_FORWARD);
        vTaskDelay(pdMS_TO_TICKS(FORWARD_INTERVAL_MS));
    }
}

// void OBCController::_comms_tx_task(void* params) {
//     Logger::log(log_level::INFO, "[comms_tx] task started (mock downlink)");
//     PacketBlob blob;

//     while (true) {
//         if (xQueueReceive(_forward_queue, &blob,
//                           pdMS_TO_TICKS(COMMS_TX_TIMEOUT_MS)) == pdTRUE) {
//             // Peek the header to log what we're sending.
//             lora_packet_t pkt;
//             const char* type_str = "UNKNOWN";
//             uint16_t src = 0, seq = 0;
//             if (lora_unpack_from_rx(blob.data, blob.len, &pkt)) {
//                 src = pkt.header.src_id;
//                 seq = pkt.header.seq_num;
//                 if (pkt.header.type == PACKET_RELAY)   type_str = "RELAY(edge)";
//                 if (pkt.header.type == PACKET_CUBESAT) type_str = "CUBESAT(own)";
//                 // (PACKET_CUBESAT added when we add cubesat telemetry)
//             }

//             // MOCK transmit — later: lora->send(blob.data, blob.len)
//             Logger::log(log_level::INFO,
//                 "[comms_tx] DOWNLINK %s src=0x%04X seq=%u (%u bytes)",
//                 type_str, src, seq, (unsigned)blob.len);
//         }
//         xEventGroupSetBits(_heartbeat_events, HEARTBEAT_COMMS_TX);
//     }
// }
void OBCController::_comms_tx_task(void* params) {
    Logger::log(log_level::INFO, "[comms_tx] task started");

    LoRaComms* lora = LoRaComms::getDefaultInstance();
    if (lora->begin(true) != lora_comms_error_t::LORA_COMMS_OK) {
        Logger::log(log_level::ERROR, "[comms_tx] LoRa begin() failed — TX disabled");
    }

    PacketBlob blob;
    uint8_t seq = 0;
    int64_t last_cubesat_tx_ms = 0;

    while (true) {
        BaseType_t received = xQueueReceive(_forward_queue, &blob,
                                            pdMS_TO_TICKS(COMMS_TX_TIMEOUT_MS));

        if (received == pdTRUE) {
            lora_packet_t pkt;
            const char* type_str = "RAW";
            uint16_t src = 0, seq_num = 0;
            if (lora_unpack_from_rx(blob.data, blob.len, &pkt)) {
                src = pkt.header.src_id;
                seq_num = pkt.header.seq_num;
                if (pkt.header.type == PACKET_RELAY) {
                    type_str = "RELAY(edge)";
                } else if (pkt.header.type == PACKET_CUBESAT) {
                    type_str = "CUBESAT(own)";
                } else if (pkt.header.type == PACKET_COMMAND) {
                    type_str = "COMMAND(gs->node)";
                }
            }

            lora_comms_error_t result = lora->send(blob.data, blob.len);
            if (result == lora_comms_error_t::LORA_COMMS_OK) {
                Logger::log(log_level::INFO,
                    "[comms_tx] DOWNLINK %s src=0x%04X seq=%u (%u bytes)",
                    type_str, src, seq_num, (unsigned)blob.len);
            } else {
                Logger::log(log_level::ERROR,
                    "[comms_tx] send FAILED (err=%d) %s src=0x%04X seq=%u (%u bytes)",
                    (int)result, type_str, src, seq_num, (unsigned)blob.len);
            }
        } else {
            int64_t now_ms = esp_timer_get_time() / 1000;
            if ((now_ms - last_cubesat_tx_ms) >= CUBESAT_TLM_INTERVAL_MS) {
                SlowSensorData s;
                xSemaphoreTake(_slow_data_mutex, portMAX_DELAY);
                s = _slow_data;
                xSemaphoreGive(_slow_data_mutex);

                lora_cubesat_payload_t p;
                memset(&p, 0, sizeof(p));
                p.bme_altitude = (int32_t)(s.bme_altitude * 100.0f);
                p.dht_temp = (int16_t)(s.temperature * 100.0f);
                p.dht_humidity = (uint16_t)(s.humidity * 100.0f);
                p.gps_lat = (int32_t)(s.gps_lat * 100000.0f);
                p.gps_lon = (int32_t)(s.gps_lon * 100000.0f);
                p.gps_alt = (int32_t)(s.gps_alt * 100.0f);
                p.gps_sats = s.gps_sats;
                p.gps_fix = s.gps_fix;
                p.sensor_status = s.sensor_status;
                p.attitude_roll = 100; p.attitude_pitch = -50; p.attitude_yaw = 200;
                p.angular_rate  = 30;  p.adcs_mode = 1;
                p.current_solar = (int16_t)s.current_solar; p.current_load = (int16_t)s.current_load; p.voltage = (int16_t)s.voltage;
                p.uv_guva = (int16_t)s.uv; p.light = 0;
                p.mode = 0;

                size_t tx_len = 0;
                if (cubesat_build_telemetry(&p, OBC_NODE_ID, GROUND_STATION_ID,
                                            seq++, blob.data, sizeof(blob.data), &tx_len)) {
                    blob.len = (uint16_t)tx_len;
                    lora_comms_error_t result = lora->send(blob.data, blob.len);
                    if (result == lora_comms_error_t::LORA_COMMS_OK) {
                        Logger::log(log_level::INFO,
                            "[comms_tx] periodic cubesat telemetry seq=%u (%u bytes)",
                            (unsigned)(seq - 1), (unsigned)blob.len);
                        last_cubesat_tx_ms = now_ms;
                    } else {
                        Logger::log(log_level::ERROR,
                            "[comms_tx] periodic cubesat telemetry send failed (err=%d)",
                            (int)result);
                    }
                } else {
                    Logger::log(log_level::WARN, "[comms_tx] failed to build cubesat telemetry");
                }
            }
        }

        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_COMMS_TX);
    }
}
void OBCController::_cubesat_telemetry_task(void* params) {
    Logger::log(log_level::INFO, "[cubesat_tlm] task started (mock sensors)");
    uint8_t seq = 0;
    SlowSensorData s;

    while (true) {
        xSemaphoreTake(_slow_data_mutex, portMAX_DELAY);
        s = _slow_data;
        xSemaphoreGive(_slow_data_mutex);

        
        lora_cubesat_payload_t p;
        memset(&p, 0, sizeof(p));
        p.bme_altitude = (int32_t)(s.bme_altitude * 100.0f);
        p.dht_temp = (int16_t)(s.temperature * 100.0f);
        p.dht_humidity = (uint16_t)(s.humidity * 100.0f);
        p.gps_lat = (int32_t)(s.gps_lat * 100000.0f);
        p.gps_lon = (int32_t)(s.gps_lon * 100000.0f);
        p.gps_alt = (int32_t)(s.gps_alt * 100.0f);
        p.gps_sats = s.gps_sats;
        p.gps_fix = s.gps_fix;
        p.sensor_status = s.sensor_status;

        // Mock health payload — real sensors swap in later.
        p.attitude_roll = 100; p.attitude_pitch = -50; p.attitude_yaw = 200;
        p.angular_rate  = 30;  p.adcs_mode = 1;
        p.current_solar = (int16_t)s.current_solar; p.current_load = (int16_t)s.current_load; p.voltage = (int16_t)s.voltage;
        p.uv_guva = (int16_t)s.uv; p.light = 0;
        p.mode = 0;

        PacketBlob blob;
        size_t len = 0;
        if (cubesat_build_telemetry(&p, OBC_NODE_ID, GROUND_STATION_ID,
                                    seq++, blob.data, sizeof(blob.data), &len)) {
            blob.len = (uint16_t)len;
            if (xQueueSend(_forward_queue, &blob, pdMS_TO_TICKS(100)) == pdTRUE) {
                Logger::log(log_level::INFO,
                    "[cubesat_tlm] own telemetry queued seq %u (%u bytes)",
                    seq - 1, (unsigned)len);
            } else {
                Logger::log(log_level::WARN, "[cubesat_tlm] forward_queue full — dropped");
            }
        }
        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_CUBESAT);
        vTaskDelay(pdMS_TO_TICKS(CUBESAT_TLM_INTERVAL_MS));
    }
}

void OBCController::_slow_sensor_task(void* params) {
    Logger::log(log_level::INFO, "[slow_sensor] task started");

    BME280Sensor* bme = BME280Sensor::get_default_instance();
    DHTSensor*    dht = DHTSensor::get_default_instance();
    GPSModule*    gps = GPSModule::get_default_instance();

    bme->init();
    dht->init();
    gps->init();
    g_curr_solar.init();
    g_curr_load.init();
    g_voltage.init();
    g_guva.init();
    // g_light.init();



    while (true) {
        SlowSensorData d = {};

        // ── BME280 — thermal ──
        if (bme->read() == SENSORS_OK && bme->is_healthy()) {
            const BME280Data& b = bme->get_latest();
            // d.temperature  = b.temperature; // Not used, DHT preferred if healthy
            d.humidity     = b.humidity;
            d.bme_altitude = 44330.0f * (1.0f - powf(b.pressure / 101325.0f, 0.1903f));
            d.sensor_status |= CSAT_STATUS_BME280;
        }

        // ── DHT — thermal  ──
        if (dht->read() == SENSORS_OK && dht->is_healthy()) {
            const DHT_Data& h = dht->get_latest();
            d.humidity = h.hum; // humidity not needed in space, but let's read the value none the less
            d.temperature = h.temp; // overwrite 
            d.sensor_status |= CSAT_STATUS_DHT;
        }

        // ── GPS — position ──
        if (gps->read() == SENSORS_OK) {
            const auto& g = gps->get_latest();
            d.gps_lat  = g.latitude;
            d.gps_lon  = g.longitude;
            d.gps_alt  = g.altitude;
            d.gps_sats = g.satellites;
            d.gps_fix  = g.isFixed ? 1 : 0;
            if (g.isFixed) d.sensor_status |= CSAT_STATUS_GPS;
        }

        g_curr_solar.read();
        g_voltage.read();
        g_guva.read();
        g_curr_load.read();

        d.current_solar = g_curr_solar.get_latest().value;
        d.current_load  = g_curr_load.get_latest().value;
        d.voltage       = g_voltage.get_latest().value;
        d.uv            = g_guva.get_latest().value;

        if (g_curr_solar.is_healthy()) d.sensor_status |= CSAT_STATUS_CURR_SOL;
        if (g_curr_load.is_healthy())  d.sensor_status |= CSAT_STATUS_CURR_LOAD;
        if (g_voltage.is_healthy())    d.sensor_status |= CSAT_STATUS_VOLTAGE;
        if (g_guva.is_healthy())       d.sensor_status |= CSAT_STATUS_GUVA;

        d.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000);  // µs → ms

        // Publish to shared store under mutex.
        xSemaphoreTake(_slow_data_mutex, portMAX_DELAY);
        _slow_data = d;
        xSemaphoreGive(_slow_data_mutex);

        Logger::log(log_level::INFO,
            "[slow_sensor] T=%.1fC H=%.1f%% alt=%.0fm | GPS sats=%u fix=%u "
            "| I_sol=%.0f I_load=%.0f V=%.0f UV=%.0f | status=0x%03X",
            d.temperature, d.humidity, d.bme_altitude,
            d.gps_sats, d.gps_fix,
            d.current_solar, d.current_load, d.voltage, d.uv,
            d.sensor_status);

        xEventGroupSetBits(_heartbeat_events, HEARTBEAT_SLOW_SENSOR);
        vTaskDelay(pdMS_TO_TICKS(SLOW_SENSOR_INTERVAL_MS));
    }
}
void IRAM_ATTR OBCController::_on_timer()
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(_event_semaphore, &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}
