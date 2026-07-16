#ifndef OBC_CONTROLLER_H
#define OBC_CONTROLLER_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h" // semaphore API
#include "freertos/event_groups.h" // Event group API
#include "config/obc_config.h"
#include "config/config.h"
#include "storage/sensor_store.h"
#include "esp32-hal-timer.h" // hardware timer


/**
 * @brief OBC Controller creates and owns all FreeRTOS tasks.
 * Only point where FreeRTOS APIs are called. All other classes are FreeRTOS agnostic.
 * 
 */

class OBCController {
    public:
        /**
         * @brief Get the default instance of the OBCController
         * Singleton pattern
         */
        static OBCController* get_default_instance();

        /**
         * @brief Creates all tasks and called once.
         */
        void init();

    private:
        OBCController() = default;
        ~OBCController() = default;
        
        /**
         * @brief Task handles - stored so we can monitor/restart tasks
         * 
         */
        TaskHandle_t _sensor_task_handle = nullptr;
        TaskHandle_t _comms_rx_task_handle = nullptr;
        TaskHandle_t _storage_handle = nullptr;
        TaskHandle_t _housekeeping_task_handle =  nullptr;
        TaskHandle_t _event_handle = nullptr;
        TaskHandle_t _eps_handle = nullptr; 
        TaskHandle_t _watchdog_handle = nullptr;
        TaskHandle_t _comms_tx_task_handle = nullptr;
        TaskHandle_t _forward_task_handle = nullptr;
        TaskHandle_t _cubesat_task_handle = nullptr;
        TaskHandle_t _slow_sensor_task_handle = nullptr;


        /**
         * @brief System wide state bits
         */

         static EventGroupHandle_t _system_events;

        /**
         * @brief Heartbeat events for task liveness
         */
        static EventGroupHandle_t _heartbeat_events;

        /**
         * @brief - Queue handle, used by producers and consumers 
         */
        static QueueHandle_t _sensor_queue;

        /**
         * @brief - Queue handle for telemetry data
         */
        static QueueHandle_t _telemetry_queue;

        /**
         * @brief - Queue handle for forward data
         */
        static QueueHandle_t _forward_queue;

        /**
         * @brief Binary Semaphore - given by the timer ISR, taken by the event task
         * 
         */
        static SemaphoreHandle_t _event_semaphore;

        /**
         * @brief Slow data semaphore
         */
        static SemaphoreHandle_t _slow_data_mutex;

        /**
         * @brief Hardware timer handle
         */
        static hw_timer_t* _event_timer;
        /**
         * @brief Housekeeping task - runs at a fixed interval to monitor system health
         * Must be statiic, non-static members do not match expected signature for FreeRTOS task function.
         */
        static void _housekeeping_task(void* params);

        /**
         * @brief Sensor task - reads sensors
         * 
         */
        static void _sensor_task(void* params);

        /**
         * @brief Comms Task - Transmits data
         */
        static void _comms_rx_task(void* params);

        /**
         * @brief Event task - receives hardware events
         * 
         */
        static void _event_task(void* params);

        /**
         * @brief Sets/clears safe mode
         */
        static void _eps_task(void* params);

        /**
         * @brief Storage task to store packets and data
         */
        static void _storage_task(void* params);
        
        /**
         * @brief Watchdog Task to ensure no failing task
         */
        static void _watchdog_task(void* params);

        /**
         * @brief Forward task
         */
        static void _forward_task(void* params);

        /**
         * @brief Comms TX task
         */
        static void _comms_tx_task(void* params);

        /**
         * @brief CubeSat telemetry task
         */
        static void _cubesat_telemetry_task(void* params);

        /**
         * @brief slow sensor task
         */
        static void _slow_sensor_task(void* params);

        static SlowSensorData _slow_data;

        static void IRAM_ATTR _on_timer();
};
#endif // OBC_CONTROLLER_H