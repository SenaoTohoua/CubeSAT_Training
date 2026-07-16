#ifndef OBC_CONFIG_H
#define OBC_CONFIG_H


/*
 * @brief Task priorities
 * Higher number means higher priority. Priority = 0 is reserved for the idle task. not to be used
 */
#define PRIORITY_WATCHDOG 5 // Highest and must run
#define PRIORITY_EVENT 3
#define PRIORITY_STORAGE 3
#define PRIORITY_SENSOR 2 
#define PRIORITY_COMMS 3
#define PRIORITY_HOUSEKEEPING 1
#define PRIORITY_FORWARD 2
#define PRIORITY_CUBESAT 2
#define PRIORITY_SLOW_SENSOR 1


/**
 * @brief Task stack sizes in words (1 word = 4 bytes)
 * The stack size is the amount of memory allocated for a task's stack.
 * (2048 words = 8192 bytes/ 8KB)
 * 
 */
#define STACK_WATCHDOG 4096
#define STACK_SIZE_EVENT 4096
#define STACK_SIZE_SENSOR 4096
#define STACK_SIZE_COMMS 4096
#define STACK_SIZE_HOUSEKEEPING 4096
#define STACK_SIZE_EPS 4096
#define STACK_SIZE_STORAGE 4096
#define STACK_SIZE_FORWARD 4096
#define STACK_SIZE_CUBESAT 4096
#define STACK_SIZE_SLOW_SENSOR 4096

/**
 * @brief Task intervals in milliseconds
 * The interval is the time between task executions.
 */
#define WATCHDOG_CHECK_MS 8000 // 8sec -> longer than the slowest monitored task's interval
#define INTERVAL_HOUSEKEEPING_MS 5000
#define INTERVAL_SENSOR_MS 2000
#define TIMER_INTERVAL_US 1000000 // 1sec
#define SLOW_SENSOR_INTERVAL_MS 1000 

#define STORAGE_RX_TIMEOUT_MS 2000 // Storage task will wake to heartbeat
#define COMMS_RX_TIMEOUT_MS 2000 // Comms task will wake to heartbeat
#define COMMS_TX_TIMEOUT_MS 2000
#define FORWARD_INTERVAL_MS 2000 // Forward task will wake to heartbeat
#define CUBESAT_TLM_INTERVAL_MS 5000 // CubeSat telemetry task will wake to heartbeat

#define SENSOR_QUEUE_DEPTH 10 // Queue Holds upto 10 sensor readings
#define TELEMETRY_QUEUE_DEPTH 10 // Edge packets waiting to be stored.
#define FORWARD_QUEUE_DEPTH 10 // Edge packets waiting to be forwarded.

//  System event group bits
// Each bit is a system-wide flag any task can check.
// Up to 24 usable bits (FreeRTOS) reserves the top 8
#define EVENT_SAFE_MODE (1 << 0) // System in safe mode - minimize activity
#define EVENT_EPS_FAULT (1 << 1) // Power subsystem fault
#define EVENT_COMMS_FAULT (1 << 2) // Comms subsystems fault

// EPS power threshold for triggering safe mode (placeholder value)
#define EPS_SAFE_MODE_THRESHOLD 20 // battery percent

// Heartbeat bits (one per monitored task)
// Each task sets its bit every loop. Watchdog checks they're all set
#define HEARTBEAT_HOUSEKEEPING (1 << 0)
#define HEARTBEAT_COMMS_RX (1 << 1)
#define HEARTBEAT_EPS (1 << 2)
#define HEARTBEAT_STORAGE (1 << 3)
#define HEARTBEAT_FORWARD (1 << 4)
#define HEARTBEAT_COMMS_TX (1 << 5) 
#define HEARTBEAT_CUBESAT (1 << 6)
#define HEARTBEAT_SLOW_SENSOR (1 << 7)

// All heartbeat combined the watchdog checks for this exact pattern
#define HEARTBEAT_ALL (HEARTBEAT_HOUSEKEEPING | HEARTBEAT_COMMS_RX | HEARTBEAT_EPS | HEARTBEAT_STORAGE | HEARTBEAT_FORWARD | HEARTBEAT_COMMS_TX | HEARTBEAT_CUBESAT)

// WATCHDOG


#endif // OBC_CONFIG_H