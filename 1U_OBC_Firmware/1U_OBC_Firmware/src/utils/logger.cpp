#include "logger.h"
#include <cstdarg>
#include <Arduino.h>

SemaphoreHandle_t Logger::_serial_mutex = nullptr;

void Logger::init() {
    _serial_mutex = xSemaphoreCreateMutex();
    Serial.println(">>> Logger mutex created <<<");
}
void Logger::log(log_level type, const char* format, ...)  {
    const char* prefix;

    switch (type) {
        case log_level::DEBUG: 
            prefix = "DEBUG";
            break;
        case log_level::INFO:
            prefix = "INFO";
            break;
        case log_level::WARN:
            prefix = "WARN";
            break;
        case log_level::ERROR:
            prefix = "ERROR";
            break;
        default:
            prefix = "DEBUG";
            break;
    }

    const char* color;

    switch (type) {
        case log_level::DEBUG: 
            color =  ANSI_CYAN; 
            break;
        case log_level::INFO: 
            color = ANSI_WHITE; 
            break;
        case log_level::WARN: 
            color =  ANSI_YELLOW; 
            break;
        case log_level::ERROR: 
            color = ANSI_RED; 
            break;
        default:
            color = ANSI_RESET;
            break;
    }
    char buf[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);

    char line[320];
    snprintf(line, sizeof(line), "%s[%8lu ms] [%s] %s%s\r\n",
             color, millis(), prefix, buf, ANSI_RESET);

    if (_serial_mutex != nullptr) {
        xSemaphoreTake(_serial_mutex, portMAX_DELAY);
    } else {
        Serial.println(">>> MUTEX IS NULL <<<");
    }

    // Critical section the whole line prints atomically
    Serial.print(line);
    if (_serial_mutex != nullptr) {
        xSemaphoreGive(_serial_mutex);
    }
}