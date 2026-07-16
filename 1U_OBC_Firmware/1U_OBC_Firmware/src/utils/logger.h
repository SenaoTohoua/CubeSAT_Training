#ifndef LOGGER_H
#define LOGGER_H

#include <string>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdarg.h>

#define ANSI_RESET   "\033[0m"
#define ANSI_WHITE   "\033[37m"
#define ANSI_CYAN    "\033[36m"
#define ANSI_YELLOW  "\033[33m"
#define ANSI_RED     "\033[31m"

enum log_level: unsigned int {
    INFO = 0,
    DEBUG,
    WARN,
    ERROR
};

class Logger {
    public:
    Logger();
    static void init(); // creates the mutex
    static void log(log_level type, const char* format, ...);
    
    private:
    static SemaphoreHandle_t _serial_mutex;

};

#endif // LOGGER_h