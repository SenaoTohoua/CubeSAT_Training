#ifndef OBC_TYPES_H
#define OBC_TYPES_H

#include <stdint.h>

struct SensorReading {
    uint32_t reading_id; // sequence number
    uint32_t timestamp_ms; // when reading was taken
    float temp;
    float humidity;
};

#endif