#ifndef PIPELINE_TYPES_H
#define PIPELINE_TYPES_H

#include <stdint.h>
#include "storage/packet_store.h"   // for STORE_MAX_PACKET

// PacketBlob — what travels through the pipeline queues, BY VALUE.
//
// A packet is variable-length bytes. FreeRTOS queues copy fixed-size items,
// so we use a fixed-size struct holding the bytes plus the actual length.
// The queue copies the whole struct each time; only `len` bytes are meaningful.
//
// By-value (copy) keeps ownership simple: no pointers shared between tasks,
// no question of who frees what. The copy cost (~258 bytes) is negligible at
// our packet rates.

struct PacketBlob {
    uint8_t  data[STORE_MAX_PACKET];   // packet bytes (up to 256)
    uint16_t len;                       // bytes actually used
};

#endif // PIPELINE_TYPES_H