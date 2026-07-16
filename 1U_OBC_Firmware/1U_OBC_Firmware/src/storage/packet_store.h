#ifndef PACKET_STORE_H
#define PACKET_STORE_H

#include <stdint.h>
#include <stddef.h>
#include "storage/sd_card.h"

// PacketStore — store-and-forward persistence over the SD card.
//
// Layout (one file per packet):
//   /store/NNNNNN.pkt   pending packets, awaiting forward
//   /sent/NNNNNN.pkt    forwarded packets, kept as an audit trail
//
// NNNNNN is a zero-padded record id, so the lowest-numbered file in /store
// is always the OLDEST pending packet (lexical order = chronological order).
//
// Record ids are reboot-safe: init() scans /store and /sent for the highest
// existing id, so a restart never reuses an id or overwrites a file.
//
// Production note: SD cards fragment over time — a real system may need a
// periodic cleaning/compaction routine for the /sent directory.

#define STORE_DIR          "/store"
#define SENT_DIR           "/sent"
#define STORE_MAX_PACKET   256      // max bytes of one stored packet
#define STORE_NAME_LEN     64       // max filename buffer

enum store_result_t : uint8_t {
    STORE_OK = 0,
    STORE_EMPTY,        // nothing pending to read
    STORE_TOO_LARGE,    // packet exceeds STORE_MAX_PACKET
    STORE_ERROR,        // SD / IO failure
};

// Identifies a stored record for a later mark_forwarded() call.
struct store_record_ref {
    uint32_t record_id;     // the NNNNNN id; 0 = invalid
};

class PacketStore {
public:
    static PacketStore* get_default_instance();

    // Bind to an already-begun SD_FS, ensure dirs exist, scan for highest id.
    store_result_t init(SD_FS* sd);

    // Persist a complete packet blob as /store/NNNNNN.pkt.
    store_result_t store_packet(const uint8_t* data, size_t len, uint32_t* out_id);

    // Read the OLDEST pending packet (lowest id in /store) into buf.
    store_result_t read_next_pending(uint8_t* buf, size_t buf_size,
                                     size_t* out_len, store_record_ref* ref);

    // Move /store/NNNNNN.pkt → /sent/NNNNNN.pkt (mark as forwarded).
    store_result_t mark_forwarded(const store_record_ref& ref);

    uint32_t pending_count();
    uint32_t stored_total()    const { return _stored_total; }
    uint32_t forwarded_total() const { return _forwarded_total; }

private:
    PacketStore() {}

    // Build "/store/000123.pkt" (or /sent/...) into out.
    void _make_path(char* out, size_t out_size, const char* dir, uint32_t id);

    // Parse the numeric id from a filename like "000123.pkt" or a full path.
    uint32_t _id_from_name(const char* name);

    // Find the lowest pending id in /store (0 if none pending).
    uint32_t _lowest_pending_id();

    SD_FS*   _sd              = nullptr;
    uint32_t _next_id         = 1;
    uint32_t _stored_total    = 0;
    uint32_t _forwarded_total = 0;
    uint32_t _pending_cached = 0;
    bool     _initialized     = false;

};

#endif // PACKET_STORE_H