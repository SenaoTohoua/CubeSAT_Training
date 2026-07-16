#include "packet_store.h"
#include "utils/logger.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

PacketStore* PacketStore::get_default_instance() {
    static PacketStore instance;
    return &instance;
}

// Build a path like "/store/000123.pkt" into out.
// %06u zero-pads the id to 6 digits so filenames sort chronologically.
void PacketStore::_make_path(char* out, size_t out_size,
                             const char* dir, uint32_t id) {
    snprintf(out, out_size, "%s/%06u.pkt", dir, (unsigned)id);
}

// Parse the id from a filename. Accepts "000123.pkt" or "/store/000123.pkt".
// Returns 0 if the name is not a valid record file.
uint32_t PacketStore::_id_from_name(const char* name) {
    if (name == nullptr) return 0;

    // Strip any leading path — find the last '/' and start after it.
    // (The SD library may return either a basename or a full path.)
    const char* base = name;
    for (const char* p = name; *p; p++) {
        if (*p == '/') base = p + 1;
    }

    // base should now look like "000123.pkt". Parse leading digits.
    // atoi stops at the '.', giving us the numeric id.
    if (base[0] < '0' || base[0] > '9') return 0;   // not a number → skip
    uint32_t id = (uint32_t)atoi(base);
    return id;
}

// Find the lowest pending id in /store (the oldest packet). 0 if none.
uint32_t PacketStore::_lowest_pending_id() {
    int n = _sd->countFiles(STORE_DIR);
    if (n <= 0) return 0;

    uint32_t lowest = 0xFFFFFFFF;
    bool found = false;
    char name[STORE_NAME_LEN];
    for (int i = 0; i < n; i++) {
        if (_sd->getFileName(STORE_DIR, i, name, sizeof(name))) {
            uint32_t id = _id_from_name(name);
            if (id != 0 && id < lowest) { lowest = id; found = true; }
        }
    }
    return found ? lowest : 0;
}

store_result_t PacketStore::init(SD_FS* sd) {
    if (sd == nullptr) return STORE_ERROR;
    _sd = sd;

    _sd->ensureDir(STORE_DIR);
    _sd->ensureDir(SENT_DIR);

    // Single walk of each dir to find the highest id and count pending.
    // (Done inline here, once, instead of repeated countFiles/getFileName.)
    uint32_t highest = 0;
    uint32_t pending = 0;

    for (int pass = 0; pass < 2; pass++) {
        const char* dir = (pass == 0) ? STORE_DIR : SENT_DIR;
        File d = SD.open(dir);
        if (d && d.isDirectory()) {
            File f = d.openNextFile();
            while (f) {
                if (!f.isDirectory()) {
                    uint32_t id = _id_from_name(f.name());   // reuse existing helper
                    if (id > highest) highest = id;
                    if (pass == 0 && id != 0) pending++;      // count pending in /store
                }
                f.close();
                f = d.openNextFile();
            }
            d.close();
        }
    }

    _next_id        = highest + 1;
    _pending_cached = pending;
    _initialized    = true;

    Logger::log(log_level::INFO,
        "[store] init OK — next id %u (pending %u)",
        (unsigned)_next_id, (unsigned)_pending_cached);
    return STORE_OK;
}

store_result_t PacketStore::store_packet(const uint8_t* data, size_t len,
                                         uint32_t* out_id) {
    if (!_initialized) return STORE_ERROR;
    if (data == nullptr || len == 0) return STORE_ERROR;
    if (len > STORE_MAX_PACKET) return STORE_TOO_LARGE;

    uint32_t id = _next_id;
    char path[STORE_NAME_LEN];
    _make_path(path, sizeof(path), STORE_DIR, id);

    if (_sd->writeBytes(path, data, len) < 0) {
        Logger::log(log_level::ERROR, "[store] write failed: %s", path);
        return STORE_ERROR;
    }

    _next_id++;
    _stored_total++;
    _pending_cached++;
    if (out_id) *out_id = id;

    Logger::log(log_level::INFO,
        "[store] stored record %u (%u bytes), pending %u",
        (unsigned)id, (unsigned)len, (unsigned)pending_count());
    return STORE_OK;
}

store_result_t PacketStore::read_next_pending(uint8_t* buf, size_t buf_size,
                                              size_t* out_len,
                                              store_record_ref* ref) {
    if (!_initialized) return STORE_ERROR;
    if (buf == nullptr || out_len == nullptr || ref == nullptr) return STORE_ERROR;

    uint32_t id = _lowest_pending_id();
    if (id == 0) {
        ref->record_id = 0;
        return STORE_EMPTY;
    }

    char path[STORE_NAME_LEN];
    _make_path(path, sizeof(path), STORE_DIR, id);

    if (_sd->readBytes(path, buf, buf_size, out_len) < 0) {
        Logger::log(log_level::ERROR, "[store] read failed: %s", path);
        return STORE_ERROR;
    }

    ref->record_id = id;
    Logger::log(log_level::DEBUG,
        "[store] read record %u (%u bytes)", (unsigned)id, (unsigned)*out_len);
    return STORE_OK;
}

store_result_t PacketStore::mark_forwarded(const store_record_ref& ref) {
    if (!_initialized) return STORE_ERROR;
    if (ref.record_id == 0) return STORE_ERROR;

    char src[STORE_NAME_LEN], dst[STORE_NAME_LEN];
    _make_path(src, sizeof(src), STORE_DIR, ref.record_id);
    _make_path(dst, sizeof(dst), SENT_DIR,  ref.record_id);

    // Rename /store/NNNNNN.pkt → /sent/NNNNNN.pkt.
    // (Production notes: instead of moving to /sent, a real
    //  system may DELETE after the ground station ACKs receipt, to reclaim
    //  space. We keep them here as a visible audit trail for the demo.
    //  Clean up can be implemented to eliminate fragmentation on SD by formatting after all logged
    //  records are sent out )
    
    if (_sd->renameFile(src, dst) < 0) {
        Logger::log(log_level::ERROR,
            "[store] mark_forwarded rename failed: %s → %s", src, dst);
        return STORE_ERROR;
    }

    _forwarded_total++;
    if (_pending_cached > 0) _pending_cached--;
    Logger::log(log_level::INFO,
        "[store] record %u FORWARDED (moved to /sent), pending %u",
        (unsigned)ref.record_id, (unsigned)pending_count());
    return STORE_OK;
}

uint32_t PacketStore::pending_count() {

    return _pending_cached;
}