#include "sd_card.h"
#include "utils/logger.h"
#include "config/config.h"


SD_FS::SD_FS():_spi(FSPI){
    _csPin = SD_CS_PIN;
    _frequency = SD_FREQ_HZ;
    mountpoint = "/sd";
}

SD_FS::~SD_FS(){
    SD.end();
}

SD_FS* SD_FS::get_default_instance() {
    static SD_FS instance;
    return &instance;
}
bool SD_FS::begin() {
    _spi_bus.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    
    if (!SD.begin(_csPin, _spi_bus, _frequency)) {
        Logger::log(log_level::ERROR, "[sd] Card Mount Failed");
        return false;
    }
    Logger::log(log_level::INFO,"[sd] Card Mount Success");
    return true;
}
int SD_FS::get_card_info(sd_card_info &data, card_size_format format) {
    card_info.card_type = SD.cardType();

    // card_info.card_type_str = cardTypeToString(card_info.card_type);

    card_info.card_size = SD.cardSize() / 1024 ^ format;
    card_info.size_format = format;

    card_info.num_sectors = SD.numSectors();
    card_info.sector_size = SD.sectorSize();
    card_info.total_bytes = SD.usedBytes();

    data = card_info;
    return 0;
}

int SD_FS::listDir(const char* dirname, uint8_t levels) {

    // @TODO:logical bug here to be fixed here
    root = SD.open(dirname);

    if(!root) {
        Logger::log(log_level::ERROR,"Failed to open directory");
        return -1;
    }
    if (!root.isDirectory()) {
        Logger::log(log_level::ERROR,"Not a directory");
        return -1;
    }

    File file = root.openNextFile();

    while (file) {
        if (file.isDirectory()) {
            Logger::log(log_level::DEBUG," DIR: ");
            Serial.println(file.name());
            if (levels) {
                listDir(file.name(), levels - 1);
            } else {
                Logger::log(log_level::DEBUG," FILE: ");
                Logger::log(log_level::DEBUG, file.name());
                Logger::log(log_level::DEBUG," SIZE: ");
                Logger::log(log_level::DEBUG, "sd size: %u", (unsigned)file.size());
            }
            file = root.openNextFile();
        }
    }

    return 0;
}

int SD_FS::createDir(const char* path) {
    Logger::log(log_level::DEBUG,"Reading file: %s", path);
    if (SD.mkdir(path)) {
        Logger::log(log_level::DEBUG, "Dir created: %s", path);
    }
    Logger::log(log_level::ERROR,"Rmdir failed: %s", path);
    return -1;
}

int SD_FS::removeDir(const char* path) {
   Logger::log(log_level::DEBUG,"Removing Dir: %s", path);
    if(SD.rmdir(path)) {
       Logger::log(log_level::DEBUG,"Dir removed");
       return 0;
    } 
    Logger::log(log_level::ERROR,"Rmdir failed");
    return -1;

}

int SD_FS::readFile(const char* path) {
   Logger::log(log_level::DEBUG,"Reading file: %s", path);

    File file = SD.open(path);
    if (!file) {
        Logger::log(log_level::ERROR,"Failed to open file for reading");
        return -1;
    }
    Logger::log(log_level::DEBUG,"Read from file: ");
    // while(file.available()) {
    //     Serial.write(file.read());
    // }
    file.close();
    return 0;
}

int SD_FS::writeFile(const char* path, const char* message) {
    Logger::log(log_level::DEBUG,"Writing file: %s", path);

    File file = SD.open(path, FILE_WRITE);
    if (!file) {
        Logger::log(log_level::ERROR,"Failed to open file for writing");
        return -1;
    }
    if (file.print(message)) {
        Logger::log(log_level::DEBUG,"File written");
    } else {
        Logger::log(log_level::ERROR,"write failed");
        return -1;
    }
    file.close();
    return 0;
}

int SD_FS::appendFile(const char* path, const char* message) {
    Logger::log(log_level::DEBUG,"Appending to file: %s", path);

    File file = SD.open(path, FILE_APPEND);

    if(!file) {
        Serial.println("Failed to open file for appending");
        return -1;
    }
    if (file.print(message)) {
        Serial.println("Message appended");
    } else {
        Serial.println("Append failed");
        return -1;
    }
    file.close();
    return 0;
}

int SD_FS::renameFile(const char* path1, const char* path2) {
    Logger::log(log_level::DEBUG,"Renaming file %s to %s", path1, path2);

    if (SD.rename(path1, path2)) {
        Logger::log(log_level::DEBUG,"File renamed");
    } else {
        Logger::log(log_level::ERROR,"Rename failed");
        return -1;
    }

    return 0;
}

int SD_FS::deleteFile(const char * path) {
    Logger::log(log_level::DEBUG,"Deleting File: %s", path);
    if (SD.remove(path)) {
        Serial.println("File deleted");
        return 0;
    } else {
        Serial.println("Delete failed");
        return -1;
    }
}

int SD_FS::testFileIO(const char* path) {
    File file = SD.open(path);

    static uint8_t buf[512];
    size_t len = 0;
    uint32_t start = millis();
    uint32_t end = start;

    if (file) {
        len = file.size();
        size_t flen = len;
        start = millis();
        while (len) {
            size_t toRead = len;
            if (toRead < 512) {
                toRead = 512;
            }
            file.read(buf, toRead);
            len -= toRead;
        }

        end = millis() - start;
        Serial.printf("%u bytes read for %u ms/n", flen, end);
        file.close();
    } else {
        Serial.println("Failed to open file for reading");
        return -1;
    }

    file = SD.open(path, FILE_WRITE);
    if(!file) {
        Logger::log(log_level::ERROR,"Failed to open file for writing");
        return -1;
    }
    size_t i;
    start = millis();
    for (i = 0; i < 2048; i++) {
        file.write(buf, 512);
    }
    end = millis() - start;
    Logger::log(log_level::DEBUG,"%u bytes written for %u ms", 2048* 512, end);
    file.close();

    return 0;
}
const char* cardTypeToString(uint8_t cardType) {
    switch(cardType) {
        case CARD_NONE_T:
            return "No card";
        case CARD_MMC_T:
            return "MMC";
        case CARD_SD_T:
            return "SD";
        case CARD_SDHC_T:
            return "SDHC";
        case UNKNOWN:
        default:
            return "Unknown";
    }
}

int SD_FS::print_card_info() {
    Serial.println("------SD CARD INFO-----");
    Serial.print("Card Type: ");
    Serial.println(cardTypeToString(card_info.card_type));
    Serial.print("Card Size: ");
    Serial.println(card_info.card_size);
    Serial.print("Number of Sectors: ");
    Serial.println(card_info.num_sectors);
    Serial.print("Sector Size: ");
    Serial.println(card_info.sector_size);
    Serial.print("Total Bytes: ");
    Serial.println(card_info.total_bytes);
    Serial.print("Used Bytes: ");
    Serial.println(card_info.used_bytes);
    Serial.print("Size Format: ");
    Serial.println(card_info.size_format);
    Serial.println("-----------------------");
    return 0;
}

int SD_FS::writeBytes(const char* path, const uint8_t* data, size_t len) {
    File file = SD.open(path, FILE_WRITE);

    if (!file) {
        Logger::log(log_level::ERROR,"[writeBytes]: failed to open%s", path);
        return -1;
    }

    size_t written = file.write(data, len);
    file.close();

    if (written != len) {
        Logger::log(log_level::DEBUG,"[writeBytes]: short write %u/%u to %s", (unsigned)written, (unsigned)len, path);
        return -1;
    }

    return (int)written;
}

int SD_FS::readBytes(const char* path, uint8_t* buf, size_t buf_size, size_t* out_len) {
    File file = SD.open(path, FILE_READ);
    if (!file) {
       Logger::log(log_level::ERROR,"[readBytes]: failed to open %s", path);
        return -1;
    }
    size_t size = file.size();
    if (size > buf_size) {
        Logger::log(log_level::ERROR,"[readBytes]: file %s (%u) exceeds buffer (%u)",
                      path, (unsigned)size, (unsigned)buf_size);
        file.close();
        return -1;
    }
    size_t got = file.read(buf, size);
    file.close();
    if (got != size) {
        Logger::log(log_level::ERROR,"[readBytes]: short read %u/%u from %s",
                      (unsigned)got, (unsigned)size, path);
        return -1;
    }
    if (out_len) *out_len = got;
    return 0;
}

bool SD_FS::exists(const char* path) {
    return SD.exists(path);
}

int SD_FS::ensureDir(const char* path) {
    if (SD.exists(path)) return 0;        // already there
    if (SD.mkdir(path)) {
       Logger::log(log_level::DEBUG,"ensureDir: created %s", path);
        return 0;
    }
    Logger::log(log_level::ERROR,"ensureDir: failed to create %s", path);
    return -1;
}

bool SD_FS::selfTest() {
    Logger::log(log_level::DEBUG,"=== SD binary self-test ===");
    ensureDir("/store");
    ensureDir("/sent");

    uint8_t test[] = { 0xAA, 0xBB, 0x00, 0x01, 0x78, 0xA0, 0xFF };
    if (writeBytes("/store/.selftest", test, sizeof(test)) < 0) {
        Logger::log(log_level::ERROR,"selftest: writeBytes FAILED");
        return false;
    }
    uint8_t back[16]; size_t got = 0;
    if (readBytes("/store/.selftest", back, sizeof(back), &got) < 0) {
        Logger::log(log_level::DEBUG,"selftest: readBytes FAILED");
        return false;
    }
    bool match = (got == sizeof(test));
    for (size_t i = 0; i < sizeof(test) && match; i++)
        if (back[i] != test[i]) match = false;
    Logger::log(log_level::DEBUG,"selftest: wrote %u read %u match=%s",
                  (unsigned)sizeof(test), (unsigned)got, match ? "YES" : "NO");
    deleteFile("/store/.selftest");
    return match;
}

int SD_FS::countFiles(const char* dirname) {
    File dir = SD.open(dirname);
    if (!dir || !dir.isDirectory()) {
        Logger::log(log_level::ERROR, "[sd] countFiles: bad dir %s", dirname);
        return -1;
    }

    int count = 0;
    File f = dir.openNextFile();
    while (f) {
        if (!f.isDirectory()) count++;   // count files only
        f.close();
        f = dir.openNextFile();
    }
    dir.close();
    return count;
}

bool SD_FS::getFileName(const char* dirname, int index,
                        char* name_out, size_t name_size) {
    File dir = SD.open(dirname);
    if (!dir || !dir.isDirectory()) {
        Logger::log(log_level::ERROR, "[sd] getFileName: bad dir %s", dirname);
        return false;
    }

    int i = 0;
    File f = dir.openNextFile();
    while (f) {
        if (!f.isDirectory()) {
            if (i == index) {
                // Found the one we want. Copy its name out.
                const char* n = f.name();
                strncpy(name_out, n, name_size - 1);
                name_out[name_size - 1] = '\0';
                f.close();
                dir.close();
                return true;
            }
            i++;
        }
        f.close();
        f = dir.openNextFile();
    }
    dir.close();
    return false;   // index past the end
}