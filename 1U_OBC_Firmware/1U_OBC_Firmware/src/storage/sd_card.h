#ifndef SD_CARD_H
#define SD_CARD_H

#include "FS.h"
#include "SD.h"
#include "SPI.h"

enum card_type: uint8_t {
    CARD_NONE_T = 0,
    CARD_MMC_T,
    CARD_SD_T,
    CARD_SDHC_T,
    UNKNOWN
};

enum card_size_format: unsigned int {
    BYTE = 0,
    KILO_BYTE,
    MEGA_BYTE,
    GIGA_BYTE,
    TERA_BYTE
};

struct sd_card_info {
    const char* card_type_str;
    uint8_t card_type;
    uint64_t card_size;
    size_t num_sectors;
    size_t sector_size;
    uint64_t total_bytes;
    uint64_t used_bytes;
    card_size_format size_format;
};

class SD_FS
{
    public:
    SD_FS();
    ~SD_FS();
    static SD_FS* get_default_instance();

    bool begin();
    // unsigned int card_type();
    int get_card_info(sd_card_info &data, card_size_format format = card_size_format::MEGA_BYTE);
    int readRAW(uint8_t* buffer, uint32_t sector);
    int writeRAW(uint8_t* buffer, uint32_t sector);
    int listDir(const char * dirname, uint8_t levels);
    int createDir(const char * path);
    int removeDir(const char * path);
    int readFile(const char * path);
    int writeFile(const char * path, const char * message);
    int appendFile(const char * path, const char * message);
    int renameFile(const char * path1, const char * path2);
    int deleteFile(const char * path);
    int testFileIO(const char * path);
    int print_card_info();

    // Binary-safe I/O for packet records
    // (these handle arbitrary bytes including 0x00 — required for packets).

    /**
     * @brief Write raw bytes to a file (binary-safe). Overwrites if exists
     * uses file.write(buf, len) - not print(); any byte value is preserved
     */
    int writeBytes(const char* path, const uint8_t* data, size_t len);
    /**
     * @brief Read raw bytes from a file (binary-safe) into a buf.
     * Sets *out_len to bytes actually read. Returns 0 on success
     */
    int readBytes(const char* path, uint8_t* buf, size_t buf_size, size_t* out_len);
    /**
     * @brief Check whether a path exists
     */
    bool exists(const char* path);
    /**
     * Create a directory if it does not already exist
     */
    int ensureDir(const char* path);   // create dir if it doesn't exist

    /**
     * @brief Write and read-back a binary pattern inclusive of 0x00, return pass or fail
     */
    bool selfTest();

    /**
     * @brief Gives how many files are in the directory
     * @returns Number of files in the directory
     */
    int countFiles(const char* dirname);

    /**
     * @brief Gets the name of the file at position index (0-based) into name_out
     * @returns true if that index exists, false if past the end
     */
    
    bool getFileName(const char* dirname, int index, char* name_out, size_t name_size);


    private:
    File root;
    SPIClass _spi_bus;
    sd_card_info card_info;
    const char* mountpoint;
    SPIClass *_spi;
    uint8_t _csPin;
    uint32_t _frequency;
    
};

#endif // SD_CARD_H