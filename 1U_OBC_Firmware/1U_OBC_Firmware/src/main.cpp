#include <Arduino.h>
#include "app/obc_controller.h"
#include "utils/logger.h"
#include "storage/sd_card.h"
#include "SPI.h"
#include "Wire.h"


// One-off SD binary self-test — call once at startup to confirm the card works.
void sd_binary_selftest(SD_FS& sd) {
    Serial.println("=== SD binary self-test ===");

    if (!sd.begin()) {
        Serial.println("SD self-test: begin() FAILED");
        return;
    }

    sd.ensureDir("/store");
    sd.ensureDir("/sent");

    // Write a known binary pattern including a 0x00 byte (the tricky case).
    uint8_t test[] = { 0xAA, 0xBB, 0x00, 0x01, 0x78, 0xA0, 0xFF };
    if (sd.writeBytes("/store/test.pkt", test, sizeof(test)) < 0) {
        Serial.println("SD self-test: writeBytes FAILED");
        return;
    }

    // Read it back and compare byte-for-byte.
    uint8_t back[16];
    size_t  got = 0;
    if (sd.readBytes("/store/test.pkt", back, sizeof(back), &got) < 0) {
        Serial.println("SD self-test: readBytes FAILED");
        return;
    }

    bool match = (got == sizeof(test));
    for (size_t i = 0; i < sizeof(test) && match; i++)
        if (back[i] != test[i]) match = false;

    Serial.printf("SD self-test: wrote %u bytes, read %u bytes, match=%s\n",
                  (unsigned)sizeof(test), (unsigned)got, match ? "YES" : "NO");

    // Clean up the test file.
    sd.deleteFile("/store/test.pkt");
    Serial.println("=== SD self-test done ===");
}
// TEMPORARY I2C scanner — run once to identify all devices on the bus.
void i2c_scan() {
    Serial.println("\r\n=== I2C scan ===");
    Wire.begin(38, 39);
    int found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("  device at 0x%02X\r\n", addr);
            found++;
        }
    }
    Serial.printf("=== %d device(s) found ===\r\n", found);
    // Expected: 0x76 BME280, 0x68 MPU6050, 0x1E HMC5883L OR 0x0D QMC5883L
}
void setup(){
    Serial.begin(115200);
    delay(2000);
    Logger::init();
    i2c_scan();

    SD_FS* sd = SD_FS::get_default_instance();

    if (!sd->begin()) {
        Logger::log(log_level::DEBUG, "[main] SD begin() Failed");
    } else {
        sd->selfTest();
    };
    Logger::init();
    Logger::log(log_level::INFO, "[main] Starting OBC Controller...");
    OBCController* app = OBCController::get_default_instance();
    if (app == nullptr) {
        Logger::log(log_level::ERROR, "[main] Fatal Error: nullptr");
        // while(true) { delay(1000); }
    }
    app->init();
}

void loop(){
    vTaskDelay(pdMS_TO_TICKS(1000)); 
    // main loop does nothing, all tasks are handled by FreeRTOS tasks
}
