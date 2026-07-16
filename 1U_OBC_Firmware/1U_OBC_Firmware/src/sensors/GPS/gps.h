#ifndef GPSMODULE_H
#define GPSMODULE_H

#include "../sensors.h"
#include <Adafruit_GPS.h>
#include <HardwareSerial.h>

enum GPSMode {
    STANDARD_MODE,    // Basic navigation data
    SURVEY_MODE       // Extended data for surveying applications
};

struct GPSData {
    float latitude = 0.0;         // Decimal degrees
    char latDir = 'N';            // N or S
    float longitude = 0.0;        // Decimal degrees
    char lonDir = 'E';            // E or W
    float altitude = 0.0;         // Meters
    float geoidSeparation = 0.0;  // Meters
    uint8_t fixQuality = 0;       // 0=no fix, 1=GPS, 2=DGPS
    uint8_t fixQuality3D = 0;     // 3D fix quality
    uint8_t satellites = 0;       // Number of satellites
    float hdop = 0.0;             // Horizontal dilution of precision
    float vdop = 0.0;             // Vertical dilution of precision
    float pdop = 0.0;             // Position dilution of precision
    float speedKmph = 0.0;        // Speed in km/h
    float course = 0.0;           // Course in degrees
    String utcTime = "";          // UTC time as string (hh:mm:ss)
    String date = "";             // Date as string (dd/mm/yyyy)
    bool isFixed = false;         // Whether we have a fix
    bool antennaStatus = false;   // Antenna status
    float magVariation = 0.0;     // Magnetic variation
    char magDir = ' ';            // Magnetic variation direction
    
    // Raw NMEA format values (before conversion to decimal)
    float rawLatitude = 0.0;      // NMEA format (DDMM.MMMM)
    float rawLongitude = 0.0;     // NMEA format (DDDMM.MMMM)
};

class GPSModule: public SensorBase<GPSData> {
public:
    // Constructor with pin assignments
    GPSModule(uint8_t rxPin, uint8_t txPin, int uartPort = 1, GPSMode mode = STANDARD_MODE);
    ~GPSModule();

    // Initialize GPS module
    sensor_errors_t init() override;

    sensor_errors_t read() override;

    const char* name() const override { return "GPS"; }

    static GPSModule* get_default_instance();

    static float convertNMEAToDecimal(float nmeaCoord, char dir);

    static constexpr unsigned long READ_INTERVAL_MS = 1000;


private:
    HardwareSerial _serial;
    Adafruit_GPS _gps;
    GPSMode _mode;

    uint8_t _rxPin;
    uint8_t _txPin;
    bool _initialized = false;
};

#endif // GPSMODULE_H