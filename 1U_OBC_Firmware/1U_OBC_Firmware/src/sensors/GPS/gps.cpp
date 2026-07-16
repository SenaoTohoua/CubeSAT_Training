#include "gps.h"
#include "utils/logger.h"

GPSModule::GPSModule(uint8_t rxPin, uint8_t txPin, int uartPort, GPSMode mode)
    : _serial(uartPort), _gps(&_serial), _mode(mode) {
    // Store pin configuration for begin() method
    _serial.setPins(rxPin, txPin);
}


GPSModule::~GPSModule() {}


sensor_errors_t GPSModule::init() {
    if (_initialized) {
        Logger::log(log_level::WARN, "[GPS] Already initialized, skipping _gps.begin()");
        // just re-check presence without reinitializing bus
    }
    _serial.begin(9600, SERIAL_8N1);
    _gps.begin(9600);
        // Configure NMEA output based on mode
    if (_mode == STANDARD_MODE) {
        // Basic navigation + fix info
        _gps.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
    } else if (_mode == SURVEY_MODE) {
        // RMC, GGA, GSA, GSV for more complete data
        _gps.sendCommand("$PMTK314,0,1,0,1,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0*29");
    }
    
        // Set update rate to 1Hz (1 second)
    _gps.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
    
    // Request antenna status
    _gps.sendCommand(PGCMD_ANTENNA);
    
    // Query firmware version
    _gps.sendCommand(PMTK_Q_RELEASE);

    _initialized = true;

    Logger::log(log_level::DEBUG, "[GPS] Init OK");
    return sensor_errors_t::SENSORS_OK;
}

sensor_errors_t GPSModule::read() {
    if (!_initialized) {
        Logger::log(log_level::ERROR, "[GPS] Read called before init");
        return sensor_errors_t::SENSORS_NOT_INITIALIZED;
    }

    // Drain serial buffer and parse
    while (_serial.available()) {
        _gps.read();
    }

    if (_gps.newNMEAreceived()) {
        _gps.parse(_gps.lastNMEA());
    }

    _data.isFixed = _gps.fix;
    Logger::log(log_level::DEBUG, "[GPS] Satellites: %d, Fix: %d", 
            _gps.satellites, _gps.fix);
    // if (!_gps.fix) {
    //     return sensor_errors_t::SENSORS_NO_FIX;
    // }

    _data.rawLatitude     = _gps.latitude;
    _data.latDir          = _gps.lat;
    _data.rawLongitude    = _gps.longitude;
    _data.lonDir          = _gps.lon;
    _data.latitude        = convertNMEAToDecimal(_gps.latitude, _gps.lat);
    _data.longitude       = convertNMEAToDecimal(_gps.longitude, _gps.lon);
    _data.altitude        = _gps.altitude;
    _data.geoidSeparation = _gps.geoidheight;
    _data.fixQuality      = _gps.fixquality;
    _data.fixQuality3D    = _gps.fixquality_3d;
    _data.satellites      = _gps.satellites;
    _data.hdop            = _gps.HDOP;
    _data.vdop            = _gps.VDOP;
    _data.pdop            = _gps.PDOP;
    _data.speedKmph       = _gps.speed * 1.852f;
    _data.course          = _gps.angle;
    _data.antennaStatus   = _gps.antenna;
    _data.magVariation    = _gps.magvariation;
    _data.magDir          = _gps.mag;

    Logger::log(log_level::DEBUG, "[GPS] Read values: Lat=%.6f %c, Lon=%.6f %c, Alt=%.2f m, Sats=%d, Speed=%.2f km/h",
                _data.latitude, _data.latDir, _data.longitude, _data.lonDir,
                _data.altitude, _data.satellites, _data.speedKmph);
    _last_status = SENSORS_OK;
    return sensor_errors_t::SENSORS_OK;
}

float GPSModule::convertNMEAToDecimal(float nmeaCoord, char dir) {
    // NMEA format: DDMM.MMMM or DDDMM.MMMM
    // DD or DDD = degrees, MM.MMMM = minutes
    int degrees = (int)(nmeaCoord / 100);
    float minutes = nmeaCoord - (degrees * 100);
    float decimal = degrees + (minutes / 60.0);
    
    // Apply direction (N/S or E/W)
    if (dir == 'S' || dir == 'W') {
        decimal = -decimal;
    }
    
    return decimal;
}

GPSModule* GPSModule::get_default_instance() {
    static GPSModule instance(16, 17);
    return &instance;
}