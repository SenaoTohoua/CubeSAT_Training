#ifndef LORA_COMMS_H
#define LORA_COMMS_H

#include <SPI.h>
#include <LoRa.h>
#include "config/config.h"
#include "utils/logger.h"
#include <atomic>
/**
 * https://lora.readthedocs.io/en/latest/ For documentatin on LoRa communications
 * Provides documentation on the LoRa network and its parameters, regurationns and standards of operation
 */
/**
 * @brief Error codes for the LoRa module
 * OK if successful, ERROR otherwise
 * BEGIN_FAIL if the LoRa module fails to start
 * SEND_FAIL if the LoRa module fails to send a message
 * RECEIVE_FAIL if the LoRa module fails to receive a message
 * SET_FREQ_FAIL if the LoRa module fails to set the frequency
 * ERROR if an error occurs
 */
enum class lora_comms_error_t
{
    LORA_COMMS_OK,
    LORA_COMMS_BEGIN_FAIL,
    LORA_COMMS_SEND_FAIL,
    LORA_COMMS_RECEIVE_FAIL,
    LORA_COMMS_SET_FREQ_FAIL,
    LORA_COMMS_NOT_INITIALIZED,
    LORA_COMMS_ERROR
};

/**
 * @brief Configuration for the LoRa module
 */
struct  LoRaBaseConfig
{
    /**
     * @brief Frequency in Hz (433MHz - 915MHz) (depends on region)
     * Typical values are 433MHz (Asia), 868MHz(Europe) and 915MHz(North America)
     * Please see https://www.lansitec.com/blogs/lorawan-frequency-plan-by-country-or-region/ for more information
     */
    int frequency = LORA_FREQUENCY;  // Frequency in Hz (433MHz - 915MHz) (depends on region)

    /**
     * @brief Spreading factor (6 - 12)
     * (7 -8) Lower Spreading factor. Faster data transmission. Lower range and less robust to noise
     * (11 - 12) Higher Spreading factor. Slower data transmission. Higher range and more robust to noise
     * 6  requires a TCXO to be stable nad only used with fixed length packets.
     * 6 has -7.5dB below noise performance 12 has -20dB below noise performance
     */
    int spreadingFactor = 7; // Spreading factor (6 - 12)
    /**
     * @brief Signal bandwidth (7.8 - 500kHz)
     * Common options 125, 250, 500 kHz
     * Lower(Narrower) bandwidths are more robust to noise, better signal penetration and range but have lower data rates
     * Higher(Wider) bandwidths have higher data rates but are more susceptible to noise and have lower range
     * 125kHz is the most common bandwidth
     */
    int signalBandwidth = 500E3; // Signal bandwidth (7.8 - 500 kHz)

    /**
     * @brief Coding rate (5 to 8)
     * Coding rate is the ratio of the number of redundant bits to the number of data bits
     * Higher coding rates provide more error correction at the expense of lower data rates and increased transmission time
     * Lower coding rates provide less error correction at the expense of higher data rates, more interference and decreased transmission time
     * Range (4/5 to 4/8) thus (5 to 8)
     */
    int codingRate = 5; // Coding rate (5 - 8)

    /**
     * @brief Sync word
     * The sync word is used to identify the start of a packet
     * The receiver will only accept packets with the same sync word (Acts as a network identifier)
     * The sync word is typically 1 byte long 8-bit value between 0x00 and 0xFF
     * Prevents cross interference between different networks
     */
    int syncWord = 0x12; // Sync word

    /**
     * @brief Invert I and Q signals
     * Invert I and Q signals to improve receiver sensitivity
     * Prevents signal interference 
     * Tx and Rx must have the same setting and mismatch will prevent comms
     */
    bool invertIQ = false; // Invert I and Q signals

    /**
     * @brief Preamble length (6 - 65535)
     * The preamble is a sequence of alternating 1s and 0s that is used to synchronize the receiver
     * Longer preambles are more robust to noise and interference but increase transmission time
     * Shorter preambles are less robust to noise and interference but decrease transmission time
     */
    int preambleLength = 8; // Preamble length (6 - 65535)

    /**
     * @brief Enable CRC
     * Enable cyclic redundancy check (CRC) to detect errors in the received packet
     * CRC is used to verify the integrity of the received packet
     * 
     */
    bool enableCRC = false; // Enable CRC
};

struct LoRaTxConfig: public LoRaBaseConfig
{
    /**
     * @brief TX power (2 - 17 dBm)
     * The TX power is the strength of the signal transmitted by the LoRa module
     * Higher TX power increases the range of the signal but also increases power consumption
     * Lower TX power decreases the range of the signal but also decreases power consumption
     * The TX power is typically between 2 and 17 dBm but ranges from -3 to 20dBm
     */
    int txPower = 10; // TX power (2 - 17 dBm)

    /**
     * @brie  f current limit in mA
     * The current limit is the maximum current that the LoRa module can draw 
     * (Affects Power Amplifiers output)
     * The current limit is typically between 100 and 120 mA 
     * A maximum of 240mA can be drawn to deliver +20dBm output power
     */
    int currentLimit = 100; // Current limit in mA

    /**
     * @brief Over current protection in mA
     * The over current protection is the maximum current that the LoRa module can draw
     * The over current protection is typically between 100 and 150 mA
     * A maximum of 240mA can be drawn to deliver +20dBm output power
     * OCP limit is 240mA and similar to current limit
     */
    int overCurrentProtection = 150; // Over current protection in mA

    /**
     * @brief High power mode
     * Enable high power amplifier
     * High power mode increases the output power of the LoRa module and range
     * +20dBm output power basically.
     * Need to ensure currentlimit is set appropriately
     */
    bool highPowerMode = false; // Enable high power amplifier
};

struct LoRaRxConfig: public LoRaBaseConfig
{
    /**
     * @brief Gain (0 - 6)
     * Amplifies weak signals to improve receiver sensitivity
     * Higher gain increases the receiver sensitivity but also increases noise
     * -1 means Automatic gain control
     */
    int gain = -1; // Automatic gain control.

    /**
     * @brief Continous mode
     * Continous mode allows the LoRa module to continuously receive packets
     * Continous mode is useful for applications that require the LoRa module to receive packets continuously
     * 
     */
    int continousMode = false; // continous mode

    /**
     * @brief RSSI threshold -30dBm (Strong) to -120dBm (Weak)
     * The RSSI threshold is the minimum signal strength required for the LoRa module to receive a packet
     * Lower RSSI thresholds allow the LoRa module to receive packets with weaker signals but also increase noise
     * Higher RSSI thresholds require the LoRa module to receive packets with stronger signals but also decrease noise
     * Default RSSI is typically -114dBm
     * For maximum sensitivity and range RSSIThresh <= -120dBm (Low noise environments and long range)
     * For maximum noise immunity and reliability RSSIThresh >= -110dBm (High noise environments and short range)
     */
    int rssiThreshold = -100; // RSSI threshold range is -140 to -84 dBm
};

/**
 * @brief Lora Comms and driver class for the LoRa module
 * This class provides an interface to the LoRa module for sending and receiving messages
 */
class LoRaComms 
{
    public:
    /**
     * @brief Construct a new LoRaComms object
     * 
     */

    LoRaComms(int csPin, int resetPin, int irqPin, int sck, int miso, int mosi);

    /**
     * @brief Construct a new LoRaComms object with the specified TX configurations
     * @param config The transmission configuration
     */
    
    ~LoRaComms();

    /**
     * @brief Initialize the LoRa module
     * @return lora_comms_error_t OK if successful, ERROR otherwise
     */
    lora_comms_error_t begin(bool txMode = true);

    /**
     * @brief Send a message using the LoRa module
     * @param message The message to send
     * @return lora_comms_error_t OK if successful, ERROR otherwise
     */
    lora_comms_error_t send(const char* message);
    /**
     * @brief Sends binary data using the LoRa module
     * @param data Binary data
     * @param len size of the binary data
     * @return lora_comms_error_t OK if successful, ERROR otherwise
     */
    lora_comms_error_t send(const uint8_t* data, size_t len);
    /**
     * @brief Receive a message using the LoRa module
     * @param message The message to receive
     * @param rssi The received signal strength indicator
     * @param snr The signal to noise ratio
     * @return lora_comms_error_t OK if successful, ERROR otherwise
     */
    lora_comms_error_t receive(char* message, int* rssi, float* snr, size_t maxLen, size_t* bytes_read);

    /**
     * @brief Receive a message using the LoRa module
     * @param message The message to receive
     * @return lora_comms_error_t OK if successful, ERROR otherwise
     */
    lora_comms_error_t receive(char* message, size_t maxLen); 

    /**
     * @brief Set the transmission mode of the LoRa module
     * Implements and sets the transmission mode with the 
     * necessary configurations
     */
    lora_comms_error_t setTxMode(LoRaTxConfig config);

    /**
     * @brief Set the reception mode of the LoRa module
     * Implements and sets the reception mode with the
     * necessary configurations
     */
    lora_comms_error_t setRxMode(LoRaRxConfig config);

    /**
     * @brief Get the last packet RSSI. Module should be in receive mode
     * and have received a packet
     * @param rssi The received signal strength indicator
     * @return lora_comms_error_t OK if successful, ERROR otherwise
     */
    lora_comms_error_t getLastRssi(int *rssi);

    /**
     * @brief Get the last packet SNR. Module should be in receive mode
     * and have received a packet
     * @param snr The signal to noise ratio
     * @return i
     */
    lora_comms_error_t getLastSnr(float *snr);

    /**
     * @brief FrequencyGetter
     * @param freq Pointer to a frequency variable
     * @return Ok on success, error otherwise
     */
    lora_comms_error_t getCurrentFrequency(long *freq);

    /**
     * @brief Get Default instance of the LoRa module
     * Instantiates the class with the default settings set
     * @return LoRaClass& The default instance of the LoRa module
     */
    static LoRaComms* getDefaultInstance();

    /**
     * @brief gets the current nodes id (Chip id)
     * @return uint32_t
     */
    static uint32_t get_node_id();

    /**
     * @brief Switches to reciever mode
     * @return lora_comms_error_t
     */
    lora_comms_error_t start_rx();

    /**
     * @brief Switches to transmitter mode
     */
    lora_comms_error_t start_tx();

    /**
     * @brief Is set to true when a packet is received and available
     * @return bool true when packet ready, false otherwise
     */
    bool is_packet_ready() const;
    /**
     * @brief Is set when the lora comms is healthy
     * @return bool true
     */
    bool is_healthy() const;

    /**
     * @brief Get current configs
     */

    private:

    static void on_lora_receive(int packetSize);
    LoRaTxConfig _txConfig; // Transmission configurations
    LoRaRxConfig _rxConfig; // Reception configurations

    int _lastPacketSize; // Last packet size
    int _lastRssi; // Last received signal strength indicator
    float _lastSNR; // Last signal to noise ratio

    int _csPin = 9; // Chip select pin
    int _resetPin = 14; // Reset pin
    int _irqPin = 3; // Interrupt pin connected to Dio0 Lora module pin
    int _sck = LORA_SCK_PIN;
    int _miso = LORA_MISO_PIN;
    int _mosi = LORA_MOSI_PIN;
    bool _initialized = false;
    static volatile bool _packet_ready;
    static volatile int _pending_packet_size;
    int _frequency = 433E6; // Frequency in Hz (433MHz - 915MHz) (depends on region)

    boolean _isTX = false; // Current setting is TX or RX

};   

#endif // LORA_COMMS_H



/**
 *  In TX and RX configs, the following must much between TX and RX
 * * spreadingFactor 
 * * signalBandwidth
 * * codingRate
 * * syncWord
 * * invertIQ
 * * preambleLength
 * 
 * oOnly params that differ are 
 * * txPower
 * * gain
 * * overCurrentProtection
*/