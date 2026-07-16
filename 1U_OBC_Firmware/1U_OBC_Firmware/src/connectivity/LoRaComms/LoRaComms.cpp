#include "LoRaComms.h"
#include "utils/logger.h"

LoRaComms::LoRaComms(int csPin, int resetPin, int irqPin, int sck, int miso, int mosi) : _csPin(csPin),
                                                                                         _resetPin(resetPin),
                                                                                         _irqPin(irqPin),
                                                                                         _sck(sck),
                                                                                         _miso(miso),
                                                                                         _mosi(mosi)
{
}

LoRaComms::~LoRaComms()
{
    // Deinitialize the LoRa module
    LoRa.end(); // Not sure about this yet
}

lora_comms_error_t LoRaComms::begin(bool txMode)
{
    // Initialize the LoRa module
    if (_initialized)
        return lora_comms_error_t::LORA_COMMS_OK;
    if (_frequency == 0)
        return lora_comms_error_t::LORA_COMMS_SET_FREQ_FAIL;

    SPI.begin(_sck, _miso, _mosi, _csPin);
    LoRa.setSPI(SPI);
    LoRa.setPins(_csPin, _resetPin, _irqPin);

    _isTX = txMode;

    if (!LoRa.begin(_frequency))
    {
        Logger::log(log_level::ERROR, "[LoRa] begin() failed!");
        return lora_comms_error_t::LORA_COMMS_BEGIN_FAIL;
    }

    if (txMode)
    {
        setTxMode(_txConfig);
        Logger::log(log_level::INFO, "[LoRa] TX started at %d Hz", _frequency);
    }
    else
    {
        setRxMode(_rxConfig);
#if INTERRUPT_DRIVEN_RX
        LoRa.onReceive(on_lora_receive);
        LoRa.receive(); // Start listening for packets
        Logger::log(log_level::DEBUG, "[LoRa] RX started (interrupt-driven) at %d Hz RX enabled", _frequency);
#else
        // Polling mode is currently the stable path; the interrupt path is kept compiled but disabled.
        Logger::log(log_level::INFO, "[LoRa] RX started (polling) at %d Hz", _frequency);
#endif
    }
    _initialized = true;

    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::start_rx()
{
    if (!_initialized)
        return lora_comms_error_t::LORA_COMMS_NOT_INITIALIZED;
    setRxMode(_rxConfig);
#if INTERRUPT_DRIVEN_RX
    LoRa.onReceive(on_lora_receive);
    LoRa.receive(); // Start listening for packets
    Logger::log(log_level::DEBUG, "[LoRa] switched to RX (interrupt-driven)");
#endif
    _isTX = false;
    Logger::log(log_level::DEBUG, "[LoRa] switched to RX polling");
    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::start_tx()
{
    if (!_initialized)
        return lora_comms_error_t::LORA_COMMS_NOT_INITIALIZED;
    setTxMode(_txConfig);
    _isTX = true;
    Logger::log(log_level::DEBUG, "[LoRa] switched to TX");

    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::send(const char *message)
{
    if (!_initialized)
        return lora_comms_error_t::LORA_COMMS_NOT_INITIALIZED;
    if (message == nullptr)
        return lora_comms_error_t::LORA_COMMS_ERROR;

    if (_isTX == false)
        start_tx(); // switch to TX

    LoRa.beginPacket();
    LoRa.print(message);
    LoRa.endPacket(false); // true = async and non-blocking, verify race condition on start_rx;

    Logger::log(log_level::INFO, "Message sent");
    start_rx();
    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::send(const uint8_t *data, size_t len)
{
    if (!_initialized)
        return lora_comms_error_t::LORA_COMMS_NOT_INITIALIZED;
    if (data == nullptr || len == 0)
        return lora_comms_error_t::LORA_COMMS_ERROR;
    if (len > LORA_MAX_PACKET)
        return lora_comms_error_t::LORA_COMMS_ERROR;

    if (!_isTX)
        start_tx();

    LoRa.beginPacket();
    LoRa.write(data, len); // write raw bytes
    LoRa.endPacket(false);

    Logger::log(log_level::DEBUG, "[LoRa] sent %d bytes", len);

    start_rx();
    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::receive(char *message, size_t maxLen)
{
    // Current implementation has numerous losses.
    // Some messages get lost
    if (!_initialized)
        return lora_comms_error_t::LORA_COMMS_NOT_INITIALIZED;
    if (message == nullptr)
        return lora_comms_error_t::LORA_COMMS_ERROR;

    int packetSize = LoRa.parsePacket();
    if (packetSize)
    {
        int idx = 0;
        while (LoRa.available() && idx <= (int)(maxLen - 1))
        {
            message[idx++] = (char)LoRa.read();
        }
        message[idx] = '\0';

        _lastRssi = LoRa.packetRssi();
        _lastSNR = LoRa.packetSnr();
        _lastPacketSize = packetSize;
        // _packet_ready = false;

        Logger::log(log_level::DEBUG, "[LoRa] received %d bytes RSSI:%d SNR:%.2f", idx, _lastRssi, _lastSNR);
        return lora_comms_error_t::LORA_COMMS_OK;
    }
    return lora_comms_error_t::LORA_COMMS_ERROR;
}

lora_comms_error_t LoRaComms::receive(char *message, int *rssi, float *snr, size_t maxLen, size_t *bytes_read)
{
    if (!_initialized)
        return lora_comms_error_t::LORA_COMMS_NOT_INITIALIZED;
    if (message == nullptr || rssi == nullptr || snr == nullptr || bytes_read == nullptr)
        return lora_comms_error_t::LORA_COMMS_ERROR;

#if INTERRUPT_DRIVEN_RX
    if (!_packet_ready)
    {
        *bytes_read = 0;
        return lora_comms_error_t::LORA_COMMS_RECEIVE_FAIL; // No
    }

    _packet_ready = false; // reset the flag

    int idx = 0;
    while (LoRa.available() && idx < (int)maxLen)
    {
        message[idx++] = (char)LoRa.read();
    }
    *bytes_read = (size_t)idx;
    *rssi = LoRa.packetRssi();
    *snr = LoRa.packetSnr();
    _lastRssi = *rssi;
    _lastSNR = *snr;
    _lastPacketSize = _pending_packet_size;

    Logger::log(log_level::DEBUG, "[LoRa] received %d bytes RSSI:%d SNR:%.2f (ISR)",
                idx, *rssi, *snr);
    return lora_comms_error_t::LORA_COMMS_OK;
#else
    int packetSize = LoRa.parsePacket();
    if (packetSize)
    {
        int idx = 0;
        while (LoRa.available() && idx < (int)(maxLen))
        {
            message[idx++] = (char)LoRa.read();
        }

        *bytes_read = (size_t)idx;
        *rssi = LoRa.packetRssi();
        *snr = LoRa.packetSnr();
        _lastRssi = *rssi;
        _lastSNR = *snr;
        _lastPacketSize = packetSize;
        _packet_ready = false;

        Logger::log(log_level::DEBUG, "[LoRa] received %d bytes RSSI:%d SNR:%.2f",
                    idx, *rssi, *snr);
        return lora_comms_error_t::LORA_COMMS_OK;
    }
    *bytes_read = 0;
    return lora_comms_error_t::LORA_COMMS_RECEIVE_FAIL;
#endif
}
lora_comms_error_t LoRaComms::setTxMode(LoRaTxConfig config)
{
    // Validate the configs to ensure their values are within the acceptable
    LoRa.setTxPower(config.txPower);
    LoRa.setSpreadingFactor(config.spreadingFactor);
    LoRa.setSignalBandwidth(config.signalBandwidth);
    LoRa.setCodingRate4(config.codingRate);
    LoRa.setSyncWord(config.syncWord);
    if (config.invertIQ)
    {
        LoRa.enableInvertIQ();
    }
    else
    {
        LoRa.disableInvertIQ();
    }
    LoRa.setPreambleLength(config.preambleLength);
    LoRa.setOCP(config.overCurrentProtection);

    if (config.enableCRC)
    {
        LoRa.enableCrc();
    }
    else
    {
        LoRa.disableCrc();
    }

    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::setRxMode(LoRaRxConfig config)
{
    // Validate the configs to ensure their values are within the acceptable
    LoRa.setSpreadingFactor(config.spreadingFactor);
    LoRa.setSignalBandwidth(config.signalBandwidth);
    LoRa.setCodingRate4(config.codingRate);
    LoRa.setSyncWord(config.syncWord);
    if (config.invertIQ)
    {
        LoRa.enableInvertIQ();
    }
    else
    {
        LoRa.disableInvertIQ();
    }
    LoRa.setPreambleLength(config.preambleLength);
    LoRa.setGain(config.gain);
    // LoRa.setRSSIThreshold(config.rssiThreshold); // Not available
    if (config.enableCRC)
    {
        LoRa.enableCrc();
    }
    else
    {
        LoRa.disableCrc();
    }

    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::getLastRssi(int *rssi)
{
    if (rssi == nullptr)
    {
        return lora_comms_error_t::LORA_COMMS_ERROR;
    }
    *rssi = _lastRssi;
    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::getLastSnr(float *snr)
{
    if (snr == nullptr)
    {
        return lora_comms_error_t::LORA_COMMS_ERROR;
    }
    *snr = _lastSNR;
    return lora_comms_error_t::LORA_COMMS_OK;
}

lora_comms_error_t LoRaComms::getCurrentFrequency(long *freq)
{
    *freq = _frequency;
    return lora_comms_error_t::LORA_COMMS_OK;
}
LoRaComms *LoRaComms::getDefaultInstance()
{
    static LoRaComms loraComms(
        LORA_CS_PIN, LORA_RESET_PIN, LORA_IRQ_PIN,
        LORA_SCK_PIN, LORA_MISO_PIN, LORA_MOSI_PIN); // Instantiates the class with the settings set
    return &loraComms;
}
volatile bool LoRaComms::_packet_ready = false; // @TODO ensure atomicity for future.

#if INTERRUPT_DRIVEN_RX
void IRAM_ATTR LoRaComms::on_lora_receive(int packetSize)
{
    if (packetSize == 0)
        return;
    _pending_packet_size = packetSize; // Store the packet size for later retrieval
    _packet_ready = true;              // Sets the flag to indicate a packet is ready
}
#endif

uint32_t LoRaComms::get_node_id()
{
    uint64_t chip_id = ESP.getEfuseMac();
    return (uint32_t)(chip_id >> 16) ^ (uint32_t)(chip_id & 0xFFFFFFFF);
}

bool LoRaComms::is_healthy() const
{
    return _initialized;
}

bool LoRaComms::is_packet_ready() const {
#if INTERRUPT_DRIVEN_RX
    return _packet_ready;
#else
    return false;  // polling mode never uses this — receive() polls directly
#endif
}
volatile int  LoRaComms::_pending_packet_size = 0; 