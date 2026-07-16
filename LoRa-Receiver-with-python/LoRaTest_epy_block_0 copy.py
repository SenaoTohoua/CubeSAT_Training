"""
Embedded Python Blocks:
Each time this file is saved, GRC will instantiate the first class it finds
to get ports and parameters of your block.
"""

import struct
import threading
import requests
from gnuradio import gr
import pmt


# Protocol constants matching lora_protocol.h
MAGIC = bytes([0xAA, 0xBB])
PROTOCOL_VERSION = 0x01
PACKET_TELEMETRY = 0x01
PACKET_COMMAND = 0x02
PACKET_HEARTBEAT = 0x03
PACKET_DISCOVERY = 0x04
PACKET_ACK = 0x05
PACKET_CUBESAT = 0x11
PACKET_RELAY = 0x10

# Command targets
CMD_TARGET_RELAY = 0x01
CMD_TARGET_SYSTEM = 0x02

# Command flags
CMD_FLAG_SET_DURATION = (1 << 0)  # BIT 0
CMD_FLAG_SET_INTERVAL = (1 << 1)  # BIT 1
CMD_FLAG_SET_MODE = (1 << 2)      # BIT 2

# Sensor Status Bitmask
SENSOR_STATUS_BME280_OK = (1 << 0)
SENSOR_STATUS_DHT_OK = (1 << 1)
SENSOR_STATUS_GPS_OK = (1 << 2)

HEADER_FMT = '<2sBBHHBBBB'          # 12 bytes
TELEMETRY_FMT = '<hHIhHiiiBBBB'     # 28 bytes
COMMAND_FMT = '<BBIIB'              # 11 bytes
CUBESAT_FMT = '<hhhHBiiiBBihHhhHHHB'  # 42 bytes (original cubesat payload format)
CUBESAT_ALT_FMT = '<hhhHBiiiBBihHhhHHHBH'  # 44 bytes (new cubesat payload format with 16-bit mode/reserved field)
CRC_SIZE = 2

HEADER_SIZE = struct.calcsize(HEADER_FMT)
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FMT)
COMMAND_SIZE = struct.calcsize(COMMAND_FMT)
CUBESAT_SIZE = struct.calcsize(CUBESAT_FMT)
CUBESAT_ALT_SIZE = struct.calcsize(CUBESAT_ALT_FMT)
MIN_PACKET_SIZE = HEADER_SIZE + CRC_SIZE


def crc16_ccitt(data: bytes) -> int:
    """CRC16-CCITT, poly 0x1021, init 0xFFFF, no reflection."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


# ============================================================================
# PACKET ENCODING FUNCTIONS
# ============================================================================

def encode_header(pkt_type: int, src_id: int, dst_id: int, seq_num: int, 
                  payload_len: int, chunk_idx: int = 0, total_chunks: int = 1) -> bytes:
    """Construct a LoRa packet header (12 bytes)."""
    return struct.pack(HEADER_FMT, 
                      MAGIC,
                      PROTOCOL_VERSION,
                      pkt_type,
                      src_id,
                      dst_id,
                      seq_num,
                      chunk_idx,
                      total_chunks,
                      payload_len)


def encode_telemetry(bme_temp: float, bme_humidity: float, bme_pressure: float,
                     dht_temp: float, dht_humidity: float,
                     gps_lat: float, gps_lon: float, gps_alt: float,
                     gps_satellites: int, gps_fix: int,
                     relay_active: int, sensor_status: int) -> bytes:
    """Encode telemetry payload (28 bytes)."""
    return struct.pack(TELEMETRY_FMT,
                      int(bme_temp * 100),
                      int(bme_humidity * 100),
                      int(bme_pressure * 100),
                      int(dht_temp * 100),
                      int(dht_humidity * 100),
                      int(gps_lat * 100000),
                      int(gps_lon * 100000),
                      int(gps_alt * 100),
                      gps_satellites,
                      gps_fix,
                      relay_active,
                      sensor_status)


def encode_command(target: int, cmd: int, param1: int = 0, param2: int = 0, flags: int = 0) -> bytes:
    """Encode command payload (11 bytes)."""
    return struct.pack(COMMAND_FMT,
                      target,
                      cmd,
                      param1,
                      param2,
                      flags)


def encode_packet(pkt_type: int, src_id: int, dst_id: int, seq_num: int,
                  payload: bytes, chunk_idx: int = 0, total_chunks: int = 1) -> bytes:
    """Build complete LoRa packet with header, payload, and CRC16-CCITT."""
    if len(payload) > 238:
        raise ValueError(f"payload too large: {len(payload)} > 238 bytes")
    
    header = encode_header(pkt_type, src_id, dst_id, seq_num, len(payload), chunk_idx, total_chunks)
    packet_data = header + payload
    crc = crc16_ccitt(packet_data)
    return packet_data + struct.pack('<H', crc)


def encode_telemetry_packet(src_id: int, dst_id: int, seq_num: int,
                            bme_temp: float, bme_humidity: float, bme_pressure: float,
                            dht_temp: float, dht_humidity: float,
                            gps_lat: float, gps_lon: float, gps_alt: float,
                            gps_satellites: int, gps_fix: int,
                            relay_active: int, sensor_status: int) -> bytes:
    """Build complete telemetry packet with CRC."""
    payload = encode_telemetry(bme_temp, bme_humidity, bme_pressure,
                              dht_temp, dht_humidity,
                              gps_lat, gps_lon, gps_alt,
                              gps_satellites, gps_fix,
                              relay_active, sensor_status)
    return encode_packet(PACKET_TELEMETRY, src_id, dst_id, seq_num, payload)


def encode_command_packet(src_id: int, dst_id: int, seq_num: int,
                          target: int, cmd: int, param1: int = 0, param2: int = 0,
                          flags: int = 0) -> bytes:
    """Build complete command packet with CRC."""
    payload = encode_command(target, cmd, param1, param2, flags)
    return encode_packet(PACKET_COMMAND, src_id, dst_id, seq_num, payload)


def decode_packet(data: bytes):
    if len(data) < MIN_PACKET_SIZE:
        raise ValueError(f"packet too short: {len(data)} bytes")

    magic, version, pkt_type, src_id, dst_id, seq_num, chunk_idx, total_chunks, payload_len = struct.unpack(HEADER_FMT, data[:HEADER_SIZE])
    if magic != MAGIC:
        raise ValueError(f"bad magic: {magic.hex()}")
    if version != PROTOCOL_VERSION:
        raise ValueError(f"unsupported version: {version}")

    expected_len = HEADER_SIZE + payload_len + CRC_SIZE
    if len(data) < expected_len:
        raise ValueError(f"packet shorter than declared: have {len(data)}, need {expected_len}")

    crc_offset = HEADER_SIZE + payload_len
    received_crc = struct.unpack('<H', data[crc_offset:crc_offset + 2])[0]
    computed_crc = crc16_ccitt(data[:crc_offset])
    if computed_crc != received_crc:
        raise ValueError(f"CRC mismatch: computed=0x{computed_crc:04X} received=0x{received_crc:04X}")

    payload_bytes = data[HEADER_SIZE:crc_offset]

    if pkt_type == PACKET_TELEMETRY:
        if payload_len != TELEMETRY_SIZE:
            raise ValueError(f"telemetry length mismatch: got {payload_len}, expected {TELEMETRY_SIZE}")
        values = struct.unpack(TELEMETRY_FMT, payload_bytes)
        return {
            'type': 'telemetry',
            'src_id': src_id,
            'dst_id': dst_id,
            'seq_num': seq_num,
            'payload': {
                'bme_temp': values[0] / 100.0,
                'bme_humidity': values[1] / 100.0,
                'bme_pressure': values[2] / 100.0,
                'dht_temp': values[3] / 100.0,
                'dht_humidity': values[4] / 100.0,
                'gps_lat': values[5] / 100000.0,
                'gps_lon': values[6] / 100000.0,
                'gps_alt': values[7] / 100.0,
                'gps_satellites': values[8],
                'gps_fix': bool(values[9]),
                'relay_active': bool(values[10]),
                'sensor_status': values[11],
            },
        }

    if pkt_type == PACKET_CUBESAT:
        if payload_len == CUBESAT_SIZE:
            values = struct.unpack(CUBESAT_FMT, payload_bytes)
            payload = {
                'attitude_roll': values[0] / 100.0,
                'attitude_pitch': values[1] / 100.0,
                'attitude_yaw': values[2] / 100.0,
                'angular_rate': values[3] / 100.0,
                'adcs_mode': values[4],
                'gps_lat': values[5] / 100000.0,
                'gps_lon': values[6] / 100000.0,
                'gps_alt': values[7] / 100.0,
                'gps_sats': values[8],
                'gps_fix': values[9],
                'bme_altitude': values[10] / 100.0,
                'dht_temp': values[11] / 100.0,
                'dht_humidity': values[12] / 100.0,
                'current_solar': values[13],
                'current_load': values[14],
                'voltage': values[15],
                'uv_guva': values[16],
                'light': values[17],
                'sensor_status': values[18],
            }
        elif payload_len == CUBESAT_ALT_SIZE:
            values = struct.unpack(CUBESAT_ALT_FMT, payload_bytes)
            payload = {
                'attitude_roll': values[0] / 100.0,
                'attitude_pitch': values[1] / 100.0,
                'attitude_yaw': values[2] / 100.0,
                'angular_rate': values[3] / 100.0,
                'adcs_mode': values[4],
                'gps_lat': values[5] / 100000.0,
                'gps_lon': values[6] / 100000.0,
                'gps_alt': values[7] / 100.0,
                'gps_sats': values[8],
                'gps_fix': values[9],
                'bme_altitude': values[10] / 100.0,
                'dht_temp': values[11] / 100.0,
                'dht_humidity': values[12] / 100.0,
                'current_solar': values[13],
                'current_load': values[14],
                'voltage': values[15],
                'uv_guva': values[16],
                'light': values[17],
                'sensor_status': values[18],
                'mode': values[19],
            }
        else:
            raise ValueError(f"cubesat length mismatch: got {payload_len}, expected {CUBESAT_SIZE} or {CUBESAT_ALT_SIZE}")
        return {
            'type': 'cubesat',
            'src_id': src_id,
            'dst_id': dst_id,
            'seq_num': seq_num,
            'payload': payload,
        }

    if pkt_type == PACKET_RELAY:
        return {
            'type': 'relay',
            'src_id': src_id,
            'dst_id': dst_id,
            'seq_num': seq_num,
            'payload': payload_bytes,
        }

    if pkt_type == PACKET_COMMAND:
        if payload_len != COMMAND_SIZE:
            raise ValueError(f"command length mismatch: got {payload_len}, expected {COMMAND_SIZE}")
        values = struct.unpack(COMMAND_FMT, payload_bytes)
        return {
            'type': 'command',
            'src_id': src_id,
            'dst_id': dst_id,
            'seq_num': seq_num,
            'payload': {
                'target': values[0],
                'cmd': values[1],
                'param1': values[2],
                'param2': values[3],
                'flags': values[4],
            },
        }

    raise ValueError(f"unhandled packet type: 0x{pkt_type:02X}")


class blk(gr.basic_block):
    """LoRa telemetry decoder - decodes lora_packet_t and POSTs JSON"""

    def __init__(self, dashboard_url='http://localhost:3000/telemetry'):
        gr.basic_block.__init__(
            self,
            name='LoRa Telemetry Decoder',
            in_sig=None,
            out_sig=None
        )
        self.dashboard_url = dashboard_url

        self.message_port_register_in(pmt.intern("pdu_in"))
        self.set_msg_handler(pmt.intern("pdu_in"), self.handle_pdu)

    def handle_pdu(self, pdu):
        print("!!!!! v3 FINAL HANDLER !!!!!")

        # extract raw bytes — symbol_to_string raises UnicodeDecodeError
        # for binary data ≥0x80, but e.object contains the raw bytes
        try:
            s = pmt.symbol_to_string(pdu)
            data = s.encode('latin-1')
        except UnicodeDecodeError as e:
            data = e.object
        except Exception as e:
            print(f"[lora_decoder] PDU read error: {e}")
            return

        if len(data) < MIN_PACKET_SIZE:
            print(f"[lora_decoder] packet too short: {len(data)} bytes")
            return

        try:
            decoded = decode_packet(data)
        except ValueError as exc:
            print(f"[lora_decoder] {exc}")
            return

        packet_type = decoded['type']
        if packet_type == 'telemetry':
            self._handle_telemetry(decoded)
        elif packet_type == 'cubesat':
            self._handle_cubesat(decoded)
        elif packet_type == 'relay':
            print(f"[lora_decoder] relay packet src=0x{decoded['src_id']:04X} dst=0x{decoded['dst_id']:04X} len={len(decoded['payload'])}")
        else:
            print(f"[lora_decoder] unhandled packet type: {packet_type}")

    def _handle_telemetry(self, decoded):
        telemetry = {
            'src_id': decoded['src_id'],
            'dst_id': decoded['dst_id'],
            'seq_num': decoded['seq_num'],
            **decoded['payload'],
        }

        print(f"[lora_decoder] telemetry seq:{decoded['seq_num']} src:0x{decoded['src_id']:04X} "
              f"bme_temp:{telemetry['bme_temp']:.2f} "
              f"bme_pressure:{telemetry['bme_pressure']:.2f} "
              f"dht_temp:{telemetry['dht_temp']:.2f}")

        threading.Thread(
            target=self._post_telemetry,
            args=(telemetry,),
            daemon=True
        ).start()

    def _handle_cubesat(self, decoded):
        cubesat = {
            'src_id': decoded['src_id'],
            'dst_id': decoded['dst_id'],
            'seq_num': decoded['seq_num'],
            **decoded['payload'],
        }

        print(f"[lora_decoder] cubesat seq:{decoded['seq_num']} src:0x{decoded['src_id']:04X} "
              f"roll:{cubesat['attitude_roll']:.2f} pitch:{cubesat['attitude_pitch']:.2f} "
              f"yaw:{cubesat['attitude_yaw']:.2f}")

        threading.Thread(
            target=self._post_telemetry,
            args=(cubesat,),
            daemon=True
        ).start()

    def _post_telemetry(self, telemetry):
        try:
            resp = requests.post('http://192.168.109.4:8080/api-gs/v1/receive-data', json=telemetry, timeout=2)
            if resp.status_code != 200:
                print(f"[lora_decoder] dashboard returned {resp.status_code}")
            if resp.status_code == 200:
                print(f"[lora_decoder] dashboard response: {resp}")
        except requests.exceptions.RequestException as e:
            print(f"[lora_decoder] POST failed: {e}")