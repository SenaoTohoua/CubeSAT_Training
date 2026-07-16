import importlib.util
import struct
import sys
from pathlib import Path

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root))

spec = importlib.util.spec_from_file_location("lora_decoder", root / "LoRaTest_epy_block_0.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def build_packet(pkt_type, payload_bytes):
    header = struct.pack('<2sBBHHBBBB', b'\xAA\xBB', 0x01, pkt_type, 0x0001, 0x00FF, 7, 0, 1, len(payload_bytes))
    crc = module.crc16_ccitt(header + payload_bytes)
    return header + payload_bytes + struct.pack('<H', crc)


def test_edge_telemetry_decode():
    payload = struct.pack('<hHIhHiiiBBBB', 2654, 5398, 81678, 2600, 5500, 0, 0, 0, 0, 0, 0, 0x03)
    packet = build_packet(module.PACKET_TELEMETRY, payload)
    decoded = module.decode_packet(packet)
    assert decoded['type'] == 'telemetry'
    assert decoded['src_id'] == 0x0001
    assert decoded['payload']['bme_temp'] == 26.54


def test_cubesat_decode():
    payload = struct.pack('<h h h H B i i i B B i h H h h H H H B',
                          100, -50, 200, 30, 1, 123456, 654321, 987654, 2, 1, 1500, -1200, 2200, 3, 4, 5, 6, 7, 0)
    packet = build_packet(0x11, payload)
    decoded = module.decode_packet(packet)
    assert decoded['type'] == 'cubesat'
    assert decoded['payload']['attitude_roll'] == 1.0


def test_cubesat_alt_decode():
    payload = struct.pack('<h h h H B i i i B B i h H h h H H H B H',
                          100, -50, 200, 30, 1, 123456, 654321, 987654, 2, 1, 1500, -1200, 2200, 3, 4, 5, 6, 7, 0, 2)
    packet = build_packet(0x11, payload)
    decoded = module.decode_packet(packet)
    assert decoded['type'] == 'cubesat'
    assert decoded['payload']['attitude_roll'] == 1.0
    assert decoded['payload']['mode'] == 2


def test_command_encode_decode():
    """Test round-trip encoding and decoding of command packet."""
    packet = module.encode_command_packet(
        src_id=0x0001, dst_id=0x1234, seq_num=5,
        target=module.CMD_TARGET_RELAY, cmd=1,
        param1=5000, param2=10000,
        flags=module.CMD_FLAG_SET_DURATION | module.CMD_FLAG_SET_INTERVAL
    )
    
    decoded = module.decode_packet(packet)
    assert decoded['type'] == 'command'
    assert decoded['src_id'] == 0x0001
    assert decoded['dst_id'] == 0x1234
    payload = decoded['payload']
    assert payload['target'] == module.CMD_TARGET_RELAY
    assert payload['cmd'] == 1
    assert payload['param1'] == 5000
    assert payload['param2'] == 10000
    assert payload['flags'] == (module.CMD_FLAG_SET_DURATION | module.CMD_FLAG_SET_INTERVAL)


if __name__ == '__main__':
    test_edge_telemetry_decode()
    test_cubesat_decode()
    test_cubesat_alt_decode()
    test_command_encode_decode()
    print('all tests passed')
