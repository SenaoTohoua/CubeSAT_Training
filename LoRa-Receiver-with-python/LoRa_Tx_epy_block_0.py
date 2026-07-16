"""
Embedded Python Block for Ground Station command transmission.

Reads a JSON command, converts it to the binary protocol expected by the OBC,
then publishes the packet to the GNU Radio LoRa Tx block.
"""

import json
import struct
import threading

from gnuradio import gr
import pmt


# ============================================================
# Protocol constants matching lora_protocol.h
# ============================================================

MAGIC = bytes([0xAA, 0xBB])
PROTOCOL_VERSION = 0x01

PACKET_COMMAND = 0x02

LORA_GATEWAY_ID = 0x0001
LORA_BROADCAST_ID = 0x00FF

CMD_TARGET_RELAY = 0x01
CMD_TARGET_SYSTEM = 0x02

CMD_FLAG_SET_DURATION = 1 << 0
CMD_FLAG_SET_INTERVAL = 1 << 1
CMD_FLAG_SET_MODE = 1 << 2

# Values must match actuator_cmd_t in the OBC firmware.
ACTUATOR_ACTIVATE = 0x01
ACTUATOR_DEACTIVATE = 0x02


# ============================================================
# Binary formats
# ============================================================

# 12-byte header:
# magic, version, type, src_id, dst_id,
# seq_num, chunk_idx, total_chunks, payload_len
HEADER_FMT = "<2sBBHHBBBB"

# 11-byte command payload:
# target, cmd, param1, param2, flags
COMMAND_FMT = "<BBIIB"

HEADER_SIZE = struct.calcsize(HEADER_FMT)
COMMAND_SIZE = struct.calcsize(COMMAND_FMT)
CRC_SIZE = 2


def crc16_ccitt(data: bytes) -> int:
    """
    CRC16-CCITT matching the OBC software implementation.

    Polynomial: 0x1021
    Initial value: 0xFFFF
    """

    crc = 0xFFFF

    for byte in data:
        crc ^= byte << 8

        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF

    return crc


def build_command_packet(
    target: int,
    cmd: int,
    param1: int,
    param2: int,
    flags: int,
    sequence_number: int,
    destination_id: int = LORA_BROADCAST_ID,
) -> bytes:
    """
    Construct:

        12-byte header
        11-byte command payload
        2-byte CRC

    Total: 25 bytes.
    """

    payload = struct.pack(
        COMMAND_FMT,
        target,
        cmd,
        param1,
        param2,
        flags,
    )

    header = struct.pack(
        HEADER_FMT,
        MAGIC,
        PROTOCOL_VERSION,
        PACKET_COMMAND,
        LORA_GATEWAY_ID,
        destination_id,
        sequence_number,
        0,                  # chunk_idx
        1,                  # total_chunks
        len(payload),
    )

    data_without_crc = header + payload
    crc = crc16_ccitt(data_without_crc)

    return data_without_crc + struct.pack("<H", crc)


def json_to_packet(command_json: dict, sequence_number: int) -> bytes:
    """
    Convert the dashboard JSON into the protocol fields expected by the OBC.
    """

    if command_json.get("type") != "command":
        raise ValueError("'type' must be 'command'")

    target_name = command_json.get("target")
    action = command_json.get("action")
    parameters = command_json.get("parameters", {})

    param1 = 0
    param2 = 0
    flags = 0

    if target_name == "relay":
        target = CMD_TARGET_RELAY

        if action == "activate":
            cmd = ACTUATOR_ACTIVATE

            duration_ms = int(parameters.get("duration_ms", 0))

            if duration_ms < 0:
                raise ValueError("duration_ms cannot be negative")

            if duration_ms > 0:
                param1 = duration_ms
                flags |= CMD_FLAG_SET_DURATION

        elif action == "deactivate":
            cmd = ACTUATOR_DEACTIVATE

        else:
            raise ValueError(
                f"Unsupported relay action: {action}"
            )

    elif target_name == "system":
        target = CMD_TARGET_SYSTEM

        # Add the exact system commands here once their numeric
        # values are confirmed in the OBC firmware.


    else:
        raise ValueError(
            f"Unsupported target: {target_name}"
        )

    # Destination selection:
    # - If the JSON supplies an explicit numeric `destination_id`, use it.
    # - Otherwise force the ground-station unicast ID (0x00FF) so the GS can decode.
    dest = command_json.get("destination_id")
    if dest is not None:
        try:
            destination_id = int(dest)
        except Exception:
            # invalid value in JSON; fall back to GS ID
            destination_id = LORA_BROADCAST_ID
    else:
        # default: ground station unicast
        destination_id = LORA_BROADCAST_ID

    return build_command_packet(
        target=target,
        cmd=cmd,
        param1=param1,
        param2=param2,
        flags=flags,
        sequence_number=sequence_number,
        destination_id=destination_id,
    )


class blk(gr.basic_block):
    """
    JSON Command Source.

    Reads cmd.json and publishes a binary command packet
    to the LoRa Tx block.
    """

    def __init__(
        self,
        json_file="/home/p_sev/Bureau/LoRa-Receiver-with-python/cmd.json",
        send_delay=2.0,
    ):
        gr.basic_block.__init__(
            self,
            name="JSON Command Source",
            in_sig=None,
            out_sig=None,
        )

        self.json_file = json_file
        self.send_delay = float(send_delay)
        self.sequence_number = 0
        self.send_attempts = 0
        self.send_repeats = 3
        self.timer = None

        # Message output connected to the LoRa Tx input.
        self.message_port_register_out(
            pmt.intern("out")
        )

    def start(self):
        """
        Schedule one command after the flowgraph has started.
        """

        self.send_attempts = 0

        self.timer = threading.Timer(
            self.send_delay,
            self.send_command,
        )

        self.timer.daemon = True
        self.timer.start()

        return super().start()

    def stop(self):
        if self.timer is not None:
            self.timer.cancel()

        return super().stop()

    def send_command(self):
        try:
            with open(
                self.json_file,
                "r",
                encoding="utf-8",
            ) as file:
                command_json = json.load(file)

            packet = json_to_packet(
                command_json,
                self.sequence_number,
            )

            current_sequence = self.sequence_number
            self.sequence_number = (
                self.sequence_number + 1
            ) % 256

            print(
                f"[command_tx] sequence: {current_sequence}"
            )
            print(
                f"[command_tx] packet length: {len(packet)} bytes"
            )
            print(
                "[command_tx] packet: "
                + " ".join(f"{byte:02X}" for byte in packet)
            )

            # Your gr-lora_sdr RX block appears to emit a PMT symbol.
            # The corresponding TX block commonly accepts the same form.
            message = pmt.intern(
                packet.decode("latin-1")
            )

            self.message_port_pub(
                pmt.intern("out"),
                message,
            )

            print(
                "[command_tx] packet published to LoRa Tx"
            )

            self.send_attempts += 1

            if self.send_attempts < self.send_repeats:
                self.timer = threading.Timer(
                    self.send_delay,
                    self.send_command,
                )
                self.timer.daemon = True
                self.timer.start()

        except FileNotFoundError:
            print(
                f"[command_tx] JSON file not found: {self.json_file}"
            )

        except json.JSONDecodeError as error:
            print(
                f"[command_tx] invalid JSON: {error}"
            )

        except Exception as error:
            print(
                f"[command_tx] error: {error}"
            )
