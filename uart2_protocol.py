"""UART2 v2 stream decoder shared by ESP32-S3 MicroPython and the PC."""

import binascii
import math
import struct

SYNC = b"\xaa\x55"
VERSION = 2
TELEMETRY = 1
GOTO = 2
RADIO_INFO = 3
RADIO_COMMAND = 4
GOTO_ACK = 0x82
GOTO_FORMAT = "<IfffffB"
MAX_PAYLOAD = 256

COLUMNS = (
    "sequence", "time_ms", "x_m", "y_m", "z_m", "roll_deg", "pitch_deg", "yaw_deg",
    "vx_mps", "vy_mps", "vz_mps", "ax_g", "ay_g", "az_g",
    "gyro_x_dps", "gyro_y_dps", "gyro_z_dps", "qx", "qy", "qz", "qw",
    "vbat_V", "supervisor", "battery_pct", "rssi_raw", "power_state", "radio_active",
)
TARGET_FIELDS = ("command_id", "x_m", "y_m", "z_m", "yaw_rad", "duration_s", "relative")


def unpack_target(payload):
    values = struct.unpack(GOTO_FORMAT, payload)
    if values[-1] > 1 or values[-2] <= 0 or not all(math.isfinite(v) for v in values[1:6]):
        raise ValueError("Invalid GOTO parameters")
    return dict(zip(TARGET_FIELDS, values))


class Decoder:
    def __init__(self, swarm=False):
        self.swarm = swarm
        self.buffer = b""
        self.errors = 0

    def feed(self, data):
        self.buffer += data
        while True:
            pos = self.buffer.find(SYNC)
            if pos < 0:
                self.buffer = self.buffer[-1:] if self.buffer.endswith(b"\xaa") else b""
                return
            self.buffer = self.buffer[pos:]
            if len(self.buffer) < 12:
                return
            version, kind, size, seq, ms = struct.unpack("<BBHHI", self.buffer[2:12])
            if (version != VERSION or size > MAX_PAYLOAD or
                    (kind == TELEMETRY and size != 86) or (kind == GOTO and size != 25)):
                self.errors += 1
                self.buffer = self.buffer[1:]
                continue
            end = 12 + size
            if len(self.buffer) < end + 4:
                return
            crc = struct.unpack("<I", self.buffer[end:end + 4])[0]
            if binascii.crc32(self.buffer[:end]) != crc:
                self.errors += 1
                self.buffer = self.buffer[1:]
                continue
            payload = self.buffer[12:end]
            self.buffer = self.buffer[end + 4:]
            if kind == TELEMETRY:
                values = struct.unpack("<20fHBBbB", payload)
                yield kind, dict(zip(COLUMNS, (seq, ms) + values))
            elif kind == GOTO:
                try:
                    target = unpack_target(payload)
                except ValueError:
                    self.errors += 1
                    continue
                target["sequence"] = seq
                target["time_ms"] = ms
                yield kind, target
            elif self.swarm and kind == RADIO_INFO and size == 7:
                if payload[5] <= 125 and payload[6] <= 2:
                    yield kind, ("%d/%s/%s" % (payload[5], ("250K", "1M", "2M")[payload[6]],
                                               binascii.hexlify(payload[:5]).decode().upper()))
            elif self.swarm and kind == RADIO_COMMAND and size == 30 and payload[:2] in (b"RS", b"RD"):
                yield kind, payload
