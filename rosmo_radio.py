"""Shared MicroPython/desktop codec for 30-byte CRTP App Channel packets."""
import binascii
import struct

COMMANDS = ("hello", "arm", "heartbeat", "goto", "pose", "vel", "rpm", "stop", "disarm", "estop", "reset",
            "clear_feedback")
MODES = ("monitor", "disarmed", "armed", "goto", "arrived", "aligning", "settling", "pose_failed",
         "stalled", "vel", "rpm", "estop", "stopped", "heartbeat_timeout", "pose_timeout",
         "goto_timeout", "command_timeout", "invalid_pose", "offline", "radio", "radio_timeout",
         "unsupported", "fault")
DRIVES = ("monitor", "encoder", "pi", "pid", "pose_pi", "pwm")
STATUS = "<III6s5sBBBBBIhhhhh4i4b4b"


def commands(token, seq, boot, stamp, cmd, params):
    via = params.get("via", ())
    if len(via) > 60:
        raise ValueError("Radio route exceeds 60 points")
    for i in range(0, len(via), 4):
        part = struct.pack("<2sBBII", b"RS", 128 + i, len(via), token, seq)
        for x, y in via[i:i+4]:
            part += struct.pack("<hh", x, y)
        yield part + bytes(30 - len(part))
    flags = len(via) | (64 if params.get("keep_armed") else 0)
    raw = struct.pack("<2sBBIIII", b"RS", COMMANDS.index(cmd), flags, token, seq, boot, stamp)
    if cmd in ("goto", "pose"):
        raw += struct.pack("<hhBh", round(params["x"]*1000), round(params["y"]*1000),
                           round(params["speed"]*1000), round(params.get("heading", 0)*100))
        raw += struct.pack("<I", params["timeout_ms"])[:3]
    elif cmd == "vel":
        raw += struct.pack("<ff", params["linear"], params["angular"])
    elif cmd == "rpm":
        raw += struct.pack("<ff", params["left"], params["right"])
    yield raw + bytes(30 - len(raw))


def unpack_command(raw, route):
    code, flags, token, seq, boot, stamp = struct.unpack("<BBIIII", raw[2:20])
    if code >= len(COMMANDS) or flags > 124:
        raise ValueError("Invalid Radio command")
    cmd = COMMANDS[code]
    fields = dict(cmd=cmd, seq=seq, keep_armed=bool(flags & 64))
    if cmd in ("goto", "pose"):
        x, y, speed, heading = struct.unpack("<hhBh", raw[20:27])
        fields.update(x=x/1000, y=y/1000, speed=speed/1000,
                      timeout_ms=struct.unpack("<I", raw[27:] + b"\0")[0])
        if cmd == "pose":
            if len(route) != flags & 63:
                raise ValueError("Incomplete Radio route")
            fields.update(heading=heading/100, via=route)
    elif cmd in ("vel", "rpm"):
        a, b = struct.unpack("<ff", raw[20:28])
        if cmd == "vel":
            fields.update(linear=a, angular=b)
        else:
            fields.update(left=a, right=b)
    return token, boot, stamp, fields


def status_packets(token, seq, s, address):
    flags = sum(1 << i for i, k in enumerate(("armed", "valid", "enabled", "estop", "fault", "error"))
                if s.get(k))
    if s.get("reset_ready"):
        flags |= 64
    def scaled(v, scale):
        return max(-32768, min(32767, round(v * scale)))
    # Wheel speed and setpoint use signed 2 RPM units on the radio link.
    wheels = [max(-128, min(127, round(v/2))) for v in s["rpm"] + s["setpoint"]]
    counts = [((v + 2147483648) % 4294967296) - 2147483648 for v in s["counts"]]
    data = struct.pack(STATUS, token, int(s["boot_id"][:8], 16), s["ms"],
                       binascii.unhexlify(s["mac"].replace(":", "")), binascii.unhexlify(address),
                       flags, MODES.index(s["state"]), DRIVES.index(s["drive_mode"]), s["battery"],
                       s["route_index"], s["frame"] & 0xffffffff,
                       scaled(s["x"], 1000), scaled(s["y"], 1000), scaled(s["heading"], 100),
                       scaled(s["speed"], 1000), scaled(s["angular"], 1000), *(counts + wheels))
    data += struct.pack("<I", binascii.crc32(data))[:3]
    for n in range(3):
        packet = struct.pack("<2sBI", b"RT", n, seq) + data[n*23:n*23+23]
        yield packet + struct.pack("<I", binascii.crc32(packet))


def unpack_status(data, token, address):
    if len(data) != 69 or struct.pack("<I", binascii.crc32(data[:66]))[:3] != data[66:]:
        raise ValueError("Invalid Radio status fragments")
    values = struct.unpack(STATUS, data[:66])
    session, boot, stamp, mac, bolt, flags, mode, drive, battery, index, frame = values[:11]
    if session != token or bolt != binascii.unhexlify(address) or index > 60:
        raise ValueError("Radio identity mismatch")
    result = dict(mac=":".join("%02X" % b for b in mac), boot_id="%08x" % boot, ms=stamp,
                  state=MODES[mode], drive_mode=DRIVES[drive], battery=battery, route_index=index,
                  frame=frame, x=values[11]/1000, y=values[12]/1000, heading=values[13]/100,
                  speed=values[14]/1000, angular=values[15]/1000, counts=list(values[16:20]),
                  rpm=[2*v for v in values[20:24]], setpoint=[2*v for v in values[24:28]],
                  armed=bool(flags & 1), valid=bool(flags & 2), enabled=bool(flags & 4),
                  estop=bool(flags & 8), fault="Radio 驱动故障" if flags & 16 else "",
                  pose_v1=DRIVES[drive] in ("pi", "pid"), task_timer=True)
    if flags & 64 and flags & 16:
        result.update(reset_ready=True, fault="feedback:Radio")
    if flags & 32:
        result["error"] = "Radio 指令被拒绝"
    return result
