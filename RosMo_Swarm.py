"""Optional ESP32 fleet endpoint. Run instead of RosMo_WebServer, never alongside it."""
import json
import errno
import math
import os
import struct
import time

import rosmo_radio
from uart2_protocol import Decoder, GOTO, RADIO_INFO, RADIO_COMMAND


POSE_MS = 250
LEASE_MS = 300
RADIO_MS = 3000
STALL_MS = 10000
GOTO_TIMEOUT_MS = 600000
MAX_PACKET = 1200
PUBLISH_MS = 33
TX_BUSY = (errno.EAGAIN, getattr(errno, "ENOMEM", 12), getattr(errno, "ENOBUFS", 105))
STOPS = ("stop", "disarm", "estop")
RADIO_PEER = ("radio", 0)
COMMANDS = STOPS + ("hello", "arm", "heartbeat", "reset", "goto", "radio", "vel", "rpm",
                    "pose", "radio_pose", "clear_feedback")
diff = getattr(time, "ticks_diff", lambda a, b: a - b)


def within(value, limit):
    return type(value) in (int, float) and -limit <= value <= limit


def valid_session(value):
    return (type(value) is str and len(value) == 32 and
            all(c in "0123456789abcdefABCDEF" for c in value))


def validate(packet, car_id):
    """Return an error code, or None. No state changes, including lease renewal."""
    if type(packet) is not dict:
        return "packet"
    if type(packet.get("v")) is not int or packet["v"] != 1:
        return "version"
    if type(packet.get("id")) is not int or packet["id"] != car_id:
        return "id"
    if not valid_session(packet.get("session")):
        return "session"
    if type(packet.get("seq")) is not int or not 1 <= packet["seq"] <= 2147483647:
        return "seq"
    cmd = packet.get("cmd")
    if cmd not in COMMANDS:
        return "cmd"
    if cmd in ("goto", "radio", "pose", "radio_pose"):
        budget = packet.get("timeout_ms", GOTO_TIMEOUT_MS)
        if type(budget) is not int or not 1 <= budget <= 3600000:
            return "timeout"
        if not within(packet.get("x"), 10) or not within(packet.get("y"), 10):
            return "target"
        if not within(packet.get("speed"), 0.5) or packet["speed"] <= 0:
            return "speed"
        if cmd in ("pose", "radio_pose"):
            path = packet.get("via")
            if (not within(packet.get("heading"), 180) or type(path) is not list
                    or len(path) > 60 or packet["speed"] > .25
                    or any(type(p) is not list or len(p) != 2
                           or any(type(v) is not int or abs(v) > 10000 for v in p) for p in path)):
                return "path"
    if cmd == "vel" and not (within(packet.get("linear"), 0.5) and
                             within(packet.get("angular"), 3)):
        return "velocity"
    if cmd == "rpm" and not (within(packet.get("left"), 200) and
                             within(packet.get("right"), 200)):
        return "rpm"


def wrap(degrees):
    return (degrees + 180) % 360 - 180


class Swarm:
    def __init__(self, config, wheels=None):
        self.id = config["id"]
        self.boot_id = "".join("%02x" % b for b in os.urandom(8))
        self.name = config.get("name") or "Car%02d" % self.id
        self.mac = ""
        self.group = config["group"]
        self.port = config["port"]
        self.controller_ip = config.get("controller_ip", "")
        if type(self.controller_ip) is not str:
            raise ValueError("invalid controller_ip")
        if (type(self.id) is not int or self.id <= 0 or
                type(self.name) is not str or len(self.name) > 32 or
                type(self.group) is not int or type(self.port) is not int or
                not 1 <= self.port <= 65535):
            raise ValueError("Invalid swarm.json")
        self.drive_mode = config.get("drive_mode", "pi")
        self.encoders = None
        if type(config.get("encoder_only", False)) is not bool or (
                config.get("encoder_only") and config.get("drive") is not False):
            raise ValueError("encoder_only requires drive=false")
        if self.drive_mode not in ("pi", "pid", "pwm", "pose_pi"):
            raise ValueError("drive_mode must be pi, pid, pwm or pose_pi")
        self.wheels = wheels if config.get("drive") is True else None
        self.decoder = Decoder(swarm=True)
        self.bolt = self.bolt_seen = None
        self.radio_route = None
        self.radio_uart = None
        self.downlinks = {}
        self.radio_reply = None
        self.owner = self.received = self.target = self.window = None
        self.route = None
        self.route_index = 0
        self.estop = False
        self.manual_estop = False
        self.keep_on_stall = False
        self.stall_info = None
        self.fault = ""
        self.mode = "disarmed" if self.wheels else "monitor"
        self.x = self.y = self.heading = self.speed = self.battery = 0
        self.omega = 0
        self.forward_speed = 0
        self.frame = 0
        self.last_frame = None
        self.last_uart_rx = self.last_telemetry = None
        self.last_decode_error = None
        self.pose_issue = "uart_wait"
        self.ids = []
        self.sequences = {}
        self.observers = {}

    def stop(self, reason, release=True):
        if self.wheels:
            self.wheels.stop()
            self.fault = self.wheels.status()["fault"] or self.fault
            if self.fault:
                self.estop = release = True
        self.target = self.window = None
        self.route = None
        if release:
            self.owner = None
        self.mode = "estop" if self.estop else reason

    def valid(self, now):
        return self.received is not None and 0 <= diff(now, self.received) < POSE_MS

    def guard(self, now):
        # Check before processing queued commands or fresh UART data after a pause.
        if self.received is not None and not self.valid(now):
            self.received = None
            self.pose_issue = "uart_timeout"
        if not self.owner:
            return
        if (self.owner[0] == RADIO_PEER or self.owner in self.downlinks) and not self.radio_info(now):
            self.stop("offline")
            return
        if not 0 <= diff(now, self.heartbeat) < LEASE_MS:
            self.stop("heartbeat_timeout")
        elif not self.valid(now):
            self.stop("pose_timeout")
        elif (self.target or self.window) and diff(now, self.started) >= self.timeout_ms:
            self.stop("goto_timeout")
        elif self.mode in ("vel", "rpm") and diff(now, self.manual) >= LEASE_MS:
            self.stop("command_timeout", False)
        elif self.window and diff(now, self.opened) >= RADIO_MS:
            self.stop("radio_timeout", False)

    def state(self, client, now, error=None):
        zero = [0] * 4
        data = self.wheels.status() if self.wheels else {}
        result = dict(v=1, id=self.id, group=self.group, mac=self.mac, session=client[1],
                      seq=self.sequences.get(client, (0, 0))[1], cmd="state",
                      armed=self.owner == client, estop=self.estop,
                      enabled=self.wheels is not None, valid=self.valid(now),
                      drive_mode=self.drive_mode if self.wheels else "monitor",
                      x=self.x, y=self.y, heading=self.heading, speed=self.speed,
                      angular=self.omega, pose_age_ms=diff(now, self.received) if self.valid(now) else None,
                      battery=self.battery, state=self.mode, fault=self.fault,
                      ms=now, frame=self.frame, boot_id=self.boot_id,
                      pose_v1=self.drive_mode in ("pi", "pid"), route_index=self.route_index,
                      task_timer=True, mac_target=True, bolt=self.radio_info(now))
        if client in self.downlinks:
            result["radio_tx"] = self.downlinks[client][0]
        if not result["valid"]:
            result["pose_issue"] = self.pose_issue or "uart_timeout"
            result["uart_errors"] = self.decoder.errors
            if self.last_uart_rx is not None:
                result["uart_rx_age_ms"] = diff(now, self.last_uart_rx)
            if result["pose_issue"] == "uart_timeout":
                if self.last_uart_rx is None or diff(now, self.last_uart_rx) >= POSE_MS:
                    result["pose_issue"] = "uart_silent"
                elif self.last_telemetry is not None and diff(now, self.last_telemetry) < POSE_MS:
                    result["pose_issue"] = "uart_repeat"
                elif self.last_decode_error is not None and diff(now, self.last_decode_error) < POSE_MS:
                    result["pose_issue"] = "uart_decode"
                else:
                    result["pose_issue"] = "uart_no_pose"
        for field in ("rpm", "counts", "pwm", "setpoint"):
            result[field] = data.get(field, zero)
        if data.get("fault_info"):
            result["fault_info"] = data["fault_info"]
        if data.get("recovery"):
            result["recovery"] = data["recovery"]
            result["reset_ready"] = data.get("reset_ready") is True and self.stationary(now)
        if self.encoders:
            if not self.wheels:
                result["drive_mode"] = "encoder"
            result["counts"] = self.encoders.counts()
        if self.mode == "stalled" and self.stall_info:
            result["stall"] = self.stall_info
        if error:
            result["error"] = error
        return result

    def receive(self, raw, peer, now):
        self.guard(now)
        try:
            packet = json.loads(raw.decode()) if len(raw) <= MAX_PACKET else None
        except (ValueError, RuntimeError, OverflowError):
            packet = None
        if type(packet) is dict:
            if packet.get("cmd") in ("state", "device"):
                return None
            if packet.get("cmd") == "discover":
                nonce = packet.get("nonce")
                if packet.get("v") != 1 or not valid_session(nonce) or not self.mac:
                    return None
                return dict(v=1, cmd="device", device="BitdeckCar", nonce=nonce,
                            id=self.id, group=self.group, name=self.name, mac=self.mac,
                            port=self.port, enabled=self.wheels is not None, estop=self.estop,
                            mac_target=True, bolt=self.radio_info(now))
            if "target_mac" in packet:
                if not self.mac or packet["target_mac"] != self.mac:
                    return None
                packet["id"] = self.id
        session = packet.get("session") if type(packet) is dict else None
        client = (peer, session if valid_session(session) else "")
        error = validate(packet, self.id)
        if not error:
            error = self.command(client, packet, now)
        return self.state(client, now, error)

    def command(self, client, packet, now):
        cmd, seq = packet["cmd"], packet["seq"]
        seen, accepted = self.sequences.get(client, (0, 0))
        # Even a stale emergency packet may inhibit motion, never enable it.
        if cmd in STOPS:
            if cmd == "estop":
                self.manual_estop = self.estop = True
            keep = (cmd == "stop" and packet.get("keep_armed") is True and
                    client == self.owner and seq > seen and not self.estop)
            self.stop("stopped" if cmd == "stop" else "disarmed", not keep)
        if client not in self.sequences and len(self.sequences) >= 64:
            return "sessions_full"
        if seq <= seen:
            return "stale"
        error = self.apply(client, packet, now)
        # A rejected motion request must not become executable on replay after ARM.
        self.sequences[client] = (seq, accepted if error else seq)
        return error

    def apply(self, client, packet, now):
        cmd = packet["cmd"]
        if cmd in STOPS:
            return
        if cmd == "hello":
            if "radio_tx" in packet:
                token = packet["radio_tx"]
                if (type(token) is not int or not 0 <= token <= 0xffffffff or
                        not self.mac or packet.get("target_mac") != self.mac or
                        not self.radio_info(now) or packet.get("bolt") != self.bolt):
                    return "bolt_mismatch"
                if any(other != client and binding[0] == token for other, binding in self.downlinks.items()):
                    return "radio_conflict"
                self.downlinks[client] = (token, self.bolt)
            if client not in self.observers and len(self.observers) >= 8:
                oldest = max((k for k in self.observers if k != self.owner),
                             key=lambda k: diff(now, self.observers[k]))
                del self.observers[oldest]
                self.downlinks.pop(oldest, None)
            self.observers[client] = now
            return
        if self.controller_ip and client[0][0] != self.controller_ip:
            return "controller_ip"
        if self.owner and client != self.owner:
            return "busy"
        if cmd == "clear_feedback":
            if client[0] != RADIO_PEER:
                stamp = packet.get("stamp")
                if (packet.get("boot_id") != self.boot_id or type(stamp) is not int
                        or not 0 <= stamp < 1 << 30 or not 0 <= diff(now, stamp) < LEASE_MS):
                    return "expired"
            if (self.owner or not self.estop or not self.fault.startswith("feedback:")
                    or not self.stationary(now) or self.wheels.clear_feedback(now) is not True):
                return "feedback_not_ready"
            self.finish_recovery()
            return "fault" if self.fault else None
        if cmd == "reset":
            if self.fault:
                return "fault"
            self.manual_estop = self.estop = False
            self.stop("disarmed")
            return
        if self.estop:
            return "estop"
        if not self.wheels:
            return "disabled"
        if not self.valid(now):
            return "pose"
        if cmd == "arm":
            if self.owner:
                return "already_armed"
            self.owner = client
            self.heartbeat = now
            self.mode = "armed"
            return
        if client != self.owner:
            return "disarmed"
        if cmd == "heartbeat":
            self.heartbeat = now
            return
        if self.drive_mode not in ("pi", "pid") and cmd in ("vel", "rpm"):
            self.stop("unsupported", False)
            return "requires_pi"
        if cmd in ("goto", "radio", "pose", "radio_pose"):
            if cmd in ("radio", "radio_pose") and packet.get("bolt") != self.radio_info(now):
                return "bolt_mismatch"
            goal = (packet["x"], packet["y"], packet["speed"])
            if cmd in ("pose", "radio_pose"):
                if self.drive_mode not in ("pi", "pid"):
                    return "requires_pi"
                goal += (packet["heading"], packet["via"])
            self.keep_on_stall = packet.get("keep_armed") is True
            if cmd in ("radio", "radio_pose"):
                self.stop("radio", False)
                self.started = now
                self.timeout_ms = packet.get("timeout_ms", GOTO_TIMEOUT_MS)
                self.window, self.opened = goal, now
            elif goal != self.target:
                self.started = now
                self.timeout_ms = packet.get("timeout_ms", GOTO_TIMEOUT_MS)
                self.goto(goal, now)
            return
        self.target = self.window = None
        self.route = None
        self.mode, self.manual = cmd, now
        if cmd == "vel":
            self.wheels.set_velocity(packet["linear"], packet["angular"])
        else:
            self.wheels.set_rpm(packet["left"], packet["right"])

    def goto(self, goal, now):
        self.stop("goto", False)
        self.target = goal
        self.route_index = 0
        if len(goal) == 5:
            self.route = [(a / 1000, b / 1000) for a, b in goal[4]]
            self.route.append(goal[:2])
            self.leg_start = self.x, self.y
            self.in_place = not goal[4] and (goal[0]-self.x)**2 + (goal[1]-self.y)**2 < .05**2
            self.settling = self.still_since = None
            self.align_best = None
            self.leg_best = None
        self.progress = now
        self.stall_info = None
        self.progress_counts = None
        self.best_distance = math.sqrt((goal[0] - self.x)**2 + (goal[1] - self.y)**2)
        self.progress_heading = self.heading
        self.turning = None
        self.speed_integral = self.throttle = 0
        self.last_control = now

    def radio_info(self, now):
        if self.bolt_seen is not None and 0 <= diff(now, self.bolt_seen) < 1500:
            return self.bolt
        return None

    def radio_command(self, raw, now):
        code, count, token, seq = struct.unpack("<BBII", raw[2:12])
        downlink = raw[:2] == b"RD"
        if downlink:
            for client, binding in self.downlinks.items():
                if binding == (token, self.bolt):
                    break
            else:
                return
            if not self.radio_info(now) and (code >= len(rosmo_radio.COMMANDS) or
                                             rosmo_radio.COMMANDS[code] not in STOPS):
                return
        else:
            if not self.radio_uart or not self.mac or not self.radio_info(now):
                return
            client = (RADIO_PEER, "%032x" % token)
        if code >= 128:
            offset = code - 128
            if client != self.owner or not 0 <= offset < count <= 60:
                return
            if offset == 0:
                self.radio_route = (token, seq, count, [])
            if not self.radio_route or self.radio_route[:3] != (token, seq, count):
                return
            points = self.radio_route[3]
            if len(points) != offset:
                self.radio_route = None
                return
            for n in range(min(4, count-offset)):
                points.append(list(struct.unpack("<hh", raw[12+4*n:16+4*n])))
            return
        via = []
        if self.radio_route and self.radio_route[:2] == (token, seq):
            via = self.radio_route[3]
            self.radio_route = None
        try:
            _, boot, stamp, packet = rosmo_radio.unpack_command(raw, via)
        except ValueError:
            return
        cmd = packet["cmd"]
        packet.update(v=1, id=self.id, session=client[1])
        if downlink and cmd == "clear_feedback":
            packet.update(boot_id=self.boot_id, stamp=stamp)
        error = validate(packet, self.id)
        if cmd not in STOPS and cmd != "hello":
            if (boot != int(self.boot_id[:8], 16) or stamp >= (1 << 30)
                    or not 0 <= diff(now, stamp) < LEASE_MS):
                error = "expired"
        if not error:
            error = self.command(client, packet, now)
        if downlink:
            if not error:
                self.observers[client] = now
            if self.radio_reply and (error or cmd != "heartbeat"):
                self.radio_reply(self.state(client, now, error), client[0], now)
            return
        state = self.state(client, now, error)
        for part in rosmo_radio.status_packets(token, seq, state, self.bolt.split("/")[-1]):
            if self.radio_uart.write(part) != len(part):
                print("Radio UART status write incomplete")
                if self.owner == client:
                    self.stop("offline")
                return

    def uart(self, data, now):
        self.guard(now)
        if data:
            self.last_uart_rx = now
        errors = self.decoder.errors
        for kind, msg in self.decoder.feed(data):
            if kind == RADIO_INFO:
                if self.bolt and msg != self.bolt and self.owner:
                    self.stop("offline")
                self.bolt, self.bolt_seen = msg, now
                continue
            if kind == RADIO_COMMAND:
                self.radio_command(msg, now)
                continue
            if kind == GOTO:
                cid = msg["command_id"]
                if cid in self.ids:
                    continue
                self.ids = self.ids[-31:] + [cid]
                if not self.owner or not self.window or msg["relative"]:
                    continue
                x, y = self.window[:2]
                if abs(x - msg["x_m"]) <= 0.001 and abs(y - msg["y_m"]) <= 0.001:
                    self.goto(self.window, now)
                continue
            self.last_telemetry = now
            x, y, yaw = msg["x_m"], msg["y_m"], msg["yaw_deg"]
            vx, vy = msg["vx_mps"], msg["vy_mps"]
            if (msg["supervisor"] & 0x0860 or not within(x, 10) or not within(y, 10)
                    or not within(yaw, 360) or not within(vx, 100) or not within(vy, 100)
                    or not within(msg["gyro_z_dps"], 4000)):
                self.received = None
                self.pose_issue = ("supervisor:%04X" % msg["supervisor"]
                                   if msg["supervisor"] & 0x0860 else "pose_range")
                if self.owner:
                    self.stop("invalid_pose")
                continue
            identity = (msg["sequence"], msg["time_ms"])
            if identity == self.last_frame:
                continue
            self.last_frame = identity
            self.x, self.y, self.heading = x, y, wrap(yaw - 90)
            self.speed = math.sqrt(vx * vx + vy * vy)
            if self.drive_mode == "pose_pi":
                heading = math.radians(self.heading)
                measured = vx * math.cos(heading) + vy * math.sin(heading)
                self.forward_speed = measured if self.received is None else (
                    self.forward_speed + .25 * (measured - self.forward_speed))
            self.omega = math.radians(msg["gyro_z_dps"])
            self.battery = msg["battery_pct"]
            self.received = now
            self.pose_issue = None
            self.frame += 1
        if self.decoder.errors != errors:
            self.last_decode_error = now

    def steer_pose(self, now):
        # Look ahead along the polyline; intermediate samples are not stop points.
        while True:
            tx, ty = self.route[self.route_index]
            dx, dy = tx - self.x, ty - self.y
            distance = math.sqrt(dx * dx + dy * dy)
            final = self.route_index == len(self.route) - 1
            if final or distance > .065:
                break
            self.leg_start = tx, ty
            self.route_index += 1
            self.leg_best = None
        if self.leg_best is None or distance <= self.leg_best - .02:
            self.leg_best, self.progress = distance, now
        if diff(now, self.progress) >= STALL_MS:
            self.stop("pose_failed", False)
            return
        heading = self.target[3]
        if final and (distance < .035 or self.in_place or self.align_best is not None):
            if distance >= .05:
                self.stop("pose_failed", False)
                return
            error = wrap(heading - self.heading)
            if self.align_best is None or abs(error) <= self.align_best - 3:
                self.align_best, self.progress = abs(error), now
            if abs(error) >= (3 if self.mode == "aligning" else 5):
                if self.mode != "aligning":
                    self.wheels.stop()
                self.mode = "aligning"
                self.settling = self.still_since = None
                turn = min(1.2, max(.55, abs(error) * .035))
                self.wheels.set_velocity(0, turn if error > 0 else -turn)
                return
            if self.settling is None:
                self.wheels.stop()
                self.mode, self.settling = "settling", now
            if (self.speed < .03 and abs(self.omega) < .10
                    and all(abs(rpm) < 3 for rpm in self.wheels.status().get("rpm", ()))):
                if self.still_since is None:
                    self.still_since, self.still_frame = now, self.frame
                elif diff(now, self.still_since) >= 200 and self.frame - self.still_frame >= 3:
                    self.stop("arrived", False)
                    return
            else:
                self.still_since = None
            if diff(now, self.settling) >= 1500:
                self.stop("pose_failed", False)
            return
        ax, ay = self.leg_start
        ux, uy = tx - ax, ty - ay
        length = math.sqrt(ux * ux + uy * uy)
        if length > .001:
            along = ((self.x - ax) * ux + (self.y - ay) * uy) / length
            t = min(1, max(0, (along + .10) / length))
            dx, dy = ax + t * ux - self.x, ay + t * uy - self.y
        if final and distance < .10 and abs(wrap(heading - math.degrees(
                math.atan2(ty - self.y, tx - self.x)))) < 90:
            # Extend the tangent to keep steering observable near the goal.
            dx = tx - self.x + (.10 - distance) * math.cos(math.radians(heading))
            dy = ty - self.y + (.10 - distance) * math.sin(math.radians(heading))
        error = wrap(math.degrees(math.atan2(dy, dx)) - self.heading)
        if abs(error) >= 90:
            if self.route_index == 0:
                self.wheels.set_velocity(0, 1.2 if error > 0 else -1.2)
            else:
                self.stop("pose_failed", False)
            return
        speed = min(self.target[2], distance * 1.2) if final else self.target[2]
        angle = math.radians(error)
        angular = max(-1.5, min(1.5, 2 * speed * math.sin(angle) / .10))
        self.wheels.set_velocity(speed * math.cos(angle), angular, approach=final and distance < .15)

    def steer(self, now):
        if self.route is not None:
            self.steer_pose(now)
            return
        x, y, speed = self.target
        dx, dy = x - self.x, y - self.y
        distance = math.sqrt(dx * dx + dy * dy)
        error = wrap(math.degrees(math.atan2(dy, dx)) - self.heading)
        if distance < 0.05:
            self.stop("arrived", False)
            return
        # Only pivot when forward motion cannot reduce the remaining distance.
        pivot = abs(error) >= 90
        forward = 0 if pivot else math.cos(math.radians(error))
        # Hysteresis is for progress reporting only, never a drive-mode switch.
        turning = abs(error) > (12 if self.turning else 32)
        changed_phase = turning != self.turning
        self.turning = turning
        if turning and changed_phase:
            self.progress_heading = self.heading
        # Net rotation, not accumulated jitter or a change in target bearing.
        if turning and abs(wrap(self.heading - self.progress_heading)) >= 3:
            self.progress_heading, self.progress = self.heading, now
        elif not pivot and distance <= self.best_distance - 0.02:
            self.best_distance, self.progress = distance, now
        if changed_phase or self.progress == now:
            self.phase_started = now
            self.phase_heading = self.heading
            self.phase_error = abs(error)
            self.phase_distance = distance
            if self.encoders:
                self.progress_counts = self.encoders.counts()
        if diff(now, self.progress) >= STALL_MS:
            self.stall_info = dict(phase="turn" if turning else "forward",
                                   idle_ms=diff(now, self.progress),
                                   rotation=wrap(self.heading - self.phase_heading),
                                   ms=diff(now, self.phase_started),
                                   angle_gain=self.phase_error - abs(error),
                                   distance_gain=self.phase_distance - distance)
            if self.progress_counts is not None:
                self.stall_info["counts"] = [a-b for a, b in zip(self.encoders.counts(), self.progress_counts)]
            self.stop("stalled", not self.keep_on_stall)
            return
        if self.drive_mode == "pose_pi":
            dt = min(.05, max(0, diff(now, self.last_control) / 1000))
            self.last_control = now
            if pivot:
                self.speed_integral = self.throttle = 0
            else:
                target = min(speed, .25, distance * .85) * forward
                deviation = target - self.forward_speed
                # Limit integral buildup and throttle changes; stop commands bypass the ramp.
                base = .12 + .55 * target + .30 * deviation
                if 0 < base + self.speed_integral < .28:
                    self.speed_integral = max(-.06, min(.06, self.speed_integral + .35 * deviation * dt))
                demand = max(0, min(.28, base + self.speed_integral))
                self.throttle += max(-1.5 * dt, min(1.0 * dt, demand - self.throttle))
            self.wheels.navigate_pwm(pivot, error, distance, self.throttle)
            return
        if self.drive_mode == "pwm":
            self.wheels.navigate_pwm(pivot, error, distance)
            return
        linear = forward * min(speed, distance * 1.2)
        angular = max(-1.5, min(1.5, error * 0.04))
        if self.drive_mode == "pid" and distance < .15 and not pivot:
            self.wheels.set_velocity(linear, angular, approach=True)
        else:
            self.wheels.set_velocity(linear, angular)

    def stationary(self, now):
        return self.valid(now) and self.speed < .03 and abs(self.omega) < .10

    def finish_recovery(self):
        self.fault = ""
        self.estop = self.manual_estop
        self.radio_route = None
        self.stop("disarmed")

    def tick(self, now):
        self.guard(now)
        if self.wheels and self.fault.startswith("feedback:") and not self.owner:
            if self.wheels.recover_feedback(now, self.stationary(now)) is True:
                self.finish_recovery()
            return
        if self.wheels and not self.fault:
            if self.target:
                self.steer(now)
            self.wheels.tick(now)
            self.fault = self.wheels.status()["fault"]
            if self.fault:
                self.estop = True
                self.stop("fault")

    def subscribers(self, now):
        if self.owner:
            yield self.owner
        for client in list(self.observers):
            if client != self.owner and diff(now, self.observers[client]) >= 2000:
                del self.observers[client]
                self.downlinks.pop(client, None)
            elif client != self.owner:
                yield client


def send(sock, state, peer):
    data = json.dumps(state).encode()
    try:
        sock.sendto(data, peer)
    except OSError as exc:
        if exc.args[0] not in TX_BUSY:
            raise
        return exc.args[0]


def run(car, sock, uart, wlan):
    car.radio_uart = uart
    last = polled = published = time.ticks_ms()
    connected = False
    interval = PUBLISH_MS
    blocked_owner = None
    blocked_since = last
    last_warning = None

    def transmit(state, peer, now):
        nonlocal interval, published, blocked_owner, blocked_since, last_warning
        error = send(sock, state, peer)
        owner_reply = car.owner and car.owner == (peer, state.get("session"))
        if not error:
            if owner_reply:
                blocked_owner = None
            return True
        # Never retry an old state or sleep in the control loop. Commands still get priority.
        interval = min(132, interval * 2)
        published = now
        if owner_reply and blocked_owner != car.owner:
            blocked_owner, blocked_since = car.owner, now
        if last_warning is None or diff(now, last_warning) >= 2000:
            print("UDP TX busy, dropped packet; errno", error, "peer", peer)
            last_warning = now
        return False

    car.radio_reply = transmit
    while True:
        now = time.ticks_ms()
        car.guard(now)
        if blocked_owner is not None:
            if blocked_owner != car.owner:
                blocked_owner = None
            elif diff(now, blocked_since) >= LEASE_MS:
                car.stop("offline")
                blocked_owner = None
                print("UDP TX timeout, disarmed")
        if diff(now, last) >= 20:
            last = now
            car.tick(now)
        if diff(now, polled) >= 10:
            if diff(now, polled) >= POSE_MS:
                car.decoder = Decoder(swarm=True)
                uart.read()
            polled = now
            data = uart.read(4096)
            if data:
                car.uart(data, now)
        if wlan is None or not wlan.isconnected():
            connected = False
            car.downlinks.clear()
            if car.owner and car.owner[0] != RADIO_PEER:
                car.stop("offline")
            time.sleep_ms(5)
            continue
        if not connected:
            connected = True
            print("UDP ready", wlan.ifconfig()[0], car.port)
        try:
            raw, peer = sock.recvfrom(MAX_PACKET + 1)
        except OSError as exc:
            if exc.args[0] != errno.EAGAIN:
                raise
        else:
            reply = car.receive(raw, peer, time.ticks_ms())
            if reply:
                transmit(reply, peer, time.ticks_ms())
        now = time.ticks_ms()
        if diff(now, published) >= interval:
            published = now
            car.guard(now)
            for client in car.subscribers(now):
                if client[0] != RADIO_PEER and not transmit(car.state(client, now), client[0], now):
                    break
            else:
                interval = max(PUBLISH_MS, interval // 2)
        time.sleep_ms(1)


def main():
    import network
    import socket
    from machine import UART

    with open("swarm.json") as stream:
        config = json.load(stream)
    car = Swarm(config)
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    car.mac = ":".join("%02X" % b for b in wlan.config("mac"))
    if type(config.get("wifi", True)) is not bool:
        raise ValueError("wifi must be true or false")
    if config.get("wifi", True):
        import rosmo_wifi
        hostname = "rosmo_" + car.mac.replace(":", "")[-4:]
        network.hostname(hostname)
        print("Wi-Fi hostname:", hostname)
        rosmo_wifi.setup(wlan, hostname, car.mac)
    else:
        wlan.active(False)
        wlan = None
    uart = UART(1, baudrate=115200, rx=18, tx=17, rxbuf=4096, timeout=0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        if wlan is not None:
            sock.bind(("0.0.0.0", car.port))
            sock.setblocking(False)
        if config.get("encoder_only"):
            from RosMo_Wheels import EncoderCheck
            car.encoders = EncoderCheck(config["wheels"])
        elif config.get("drive") is True:
            from RosMo_Wheels import Wheels
            if car.drive_mode == "pose_pi":
                from RosMo_Wheels import EncoderCheck
                car.encoders = EncoderCheck(config["wheels"])
            car.wheels = Wheels(config["wheels"], car.drive_mode)
            car.stop("disarmed")
        print("Swarm", car.id, car.group, car.port, car.mode)
        run(car, sock, uart, wlan)
    finally:
        try:
            if car.wheels:
                car.wheels.deinit()
            if car.encoders:
                car.encoders.deinit()
        finally:
            sock.close()
            uart.deinit()


if __name__ == "__main__":
    main()
