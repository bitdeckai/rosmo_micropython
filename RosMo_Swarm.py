"""Optional ESP32 fleet endpoint. Run instead of RosMo_WebServer, never alongside it."""
import json
import errno
import math
import os
import time

from uart2_protocol import Decoder, GOTO


POSE_MS = 250
LEASE_MS = 300
RADIO_MS = 3000
STALL_MS = 10000
GOTO_TIMEOUT_MS = 600000
MAX_PACKET = 1200
STOPS = ("stop", "disarm", "estop")
COMMANDS = STOPS + ("hello", "arm", "heartbeat", "reset", "goto", "radio", "vel", "rpm",
                    "pose", "radio_pose")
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
        self.decoder = Decoder()
        self.owner = self.received = self.target = self.window = None
        self.route = None
        self.route_index = 0
        self.estop = False
        self.keep_on_stall = False
        self.stall_info = None
        self.fault = ""
        self.mode = "disarmed" if self.wheels else "monitor"
        self.x = self.y = self.heading = self.speed = self.battery = 0
        self.omega = 0
        self.forward_speed = 0
        self.frame = 0
        self.last_frame = None
        self.ids = []
        self.sequences = {}
        self.observers = {}

    def stop(self, reason, release=True):
        if self.wheels:
            self.wheels.stop()
            self.fault = self.fault or self.wheels.status()["fault"]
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
        if not self.owner:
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
                      task_timer=True)
        for field in ("rpm", "counts", "pwm", "setpoint"):
            result[field] = data.get(field, zero)
        if data.get("fault_info"):
            result["fault_info"] = data["fault_info"]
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
                            port=self.port, enabled=self.wheels is not None, estop=self.estop)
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
                self.estop = True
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
            if client not in self.observers and len(self.observers) >= 8:
                oldest = max(self.observers, key=lambda k: diff(now, self.observers[k]))
                del self.observers[oldest]
            self.observers[client] = now
            return
        if self.controller_ip and client[0][0] != self.controller_ip:
            return "controller_ip"
        if self.owner and client != self.owner:
            return "busy"
        if cmd == "reset":
            if self.fault:
                return "fault"
            self.estop = False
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

    def uart(self, data, now):
        self.guard(now)
        for kind, msg in self.decoder.feed(data):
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
            x, y, yaw = msg["x_m"], msg["y_m"], msg["yaw_deg"]
            vx, vy = msg["vx_mps"], msg["vy_mps"]
            if (msg["supervisor"] & 0x0860 or not within(x, 10) or not within(y, 10)
                    or not within(yaw, 360) or not within(vx, 100) or not within(vy, 100)
                    or not within(msg["gyro_z_dps"], 4000)):
                self.received = None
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
            self.frame += 1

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

    def tick(self, now):
        self.guard(now)
        if self.wheels and not self.fault:
            if self.target:
                self.steer(now)
            self.wheels.tick(now)
            self.fault = self.wheels.status()["fault"]
            if self.fault:
                self.estop = True
                self.stop("fault")

    def subscribers(self, now):
        for client in list(self.observers):
            if diff(now, self.observers[client]) >= 2000:
                del self.observers[client]
            elif client != self.owner:
                yield client
        if self.owner:
            yield self.owner


def send(sock, state, peer):
    try:
        sock.sendto(json.dumps(state).encode(), peer)
    except OSError as exc:
        if exc.args[0] != errno.EAGAIN:
            raise
        print("UDP state queue full", peer)


def run(car, sock, uart, wlan):
    last = polled = published = time.ticks_ms()
    connected = False
    while True:
        now = time.ticks_ms()
        car.guard(now)
        if diff(now, last) >= 20:
            last = now
            car.tick(now)
        if diff(now, polled) >= 10:
            if diff(now, polled) >= POSE_MS:
                car.decoder = Decoder()
                uart.read()
            polled = now
            data = uart.read(4096)
            if data:
                car.uart(data, now)
        if not wlan.isconnected():
            connected = False
            if car.owner:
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
                send(sock, reply, peer)
        now = time.ticks_ms()
        if diff(now, published) >= 33:
            published = now
            car.guard(now)
            for client in car.subscribers(now):
                send(sock, car.state(client, now), client[0])
        time.sleep_ms(1)


def main():
    import network
    import socket
    from machine import UART
    from secrets import WIFI_NAME, WIFI_PASS

    with open("swarm.json") as stream:
        config = json.load(stream)
    car = Swarm(config)
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    car.mac = ":".join("%02X" % b for b in wlan.config("mac"))
    wlan.connect(WIFI_NAME, WIFI_PASS)
    uart = UART(1, baudrate=115200, rx=18, tx=17, rxbuf=4096, timeout=0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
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
