"""Ground navigation in Lighthouse world coordinates (metres, degrees)."""
import math
import time

from uart2_protocol import Decoder, GOTO


DRIVE_ENABLED = True
MAX_AGE_MS = 250


def wrap(angle):
    return (angle + 180) % 360 - 180


class Navigation:
    def __init__(self, car):
        self.car = car
        self.decoder = Decoder()
        self.pose = self.target = None
        self.state = "Idle"
        self.ids = []
        self.last_tick = time.ticks_ms()
        self.last_print = self.last_tick

    def stop(self, reason):
        self.car.stop()
        self.target = None
        self.state = reason
        print(reason)

    def ready(self, now):
        return self.pose is not None and time.ticks_diff(now, self.received) < MAX_AGE_MS

    def goto(self, source, x, y, relative=False):
        now = time.ticks_ms()
        if not self.ready(now):
            self.stop("Rejected: no fresh pose")
            return False
        if relative:
            x += self.pose[0]
            y += self.pose[1]
        if not math.isfinite(x) or not math.isfinite(y):
            self.stop("Rejected: invalid coordinates")
            return False
        self.car.stop()
        self.target = (x, y)
        self.source = source
        self.started = self.progress = now
        self.best_distance = math.inf
        self.best_error = None
        self.state = "Starting"
        print(self.status())
        return True

    def tick(self, uart):
        now = time.ticks_ms()
        stalled = time.ticks_diff(now, self.last_tick) >= MAX_AGE_MS
        self.last_tick = now
        if stalled:
            self.pose = None
            self.decoder = Decoder()
            uart.read()
        if self.target and not self.ready(now):
            self.stop("Stopped: telemetry timeout")
        data = uart.read(4096)
        if data:
            for kind, msg in self.decoder.feed(data):
                if kind == GOTO:
                    cid = msg["command_id"]
                    if cid not in self.ids:
                        self.ids = self.ids[-15:] + [cid]
                        self.goto("Radio", msg["x_m"], msg["y_m"], msg["relative"])
                    continue
                # Crazyflie +X points to the car's left.
                pose = (msg["x_m"], msg["y_m"], wrap(msg["yaw_deg"] - 90))
                if msg["supervisor"] & 0x0860 or not all(math.isfinite(v) for v in pose):
                    self.pose = None
                    if self.target:
                        self.stop("Stopped: invalid pose or deck fault")
                    continue
                self.pose = pose
                self.received = now
        if self.target:
            self.steer(now)
            if self.target and time.ticks_diff(now, self.last_print) >= 500:
                self.last_print = now
                print(self.status())

    def steer(self, now):
        x, y, heading = self.pose
        dx, dy = self.target[0] - x, self.target[1] - y
        distance = math.sqrt(dx * dx + dy * dy)
        if not math.isfinite(distance):
            self.stop("Stopped: invalid distance")
            return
        if distance < 0.05:
            self.stop("Arrived")
            return
        if time.ticks_diff(now, self.started) >= 30000:
            self.stop("Stopped: navigation timeout")
            return
        error = wrap(math.degrees(math.atan2(dy, dx)) - heading)
        turning = abs(error) > 12
        # Switching near 12 degrees must not keep a stalled car running.
        if turning:
            if self.best_error is None:
                self.best_error = abs(error)
            elif abs(error) <= self.best_error - 5:
                self.best_error = abs(error)
                self.progress = now
        elif distance <= self.best_distance - 0.02:
            self.best_distance = distance
            self.best_error = None
            self.progress = now
        if DRIVE_ENABLED and time.ticks_diff(now, self.progress) >= 5000:
            phase = "turning" if turning else "forward"
            self.stop("Stopped: no progress (%s) | %.3f m | error %+.1f deg" %
                      (phase, distance, error))
            return
        if turning:
            action = "Left" if error > 0 else "Right"
            if DRIVE_ENABLED:
                turn = self.car.turn_left if error > 0 else self.car.turn_right
                turn(0.20)
        else:
            action = "Forward"
            if DRIVE_ENABLED:
                self.car.forward(0.16 if distance < 0.25 else 0.22)
        self.state = "%s | %.3f m | error %+.1f deg" % (action, distance, error)

    def status(self):
        mode = "DRIVE" if DRIVE_ENABLED else "PREVIEW"
        pose = "No pose"
        if self.ready(time.ticks_ms()):
            pose = "XY (%.3f, %.3f) m | heading %.1f deg" % self.pose
        goal = ""
        if self.target:
            goal = "\n%s -> (%.3f, %.3f) m" % (self.source, self.target[0], self.target[1])
        return "%s | %s%s\n%s" % (mode, pose, goal, self.state)
