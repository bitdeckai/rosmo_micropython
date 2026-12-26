"""Cooperative four-wheel speed control. Verify board wiring first (doc/wheels.txt)."""

import math
import time
import machine


# RosMo_Encoded4wd, NOT the v0.9 PDF: forward, reverse, encoder A, B.
_PINS = ((40, 8, 38, 45), (1, 2, 44, 43), (21, 39, 14, 9), (15, 16, 7, 4))
# U1 net labels: M3, M4, M1, M2. Only after continuity checks, including GPIO0.
_V09 = ((40, 0, 19, 20), (1, 2, 44, 43), (38, 39, 14, 9), (15, 16, 7, 4))
_NAMES = ("RL", "RR", "FL", "FR")
_MAX_PWM = 0.65
_MAX_RPM = 200
_RAMP = 200  # rpm/s
_START_HOLD_MS = 300
_START_FADE_MS = 100
_START_LIMIT_MS = 500
_PCNT_LIMIT = 30000
_PCNT_FILTER = 80  # 1 us at 80 MHz


def _number(value, low, high):
    return type(value) in (float, int) and low <= value <= high


class _Wheel:
    def __init__(self, cpr, sign, pid=False, x4=False):
        self.x4 = x4
        self.cpr = cpr * 4 if x4 and cpr is not None else cpr
        self.sign = sign
        self.pid = pid
        self.start_duty = 0
        self.ks = None
        self.kv = .003
        self.outputs = []
        self.b = None
        self.counter = None
        self._raw = self._count = self.previous = 0
        self.rpm = 0
        self.reset()

    def attach(self, pins, open_loop, pwm_hz, unit):
        pin = machine.Pin
        for gpio in pins[:2]:
            self.outputs.append(machine.PWM(pin(gpio, pin.OUT, value=0),
                                            freq=pwm_hz, duty_u16=0))
        if open_loop:
            return
        self.attach_encoder(pins, unit)

    def attach_encoder(self, pins, unit):
        pin = machine.Pin
        self.a = pin(pins[2], pin.IN)
        self.b = pin(pins[3], pin.IN)
        if unit is None:
            self.b.irq(trigger=pin.IRQ_RISING, handler=self.edge)
            return
        from esp32 import PCNT
        self.counter = PCNT(unit, min=-_PCNT_LIMIT, max=_PCNT_LIMIT)
        # Preserve the B-rising/A-high positive convention: AB 00 -> 10 -> 11 -> 01 -> 00.
        self.counter.init(channel=0, pin=self.b, rising=PCNT.INCREMENT,
                          falling=PCNT.DECREMENT if self.x4 else PCNT.IGNORE,
                          mode_pin=self.a, mode_low=PCNT.REVERSE)
        if self.x4:
            self.counter.init(channel=1, pin=self.a, rising=PCNT.DECREMENT,
                              falling=PCNT.INCREMENT, mode_pin=self.b, mode_low=PCNT.REVERSE,
                              filter=_PCNT_FILTER)
        self.counter.start()

    @property
    def count(self):
        if self.counter is not None:
            # PCNT resets to zero at either limit. Never clear it between samples.
            raw = self.counter.value()
            delta = raw - self._raw
            if delta > _PCNT_LIMIT // 2:
                delta -= _PCNT_LIMIT
            elif delta < -_PCNT_LIMIT // 2:
                delta += _PCNT_LIMIT
            self._raw = raw
            self._count += self.sign * delta
        return self._count

    def edge(self, pin):
        self._count += self.sign if self.a.value() else -self.sign

    def detach_encoder(self):
        if self.counter is not None:
            self.counter.deinit()
            self.counter = None
        elif self.b is not None:
            self.b.irq(handler=None)
        self.b = None

    def reset(self):
        self.target = self.setpoint = self.pwm = self.integral = 0
        self.reset_start()
        self.filtered_rpm = None
        self.no_progress = self.wrong_way = self.overspeed = 0

    def reset_start(self):
        self.start_ms = self.start_counts = self.start_peak = 0
        self.peak_pwm = self.at_duty_ms = self.reverse_counts = 0
        self.fade_at = _START_LIMIT_MS - _START_FADE_MS

    def update(self, count, ms):
        delta = count - self.previous
        self.previous = count
        self.rpm = delta * 60000.0 / (ms * self.cpr)
        # Feedback belongs to the *previous* drive interval.
        if self.start_duty and self.start_ms < _START_LIMIT_MS and self.pwm:
            self.peak_pwm = max(self.peak_pwm, abs(self.pwm))
            if abs(self.pwm) >= self.start_duty - 1 / 65535:
                self.at_duty_ms += min(ms, _START_LIMIT_MS - self.start_ms)
                if self.ks is None and self.at_duty_ms >= _START_HOLD_MS:
                    # Reduce the next output immediately, not one full tick later.
                    self.fade_at = min(self.fade_at, self.start_ms)
            if delta * self.pwm < 0:
                self.reverse_counts += abs(delta)
        if self.start_ms < _START_LIMIT_MS and (self.pwm or (self.start_duty and self.setpoint)):
            self.start_ms += ms
        if self.pwm:
            progress = delta if self.pwm > 0 else -delta
            if self.start_ms < 500:
                if progress < 0:
                    if not self.start_duty:
                        self.start_ms = 500
                else:
                    self.start_counts += progress
            self.no_progress = 0 if progress > 0 else self.no_progress + ms
            self.wrong_way = 0 if progress >= 0 else self.wrong_way + ms
            if self.wrong_way >= 200:
                return "reverse"
            if self.no_progress >= 700:
                return "feedback"
        self.overspeed = self.overspeed + ms if abs(self.rpm) > 300 else 0
        if self.overspeed >= 200 and self.setpoint:
            return "overspeed"

        dt = ms / 1000.0
        # Force one unpowered interval before changing direction.
        goal = 0 if self.setpoint * self.target < 0 else self.target
        step = _RAMP * dt
        self.setpoint += max(-step, min(step, goal - self.setpoint))
        if not self.setpoint:
            self.reset_start()
            self.integral = self.pwm = self.no_progress = self.wrong_way = 0
            self.filtered_rpm = None
            return

        direction = 1 if self.setpoint > 0 else -1
        speed = abs(self.setpoint)
        error = speed - direction * self.rpm
        drive = self.kv * speed + 0.0015 * error + self.integral
        if self.pid:
            # Differentiate filtered feedback, not the ramped target, to avoid derivative kick.
            if self.filtered_rpm is None:
                self.filtered_rpm = self.rpm
            acceleration = (self.rpm - self.filtered_rpm) / (0.08 + dt)
            self.filtered_rpm += acceleration * dt
            drive -= direction * max(-.04, min(.04, .00005 * acceleration))
            if self.ks is not None:
                # Direction is applied once at the PWM output. Never add a timed boost.
                drive += self.ks
            elif self.start_duty:
                # A single fast sample suppresses assistance for this tick only.
                # Use the existing 80 ms filter for the permanent handoff.
                self.start_peak = max(self.start_peak, direction * self.filtered_rpm)
                if (not self.reverse_counts and self.start_ms < _START_LIMIT_MS
                        and abs(goal) >= max(20, speed) and direction * self.rpm < speed):
                    time_fade = 1 - (self.start_ms - self.fade_at) / _START_FADE_MS
                    fade = min(1, time_fade, (20 - self.start_peak) / 10)
                    if fade > 0:
                        floor = self.start_duty * min(1, speed / 20)
                        drive += max(0, floor - drive) * fade
            elif (self.start_counts < 2 and self.start_ms < 500 and not delta
                  and 20 <= speed <= abs(goal)):
                drive = max(drive, min(.20, .0006 * self.no_progress))
        if (drive < _MAX_PWM and error > 0) or (drive > 0 and error < 0):
            # A fast wheel must also be able to trim an excessive feedforward.
            lower = -.3 if self.ks is not None else 0
            self.integral = max(lower, min(.3, self.integral + .003 * error * dt))
        self.pwm = direction * max(0, min(_MAX_PWM, drive))

    def write(self):
        active = 0 if self.pwm >= 0 else 1
        self.outputs[1 - active].duty_u16(0)
        self.outputs[active].duty_u16(int(abs(self.pwm) * 65535))


def _encoder_pins(config):
    if (not isinstance(config, dict) or config.get("confirmed") is not True
            or config.get("uart0_free") is not True):
        raise ValueError("verify wiring and UART0 isolation")
    pcnt = config.get("pcnt", False)
    if type(pcnt) is not bool and pcnt != "x4":
        raise ValueError("pcnt must be true, false or x4")
    layout = config.get("layout", "legacy")
    if layout == "v0.9":
        if config.get("usb_free") is not True or config.get("gpio0_verified") is not True:
            raise ValueError("verify native USB isolation and GPIO0 boot wiring")
        return _V09
    if layout == "legacy":
        return _PINS
    raise ValueError("unknown wiring layout")


class EncoderCheck:
    """Count raw AB edges before direction calibration, without motor outputs."""
    def __init__(self, config):
        pins = _encoder_pins(config)
        self.wheels = [_Wheel(None, 1, x4=config.get("pcnt") == "x4") for _ in pins]
        try:
            for i, wheel in enumerate(self.wheels):
                wheel.attach_encoder(pins[i], i if config.get("pcnt") else None)
        except BaseException:
            self.deinit()
            raise

    def counts(self):
        return [wheel.count for wheel in self.wheels]

    def deinit(self):
        for wheel in self.wheels:
            wheel.detach_encoder()


class Wheels:
    def __init__(self, config, mode="pi"):
        if mode not in ("pi", "pid", "pwm", "pose_pi"):
            raise ValueError("invalid drive mode")
        self.open_loop = mode in ("pwm", "pose_pi")
        if self.open_loop:
            if (not isinstance(config, dict) or config.get("confirmed") is not True
                    or config.get("layout") != "legacy"):
                raise ValueError("verify legacy motor pins before PWM navigation")
            self._attach(_PINS, [_Wheel(None, None) for _ in _PINS])
            return
        pins = _encoder_pins(config)
        start_duty = config.get("start_duty", 0)
        if not _number(start_duty, 0, .20):
            raise ValueError("invalid start_duty")
        ff = config.get("feedforward")
        if "feedforward" in config and (not isinstance(ff, dict)
                or not _number(ff.get("ks"), 0, .20)
                or not _number(ff.get("kv"), 0, .01)):
            raise ValueError("invalid wheel feedforward")
        cpr = config.get("cpr")
        signs = config.get("signs")
        self.diameter = config.get("diameter")
        self.track = config.get("track")
        if (not isinstance(cpr, list) or len(cpr) != 4
                or not all(_number(c, 1, 100000) for c in cpr)
                or not isinstance(signs, list) or len(signs) != 4
                or not all(type(s) is int and s in (-1, 1) for s in signs)
                or not _number(self.diameter, 0.001, 2)
                or not _number(self.track, 0.001, 5)):
            raise ValueError("invalid wheel calibration")

        x4 = config.get("pcnt") == "x4"
        wheels = [_Wheel(cpr[i], signs[i], mode == "pid", x4=x4) for i in range(4)]
        if mode == "pid":
            for wheel in wheels:
                wheel.start_duty = start_duty
                if ff is not None:
                    wheel.ks = ff["ks"]
                    wheel.kv = ff["kv"]
        self._attach(pins, wheels, config.get("pcnt", False))

    def _attach(self, pins, wheels, pcnt=False):
        self.fault = ""
        self.fault_info = None
        self.recovery = None
        self._last = None
        self._wheels = wheels
        self._snapshot = [0] * 4
        self._closed = False
        try:
            # Match RosMo_Motors on the legacy PID chassis without disabling AB feedback.
            legacy_pid = pins is _PINS and wheels[0].pid
            pwm_hz = 50 if self.open_loop or legacy_pid else 1000
            for i, wheel in enumerate(self._wheels):
                wheel.attach(pins[i], self.open_loop, pwm_hz, i if pcnt else None)
        except BaseException:
            self.deinit()
            raise

    def navigate_pwm(self, turning, error, distance, throttle=None):
        if not self.open_loop or self.fault:
            self.stop()
            raise ValueError("PWM navigation unavailable")
        if turning:
            right = 0.20 if error > 0 else -0.20
            left = -right
        else:
            if throttle is None:
                throttle = 0.16 + 0.06 * min(1, max(0, (distance - 0.10) / 0.15))
            angle = math.radians(error)
            forward = throttle * math.cos(angle)
            bias = .20 * math.sin(angle)
            # Scale both wheels together so saturation preserves the turn radius.
            scale = .30 / max(.30, forward + abs(bias))
            left, right = (forward - bias) * scale, (forward + bias) * scale
        for wheel, duty in zip(self._wheels, (left, right, left, right)):
            wheel.target = duty

    def set_velocity(self, v, w, *, approach=False):
        if not _number(v, -0.5, 0.5) or not _number(w, -3, 3):
            self.stop()
            raise ValueError("velocity out of range")
        turn = w * self.track / 2
        scale = 60 / (math.pi * self.diameter)
        left, right = (v - turn) * scale, (v + turn) * scale
        # Turn about the inner wheel instead of commanding a near-zero reversal.
        if approach and v > 0:
            if abs(left) < 5 and right >= 10:
                left = 0
            elif abs(right) < 5 and left >= 10:
                right = 0
        scale = _MAX_RPM / max(_MAX_RPM, abs(left), abs(right))
        self._targets(left * scale, right * scale)

    def set_rpm(self, left, right):
        if not (_number(left, -_MAX_RPM, _MAX_RPM)
                and _number(right, -_MAX_RPM, _MAX_RPM)):
            self.stop()
            raise ValueError("rpm out of range")
        self._targets(left, right)

    def _targets(self, left, right):
        if self.open_loop:
            self.stop()
            raise ValueError("RPM requires PI or PID mode")
        if not self.fault:
            for wheel, target in zip(self._wheels, (left, right, left, right)):
                wheel.target = target

    def stop(self):
        for wheel in self._wheels:
            wheel.reset()
            for output in wheel.outputs:
                try:
                    output.duty_u16(0)
                except Exception:
                    self.fault = "stop"
                    self.recovery = None

    def recover_feedback(self, now, stationary):
        # Only observe passive encoder motion; never pulse a blocked motor.
        if self._closed or not self.fault.startswith("feedback:"):
            return False
        if any(w.target or w.setpoint or w.pwm for w in self._wheels):
            return False
        index = _NAMES.index(self.fault.split(":")[1])
        counts = [w.count for w in self._wheels]
        elapsed = time.ticks_diff(now, self._last)
        self._last = now
        if self.recovery is None or not 0 < elapsed <= 250:
            self.recovery = "settle"
            self._quiet_ms = 0
        elif counts != self._snapshot:
            self._quiet_ms = 0
            if self.recovery == "roll" and counts[index] != self._snapshot[index]:
                self._samples += 1
                if self._samples >= 3 and abs(counts[index] - self._origin) >= self._wheels[index].cpr / 8:
                    self.recovery = "stop"
        elif stationary:
            self._quiet_ms += elapsed
        else:
            self._quiet_ms = 0
        self._snapshot[:] = counts
        if self._quiet_ms >= 500:
            if self.recovery == "settle":
                self._origin = counts[index]
                self._samples = 0
                self.recovery = "roll"
            elif self.recovery == "stop":
                return self.clear_feedback(now)
        return False

    def clear_feedback(self, now):
        if (self._closed or not self.fault.startswith("feedback:") or self.recovery not in ("roll", "stop")
                or self._quiet_ms < 500 or not 0 <= time.ticks_diff(now, self._last) < 100
                or any(w.target or w.setpoint or w.pwm or w.count != count
                       for w, count in zip(self._wheels, self._snapshot))):
            return False
        for wheel, count in zip(self._wheels, self._snapshot):
            wheel.previous = count
            wheel.rpm = 0
        self.fault = ""
        self.fault_info = self.recovery = None
        return True

    def tick(self, now):
        if self.fault:
            return
        try:
            ms = 0 if self._last is None else time.ticks_diff(now, self._last)
            if self._last is not None and 0 <= ms < 20:
                return
            if ms < 0 or ms > 250:
                if any(w.pwm or w.setpoint for w in self._wheels):
                    self.fault = "timing"
                    self.stop()
                    return
                ms = 0
            self._last = now
            if self.open_loop:
                for wheel in self._wheels:
                    wheel.pwm = 0 if wheel.pwm * wheel.target < 0 else wheel.target
                    wheel.write()
                return
            software_irq = self._wheels[0].counter is None
            if software_irq:
                state = machine.disable_irq()
            try:
                for i in range(4):
                    self._snapshot[i] = self._wheels[i].count
            finally:
                if software_irq:
                    machine.enable_irq(state)
            for i, wheel in enumerate(self._wheels):
                if not ms:
                    wheel.previous = self._snapshot[i]
                    continue
                problem = wheel.update(self._snapshot[i], ms)
                if problem:
                    rpm, duty, elapsed = wheel.setpoint, wheel.pwm, wheel.no_progress
                    peak, held, reverse = wheel.peak_pwm, wheel.at_duty_ms, wheel.reverse_counts
                    self.fault = problem + ":" + _NAMES[i]
                    self.stop()
                    self.fault_info = dict(setpoint=rpm, pwm=duty, no_progress_ms=elapsed)
                    if wheel.start_duty:
                        self.fault_info.update(start_duty=wheel.start_duty, peak_pwm=peak,
                                               at_duty_ms=held, reverse_counts=reverse)
                    return
            if ms:
                for wheel in self._wheels:
                    wheel.write()
        except BaseException:
            self.fault = "control"
            self.stop()
            raise

    def status(self):
        return {
            "rpm": [w.rpm for w in self._wheels],
            "counts": [w.count for w in self._wheels],
            "pwm": [w.pwm for w in self._wheels],
            "setpoint": [w.setpoint for w in self._wheels],
            "fault": self.fault,
            "recovery": self.recovery,
            "reset_ready": self.recovery == "roll" and self._quiet_ms >= 500,
            "fault_info": self.fault_info,
        }

    def deinit(self):
        if self._closed:
            return
        self.stop()
        self._closed = True
        self.fault = self.fault or "closed"
        for wheel in self._wheels:
            if wheel.b is not None:
                try:
                    wheel.detach_encoder()
                except Exception:
                    self.fault = "deinit"
            for output in wheel.outputs:
                try:
                    output.deinit()
                except Exception:
                    self.fault = "deinit"
            wheel.outputs = []
