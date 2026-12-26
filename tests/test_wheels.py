import json
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch


class Pin:
    IN, OUT, IRQ_RISING = range(3)
    pins = {}

    def __init__(self, gpio, mode, value=0):
        self.pins[gpio] = self
        self.gpio = gpio
        self.level = value
        self.handler = None

    def value(self):
        return self.level

    def irq(self, handler, trigger=None):
        self.handler = handler
        self.trigger = trigger


class PWM:
    channels = {}

    def __init__(self, pin, freq, duty_u16):
        self.channels[pin.gpio] = self
        self.freq = freq
        self.duty = duty_u16
        self.closed = False

    def duty_u16(self, duty):
        self.duty = duty

    def deinit(self):
        self.closed = True


machine = SimpleNamespace(Pin=Pin, PWM=PWM, disable_irq=lambda: 1, enable_irq=lambda x: None)
with patch.dict(sys.modules, machine=machine):
    import RosMo_Wheels as drive
    import RosMo_MotorTest as bench


def edges(a, b, n):
    Pin.pins[a].level = int(n > 0)
    pin = Pin.pins[b]
    for _ in range(abs(n)):
        pin.handler(pin)


class WheelTest(unittest.TestCase):
    def setUp(self):
        Pin.pins.clear()
        PWM.channels.clear()
        clock = patch.object(drive, "time", ticks_diff=lambda a, b: (a-b+2048) % 4096-2048)
        clock.start()
        self.addCleanup(clock.stop)
        self.config = dict(confirmed=True, uart0_free=True, cpr=[600, 600, 300, 600],
                           signs=[1, -1, 1, -1], diameter=0.05, track=0.2)

    def start(self, now=0):
        self.car = drive.Wheels(self.config)
        self.addCleanup(self.car.deinit)
        self.car.tick(now)
        self.assertStopped()

    def assertStopped(self):
        self.assertFalse(any(ch.duty for ch in PWM.channels.values()))

    def test_pcnt_signed_feedback_and_release(self):
        counters = [Mock() for _ in range(4)]
        pcnt = Mock(side_effect=counters)
        with patch.dict(sys.modules, esp32=SimpleNamespace(PCNT=pcnt)):
            car = drive.Wheels(dict(self.config, pcnt=True), "pid")
        self.addCleanup(car.deinit)
        self.assertEqual([c.args[0] for c in pcnt.call_args_list], list(range(4)))
        for unit, (a, b) in zip(counters, [(38, 45), (44, 43), (14, 9), (7, 4)]):
            unit.init.assert_called_once_with(channel=0, pin=Pin.pins[b], rising=pcnt.INCREMENT,
                                              falling=pcnt.IGNORE, mode_pin=Pin.pins[a], mode_low=pcnt.REVERSE)
            self.assertIsNone(Pin.pins[b].handler)
            unit.start.assert_called_once()
            unit.value.return_value = 0
        car.tick(0)
        for unit, count in zip(counters, [6, -6, 3, -6]):
            unit.value.return_value = count
        car.tick(100)
        self.assertEqual(car.status()["counts"], [6, 6, 3, 6])
        self.assertEqual(car.status()["rpm"], [6, 6, 6, 6])
        car.deinit()
        for unit in counters:
            unit.deinit.assert_called_once()

    def test_pcnt_x4_quadrature_direction_rocking_and_speed(self):
        units = [Mock() for _ in range(4)]
        pcnt = Mock(side_effect=units, INCREMENT=1, DECREMENT=-1, REVERSE=-1)
        with patch.dict(sys.modules, esp32=SimpleNamespace(PCNT=pcnt)):
            car = drive.Wheels(dict(self.config, pcnt="x4"), "pid")
        self.addCleanup(car.deinit)
        for unit in units:
            unit.value.return_value = 0
            self.assertEqual(unit.init.call_args.kwargs["filter"], 80)
        car.tick(0)

        def transition(unit, gpio, level):
            channels = [call.kwargs for call in unit.init.call_args_list]
            channel, = [c for c in channels if c["pin"].gpio == gpio]
            self.assertNotEqual(channel["pin"].value(), level)
            channel["pin"].level = level
            action = channel["rising" if level else "falling"]
            if not channel["mode_pin"].value():
                action *= channel["mode_low"]
            unit.value.return_value += action

        for i, (a, b) in enumerate(((38, 45), (44, 43), (14, 9), (7, 4))):
            first, second = (a, b) if i in (0, 2) else (b, a)
            transition(units[i], first, 1)
            self.assertEqual(car.status()["counts"][i], 1)
            transition(units[i], first, 0)
            self.assertEqual(car.status()["counts"][i], 0)
            for gpio, level in ((first, 1), (second, 1), (first, 0), (second, 0)):
                transition(units[i], gpio, level)
        car.tick(20)
        self.assertEqual(car.status()["counts"], [4] * 4)
        self.assertEqual(car.status()["rpm"], [5, 5, 10, 5])
        # FR has sign -1, so A leading B is reverse on this wheel.
        for gpio, level in ((7, 1), (4, 1), (7, 0), (4, 0)):
            transition(units[3], gpio, level)
        car.tick(40)
        self.assertEqual(car.status()["rpm"][3], -5)
        self.assertEqual(car.status()["counts"][3], 0)

    def test_pcnt_x4_second_channel_failure_leaves_motors_off(self):
        counter = Mock()
        counter.init.side_effect = [None, OSError("channel unavailable")]
        with patch.dict(sys.modules, esp32=SimpleNamespace(PCNT=Mock(return_value=counter))):
            with self.assertRaisesRegex(OSError, "channel unavailable"):
                drive.Wheels(dict(self.config, pcnt="x4"), "pid")
        counter.deinit.assert_called_once()
        counter.start.assert_not_called()
        self.assertStopped()

    def test_pcnt_raw_bidirectional_rollover(self):
        counters = [Mock() for _ in range(4)]
        with patch.dict(sys.modules, esp32=SimpleNamespace(PCNT=Mock(side_effect=counters))):
            enc = drive.EncoderCheck(dict(self.config, pcnt=True))
        self.addCleanup(enc.deinit)
        for raw, total in [(10000, 10000), (20000, 20000), (29999, 29999), (2, 30002)]:
            for unit, count in zip(counters, [raw, -raw, 0, 0]):
                unit.value.return_value = count
            self.assertEqual(enc.counts(), [total, -total, 0, 0])

    def test_pcnt_init_failure_releases_outputs_without_irq_fallback(self):
        first = Mock()
        pcnt = Mock(side_effect=[first, OSError("unit busy")])
        with patch.dict(sys.modules, esp32=SimpleNamespace(PCNT=pcnt)):
            with self.assertRaisesRegex(OSError, "unit busy"):
                drive.Wheels(dict(self.config, pcnt=True), "pid")
        first.deinit.assert_called_once()
        self.assertStopped()
        self.assertTrue(all(ch.closed for ch in PWM.channels.values()))

    def test_bench_reprompts_and_accepts_explicit_level(self):
        config = dict(drive=True, wheels=dict(self.config, layout="legacy"))
        answers = ["TEST", "RL 10", "FR 21", "FR 14", "FR 14", "RL 10", "Q"]
        with patch("builtins.open"), patch.object(bench.json, "load", return_value=config), \
                patch("builtins.input", side_effect=answers), patch("builtins.print"), \
                patch.object(bench, "time"), patch.object(bench, "pulse") as pulse:
            pulse.side_effect = [("START", 30, 300, 10), ("NO_COUNTS", 0, 300, 0)]
            bench.main()
        self.assertEqual([c.args[1:] for c in pulse.call_args_list], [(3, 14), (0, 10)])
        self.assertStopped()

    def test_bench_all_14_once_and_reverse_cutoff(self):
        config = dict(drive=True, wheels=dict(self.config, layout="legacy"))
        for reverse in (False, True):
            clock = SimpleNamespace(now=0, ticks_ms=lambda: clock.now, ticks_diff=lambda a, b: a-b)

            def advance(ms):
                clock.now += ms
                if ms == 200:
                    self.assertStopped()
                    return
                active = {pin: ch.duty for pin, ch in PWM.channels.items() if ch.duty}
                self.assertEqual(active, dict.fromkeys((40, 1, 21, 15), int(.14 * 65535)))
                if clock.now >= 440:
                    edges(38, 45, 1)
                edges(44, 43, 1 if reverse else -2)
                edges(14, 9, 1)

            clock.sleep_ms = advance
            with patch("builtins.open"), patch.object(bench.json, "load", return_value=config), \
                    patch("builtins.input", side_effect=["TEST", "ALL 16", "ALL 14"]), \
                    patch("builtins.print") as output, patch.object(bench, "time", clock):
                bench.main()
            lines = [c.args[0] for c in output.call_args_list if "count=" in c.args[0]]
            self.assertEqual([line[:2] for line in lines], list(bench.ORDER))
            if reverse:
                self.assertEqual(clock.now, 210)
                self.assertIn("REVERSE", lines[1])
                self.assertNotIn("count@", lines[1])
                self.assertEqual(sum("ABORTED" in line for line in lines), 3)
            else:
                self.assertEqual(clock.now, 500)
                self.assertIn("first=240ms  count@200ms=0", lines[0])
                self.assertIn("first=10ms  count@200ms=40", lines[1])
                self.assertIn("first=--  count@200ms=0", lines[3])
                self.assertIn("count=60  avg=20.0 RPM  START", lines[1])
                self.assertIn("count=30  avg=20.0 RPM  START", lines[2])
                self.assertIn("NO_COUNTS", lines[3])
            self.assertStopped()
            self.assertTrue(all(ch.closed for ch in PWM.channels.values()))

    def test_bench_fr_pulse_measures_only_selected_motor(self):
        car = drive.Wheels(self.config, "pid")
        self.addCleanup(car.deinit)
        clock = SimpleNamespace(now=0, ticks_ms=lambda: clock.now, ticks_diff=lambda a, b: a-b)

        def advance(ms):
            clock.now += ms
            if ms == 200:
                self.assertStopped()
                return
            active = {pin: ch.duty for pin, ch in PWM.channels.items() if ch.duty}
            self.assertEqual(active, {15: int(.10 * 65535)})
            edges(7, 4, -1)

        clock.sleep_ms = advance
        with patch.object(bench, "time", clock):
            self.assertEqual(bench.pulse(car, 3, 10), ("START", 30, 300, 10))
        self.assertStopped()

    def test_bench_stops_on_reverse_cross_wiring_and_interrupt(self):
        car = drive.Wheels(self.config, "pid")
        self.addCleanup(car.deinit)
        clock = SimpleNamespace(ticks_ms=lambda: 0, ticks_diff=lambda a, b: 10)
        with patch.object(bench, "time", clock):
            for pins, reason in [((7, 4), "REVERSE"), ((38, 45), "OTHER_WHEEL")]:
                clock.sleep_ms = lambda ms: edges(*pins, 1) if ms == 10 else None
                self.assertEqual(bench.pulse(car, 3, 10)[0], reason)
                self.assertStopped()
            def interrupt(ms):
                if ms == 10:
                    raise KeyboardInterrupt
            clock.sleep_ms = interrupt
            with self.assertRaises(KeyboardInterrupt):
                bench.pulse(car, 3, 10)
            self.assertStopped()

    def test_invalid_config_before_gpio(self):
        for key, bad in (("confirmed", 1), ("uart0_free", False), ("diameter", 0),
                         ("track", float("nan")), ("cpr", [10]*3), ("cpr", [0]*4),
                         ("signs", [True]*4), ("signs", [1, 1, 0, 1])):
            with self.subTest(key=key), self.assertRaises(ValueError):
                drive.Wheels(dict(self.config, **{key: bad}))
        self.assertFalse(Pin.pins)

    def test_encoder_check_has_no_motor_outputs_or_direction_correction(self):
        with self.assertRaises(ValueError):
            drive.EncoderCheck(dict(self.config, uart0_free=False))
        check = drive.EncoderCheck(dict(self.config, cpr=[0]*4))
        self.assertFalse(PWM.channels)
        self.assertEqual(set(Pin.pins), {38, 45, 44, 43, 14, 9, 7, 4})
        edges(44, 43, -10)
        edges(7, 4, 4)
        self.assertEqual(check.counts(), [0, -10, 0, 4])
        check.deinit()
        self.assertFalse(any(p.handler for p in Pin.pins.values()))

    def test_pose_pi_uses_separate_ab_inputs_and_positive_differential_drive(self):
        config = dict(self.config, layout="legacy", cpr=[0]*4)
        check = drive.EncoderCheck(config)
        self.addCleanup(check.deinit)
        car = drive.Wheels(config, "pose_pi")
        self.addCleanup(car.deinit)
        for now, error in ((0, 11), (20, 13), (40, -14)):
            car.navigate_pwm(False, error, 1, .22)
            car.tick(now)
            left, right = car.status()["pwm"][:2]
            self.assertTrue(0 < left <= .30 and 0 < right <= .30)
            self.assertGreater((right-left)*error, 0)
        edges(38, 45, 7)
        self.assertEqual(check.counts(), [7, 0, 0, 0])
        car.stop()
        self.assertStopped()

    def test_arc_keeps_positive_mean_duty_and_blends_into_pivot(self):
        car = drive.Wheels(dict(confirmed=True, layout="legacy"), "pose_pi")
        self.addCleanup(car.deinit)
        now = 0
        for direction in (1, -1):
            car.stop()
            for angle in (0, 31, 32, 33, 45, 60, 75, 89, 90):
                car.navigate_pwm(angle >= 90, direction * angle, 1, .22)
                car.tick(now)
                now += 20
                left, right = car.status()["pwm"][:2]
                if angle < 90:
                    self.assertGreater(left + right, 0)
                else:
                    self.assertAlmostEqual(left + right, 0)
                if angle:
                    self.assertGreater((right-left)*direction, 0)
                self.assertLessEqual(max(abs(left), abs(right)), .300001)

    def test_pwm_legacy_navigation_and_watchdog(self):
        for layout in ("unverified", "v0.9"):
            with self.assertRaises(ValueError):
                drive.Wheels(dict(self.config, layout=layout), "pwm")
        car = drive.Wheels(dict(confirmed=True, layout="legacy"), "pwm")
        self.addCleanup(car.deinit)
        self.assertEqual(set(Pin.pins), {40, 8, 1, 2, 21, 39, 15, 16})
        self.assertStopped()
        car.navigate_pwm(True, 90, 1)
        car.tick(0)
        self.assertEqual({p for p, c in PWM.channels.items() if c.duty}, {8, 1, 39, 15})
        car.navigate_pwm(False, 0, 1)
        car.tick(20)
        self.assertEqual(car.status()["pwm"], [0, .22, 0, .22])
        car.tick(40)
        self.assertEqual(car.status()["pwm"], [.22]*4)
        car.navigate_pwm(False, 0, .1)
        car.tick(60)
        self.assertEqual(car.status()["pwm"], [.16]*4)
        car.tick(330)
        self.assertStopped()
        self.assertEqual(car.status()["fault"], "timing")

    def test_schematic_layout_requires_isolation(self):
        self.config.update(layout="v0.9")
        with self.assertRaises(ValueError):
            drive.Wheels(self.config)
        self.assertFalse(Pin.pins)
        self.config.update(usb_free=True, gpio0_verified=True)
        self.start()
        edges(19, 20, 4)
        self.assertEqual(self.car.status()["counts"], [4, 0, 0, 0])
        self.assertEqual(set(PWM.channels), {40, 0, 1, 2, 38, 39, 15, 16})

    def test_pid_damps_each_wheel_and_rejects_missing_calibration(self):
        with self.assertRaises(ValueError):
            drive.Wheels(dict(self.config, cpr=[0]*4), "pid")
        self.assertFalse(Pin.pins)
        car = drive.Wheels(dict(self.config, diameter=.044, track=.073), "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        car.set_velocity(.15, 0)
        car.tick(200)
        edges(38, 45, 20)
        edges(44, 43, -20)
        car.tick(400)
        before = car.status()
        self.assertAlmostEqual(before["setpoint"][0], .15 * 60 / (.044 * drive.math.pi))
        edges(38, 45, 60)
        edges(44, 43, -20)
        car.tick(600)
        left, right = car.status()["pwm"][:2]
        # Same prior integral, 20 rpm difference: PID damps more than P alone.
        self.assertGreater(right - left, .0015 * 20)
        car.stop()
        self.assertStopped()
        car.set_rpm(-40, -40)
        car.tick(800)
        self.assertEqual(len(set(car.status()["pwm"])), 1)
        self.assertLess(car.status()["pwm"][0], 0)

    def test_feedforward_trims_fast_wheels_and_stops_on_right_side_loss(self):
        config = dict(self.config, cpr=[600]*4, start_duty=.14,
                      feedforward=dict(ks=.05, kv=.003))
        car = drive.Wheels(config, "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        car.set_rpm(20, 20)
        for now in range(20, 721, 20):
            if now > 100:
                edges(38, 45, 5)  # 25 RPM
                edges(14, 9, 4)   # 20 RPM
            car.tick(now)
            if now == 600:
                rl, rr, fl, fr = car.status()["pwm"]
                self.assertLess(rl, fl)
                self.assertLess(rl, .05 + .003 * 20 - .0015 * 5)
                self.assertGreater(rr, .14)
                self.assertEqual(rr, fr)
        self.assertEqual(car.fault, "feedback:RR")
        self.assertEqual(car.fault_info["no_progress_ms"], 700)
        self.assertStopped()

    def test_confirmed_feedback_clear_without_wheel_motion(self):
        self.start()
        car = self.car
        car.set_rpm(20, 20)
        for now in range(20, 721, 20):
            car.tick(now)
        for now in range(740, 1240, 20):
            car.recover_feedback(now, True)
        self.assertFalse(car.clear_feedback(1220))
        car.recover_feedback(1240, True)
        self.assertTrue(car.status()["reset_ready"])
        edges(7, 4, 1)
        self.assertFalse(car.clear_feedback(1241))
        for now in range(1260, 1761, 20):
            car.recover_feedback(now, True)
        self.assertTrue(car.clear_feedback(1762))
        car.tick(1780)
        self.assertFalse(car.fault)
        self.assertStopped()

    def test_feedback_recovery_requires_fault_wheel_then_standstill(self):
        self.start()
        car = self.car
        car.set_rpm(20, 20)
        for now in range(20, 721, 20):
            car.tick(now)
        self.assertEqual(car.fault, "feedback:RL")
        for now in range(740, 1761, 20):
            self.assertFalse(car.recover_feedback(now, True))
        self.assertEqual(car.recovery, "roll")
        edges(7, 4, -100)
        self.assertFalse(car.recover_feedback(1780, True))
        self.assertEqual(car.recovery, "roll")
        for now in range(1800, 1900, 20):
            edges(38, 45, 15)
            self.assertFalse(car.recover_feedback(now, False))
            self.assertStopped()
        self.assertEqual(car.recovery, "stop")
        for now in range(1900, 2500, 20):
            self.assertFalse(car.recover_feedback(now, False))
        for now in range(2500, 2980, 20):
            self.assertFalse(car.recover_feedback(now, True))
        self.assertTrue(car.recover_feedback(2980, True))
        car.tick(3000)
        self.assertFalse(car.fault)
        self.assertEqual(car.status()["rpm"], [0]*4)
        self.assertStopped()

    def test_feedforward_zero_stop_restart_and_reverse(self):
        car = drive.Wheels(dict(self.config, feedforward=dict(ks=.05, kv=.003)), "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        car.tick(20)
        self.assertStopped()
        car.set_rpm(20, -20)
        car.tick(120)
        forward, reverse = car.status()["pwm"][:2]
        self.assertAlmostEqual(forward, .14)
        self.assertAlmostEqual(reverse, -forward)
        car.tick(220)
        car.stop()
        self.assertStopped()
        car.set_rpm(-20, 20)
        car.tick(320)
        self.assertAlmostEqual(car.status()["pwm"][0], -forward)
        car.set_rpm(20, -20)
        car.tick(420)
        self.assertStopped()

    def test_calibrated_start_fades_per_wheel_and_preserves_stall_stop(self):
        car = drive.Wheels(dict(self.config, start_duty=.14), "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        car.set_rpm(20, -20)
        for now in range(20, 101, 20):
            car.tick(now)
        self.assertEqual(car.status()["pwm"][:2], [.14, -.14])
        edges(38, 45, 2)  # 10 RPM
        edges(44, 43, -1)  # opposite to command
        car.tick(120)
        left, right = car.status()["pwm"][:2]
        self.assertAlmostEqual(left, .14)
        self.assertLess(abs(right), .14)
        edges(38, 45, 4)  # one 20 RPM sample
        car.tick(140)
        self.assertLess(car.status()["pwm"][0], left)
        car.tick(160)
        self.assertAlmostEqual(car.status()["pwm"][0], .14)
        for now in range(180, 721, 20):
            car.set_rpm(20, -20)
            if now <= 280:
                edges(38, 45, 6)  # sustained 30 RPM
            car.tick(now)
            if now == 300:
                self.assertLess(car.status()["pwm"][0], .12)
                self.assertEqual(car.status()["pwm"][2], .14)
            if now == 520:
                self.assertLess(car.status()["pwm"][2], .12)
        self.assertEqual(car.fault, "feedback:RR")
        detail = car.status()["fault_info"]
        self.assertEqual(detail["reverse_counts"], 1)
        self.assertEqual(detail["at_duty_ms"], 20)
        self.assertAlmostEqual(detail["peak_pwm"], .14)
        self.assertStopped()

    def test_third_jog_counts_full_duty_after_ramp_and_stops_on_missing_fr(self):
        car = drive.Wheels(dict(self.config, start_duty=.14), "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        now = 0
        for attempt in range(3):
            for elapsed in range(20, 721, 20):
                now += 20
                car.set_rpm(20, 20)
                if elapsed > 100:
                    edges(38, 45, 4)
                    edges(44, 43, -4)
                    edges(14, 9, 2)
                    if attempt < 2:
                        edges(7, 4, -4)
                car.tick(now)
                if elapsed == 380:
                    self.assertLess(car.status()["pwm"][0], .14)
                    if attempt == 2:
                        self.assertAlmostEqual(car.status()["pwm"][3], .14)
            if attempt < 2:
                self.assertFalse(car.fault)
                car.stop()
                self.assertStopped()
        self.assertEqual(car.fault, "feedback:FR")
        self.assertEqual(car.fault_info["no_progress_ms"], 700)
        self.assertEqual(car.fault_info["at_duty_ms"], 300)
        self.assertStopped()

    def test_pid_breakaway_pauses_on_first_edge_and_preserves_timeout(self):
        car = drive.Wheels(self.config, "pid")
        self.addCleanup(car.deinit)
        self.assertEqual({ch.freq for ch in PWM.channels.values()}, {50})
        car.tick(0)
        car.set_rpm(20, -20)
        for now in range(20, 421, 20):
            car.tick(now)
            self.assertLessEqual(max(map(abs, car.status()["pwm"])), .20)
        self.assertEqual(car.status()["pwm"][:2], [.20, -.20])
        edges(38, 45, 1)
        car.tick(440)
        self.assertLess(car.status()["pwm"][0], .15)
        for now in range(460, 721, 20):
            car.tick(now)
            if now == 540:
                self.assertLess(abs(car.status()["pwm"][1]), .15)
        self.assertEqual(car.status()["fault"], "feedback:RR")
        self.assertStopped()

    def test_pid_restart_after_coasting_and_one_isolated_edge(self):
        car = drive.Wheels(self.config, "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        car.set_rpm(20, 20)
        car.tick(20)
        edges(7, 4, -5)
        car.tick(40)
        car.stop()
        edges(7, 4, -1)
        for now in range(60, 601, 20):
            car.set_rpm(20, 20)
            if now == 100:
                edges(7, 4, -1)
                edges(38, 45, -1)
            car.tick(now)
            if now == 460:
                self.assertAlmostEqual(car.status()["pwm"][3], .20)
                self.assertLess(car.status()["pwm"][0], .15)
        self.assertLess(car.status()["pwm"][3], .15)

    def test_feedback_independent_signed_rpm_and_clock_wrap(self):
        self.start(4050)
        self.car.set_rpm(50, 50)
        self.car.tick(4060)
        self.assertStopped()
        self.car.tick(4)
        self.assertEqual(self.car.status()["setpoint"], [10]*4)
        edges(38, 45, 3)
        edges(44, 43, -6)
        edges(14, 9, 3)
        edges(7, 4, 3)
        self.car.tick(64)
        data = self.car.status()
        json.dumps(data)
        self.assertEqual(data["counts"], [3, 6, 3, -3])
        self.assertEqual(data["rpm"], [5, 10, 10, -5])
        self.assertGreater(data["pwm"][0], data["pwm"][1])
        self.assertEqual(data["pwm"][1], data["pwm"][2])
        self.assertGreater(data["pwm"][3], data["pwm"][0])
        self.assertEqual({p for p, c in PWM.channels.items() if c.duty}, {40, 1, 21, 15})

    def test_turn_reverse_stop_and_release(self):
        self.start()
        self.car.set_velocity(0, 1)
        self.car.tick(200)
        expected = 60 * 0.1 / (drive.math.pi * 0.05)
        self.assertEqual(self.car.status()["setpoint"], [-expected, expected]*2)
        self.car.set_velocity(0, -1)
        self.car.tick(400)
        self.assertStopped()
        self.car.tick(600)
        self.assertEqual({p for p, c in PWM.channels.items() if c.duty}, {40, 2, 21, 16})
        self.car.stop()
        self.assertStopped()
        self.car.tick(650)
        self.assertStopped()
        self.car.deinit()
        self.assertTrue(all(c.closed for c in PWM.channels.values()))
        self.assertFalse(any(p.handler for p in Pin.pins.values()))

    def test_final_arc_stops_only_the_creeping_inner_wheels(self):
        car = drive.Wheels(dict(self.config, diameter=.044, track=.073,
                                feedforward=dict(ks=.05, kv=.003)), "pid")
        self.addCleanup(car.deinit)
        car.tick(0)
        car.set_velocity(.046, -1.5)
        car.tick(100)
        self.assertAlmostEqual(car.status()["setpoint"][1], -3.8, delta=.1)
        car.set_velocity(.046, -1.5, approach=True)
        for now in range(120, 921, 20):
            edges(38, 45, 8)
            edges(14, 9, 4)
            car.tick(now)
        self.assertFalse(car.fault)
        left, right, front_left, front_right = car.status()["setpoint"]
        self.assertAlmostEqual(left, 43.73, delta=.1)
        self.assertEqual((right, front_left, front_right), (0, left, 0))
        self.assertEqual(car.status()["pwm"][1::2], [0, 0])
        car.stop()
        car.set_velocity(.046, 1.5, approach=True)
        car.tick(1020)
        self.assertEqual(car.status()["setpoint"], [0, 20, 0, 20])
        car.stop()
        car.set_velocity(.008, 0, approach=True)
        car.tick(1120)
        self.assertTrue(all(v > 0 for v in car.status()["setpoint"]))

    def test_scaled_velocity_pwm_limit_and_bad_command(self):
        self.start()
        self.car.set_velocity(0.5, 3)
        for now in range(100, 1100, 100):
            edges(38, 45, 2)
            edges(44, 43, -2)
            edges(14, 9, 2)
            edges(7, 4, -2)
            self.car.tick(now)
        left, right = self.car.status()["setpoint"][:2]
        self.assertAlmostEqual(left, 50)
        self.assertAlmostEqual(right, 200)
        self.assertEqual(PWM.channels[1].duty, int(0.65 * 65535))
        with self.assertRaises(ValueError):
            self.car.set_rpm(201, 0)
        self.assertStopped()

    def test_one_missing_encoder_stops_everyone_and_latches(self):
        self.start()
        self.car.set_rpm(100, 100)
        for now in range(100, 900, 100):
            edges(38, 45, 1)
            edges(14, 9, 1)
            edges(7, 4, -1)
            self.car.tick(now)
        self.assertEqual(self.car.status()["fault"], "feedback:RR")
        snapshot = self.car.status()["fault_info"]
        self.assertEqual(snapshot["no_progress_ms"], 700)
        self.assertEqual(snapshot["setpoint"], 100)
        self.assertGreater(snapshot["pwm"], 0)
        self.assertStopped()
        self.car.stop()
        self.assertEqual(self.car.status()["fault_info"], snapshot)
        self.car.set_rpm(100, 100)
        self.car.tick(900)
        self.assertStopped()
        self.assertTrue(self.car.status()["fault"])

    def test_wrong_direction_and_overspeed(self):
        for pulses, reason in ((-5, "reverse:RL"), (350, "overspeed:RL")):
            with self.subTest(reason=reason):
                self.start()
                self.car.set_rpm(100, 100)
                self.car.tick(100)
                for now in (200, 300):
                    edges(38, 45, pulses)
                    self.car.tick(now)
                self.assertEqual(self.car.status()["fault"], reason)
                self.assertStopped()
                self.car.deinit()

    def test_late_tick_and_driver_error(self):
        self.start()
        self.car.set_rpm(100, 100)
        self.car.tick(50)
        self.car.tick(301)
        self.assertEqual(self.car.status()["fault"], "timing")
        self.assertStopped()
        self.car.deinit()
        self.start()
        self.car.set_rpm(100, 100)
        self.car.tick(50)
        with patch.object(PWM.channels[2], "duty_u16", side_effect=OSError):
            with self.assertRaises(OSError):
                self.car.tick(100)
        self.assertStopped()
        self.assertTrue(self.car.status()["fault"])
