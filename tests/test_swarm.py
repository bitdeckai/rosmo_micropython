"""Run from micropython: python -B -m unittest discover -s tests -p test_swarm.py"""
import binascii
import errno
import itertools
import json
import struct
import unittest
from unittest.mock import Mock, patch

from RosMo_Swarm import Swarm, run
from uart2_protocol import GOTO_FORMAT
import rosmo_radio


PEER = ("controller", 5000)
SESSION = "a" * 32
SEQUENCE = itertools.count()


def frame(kind, body):
    data = struct.pack("<2sBBHHI", b"\xaa\x55", 2, kind, len(body), next(SEQUENCE), 0) + body
    return data + struct.pack("<I", binascii.crc32(data))


def pose(x=0, yaw=90, flags=0, vx=.3, vy=.4):
    data = [x, 0, 0, 0, 0, yaw, vx, vy] + [0] * 12
    return frame(1, struct.pack("<20fHBBbB", *data, flags, 72, 0, 0, 0))


def radio(cid, x=1, relative=0):
    return frame(2, struct.pack(GOTO_FORMAT, cid, x, 0, 0, 0, 2, relative))


class SwarmTest(unittest.TestCase):
    def setUp(self):
        self.config = dict(id=1, group=1, port=4210, drive=False, drive_mode="pi")
        self.wheels = Mock()
        self.wheels.status.return_value = {"fault": "", "counts": [1, 2, 3, 4]}
        self.car = Swarm(dict(self.config, drive=True), self.wheels)
        self.car.uart(pose(), 0)
        self.seq = 0

    def send(self, cmd, now=0, peer=PEER, **fields):
        self.seq += 1
        packet = dict(v=1, id=1, session=SESSION, seq=self.seq, cmd=cmd)
        packet.update(fields)
        return self.car.receive(json.dumps(packet).encode(), peer, now)

    def alive(self, now):
        self.car.uart(pose(), now)
        self.assertTrue(self.send("heartbeat", now)["armed"])
        self.car.tick(now)

    def test_discovery_does_not_subscribe_or_take_control(self):
        self.car.mac = "02:00:00:00:00:01"
        packet = dict(v=1, cmd="discover", nonce=SESSION)
        result = self.car.receive(json.dumps(packet).encode(), PEER, 0)
        self.assertEqual((result["id"], result["mac"], result["nonce"]), (1, self.car.mac, SESSION))
        self.assertIsNone(self.car.receive(json.dumps(result).encode(), PEER, 0))
        self.assertIsNone(self.car.owner)
        self.assertFalse(self.car.sequences)
        self.assertFalse(self.car.observers)
        self.assertFalse(self.wheels.method_calls)

    def test_bolt_identity_and_bound_hybrid(self):
        self.car.mac = "02:00:00:00:00:01"
        self.car.uart(frame(3, bytes.fromhex("e7e7e7e7015002")), 0)
        device = self.send("discover", nonce=SESSION)
        self.assertEqual(device["bolt"], "80/2M/E7E7E7E701")
        self.send("arm")
        goal = dict(x=1, y=0, speed=.1)
        self.assertEqual(self.send("radio", bolt="80/2M/E7E7E7E702", **goal)["error"], "bolt_mismatch")
        self.send("radio", bolt=device["bolt"], **goal)
        self.car.uart(radio(42), 10)
        self.assertEqual(self.car.mode, "goto")
        self.assertIsNone(self.car.radio_info(1500))

    def test_radio_commands_feedback_and_watchdog(self):
        self.car.mac = "02:00:00:00:00:01"
        self.car.radio_uart = Mock()
        self.car.radio_uart.write.return_value = 34
        self.car.uart(frame(3, bytes.fromhex("e7e7e7e7015002")), 0)
        boot = int(self.car.boot_id[:8], 16)
        def exchange(command, now, **params):
            self.car.radio_uart.reset_mock()
            for raw in rosmo_radio.commands(42, now, boot, now-1, command, params):
                self.car.uart(frame(4, raw), now)
            chunks = [call.args[0] for call in self.car.radio_uart.write.call_args_list]
            self.assertEqual([len(c) for c in chunks], [34]*3)
            for chunk in chunks:
                self.assertEqual(binascii.crc32(chunk[:-4]), struct.unpack("<I", chunk[-4:])[0])
            return rosmo_radio.unpack_status(b"".join(c[7:-4] for c in chunks), 42, "E7E7E7E701")
        self.assertFalse(exchange("hello", 1)["armed"])
        self.assertTrue(exchange("arm", 20)["armed"])
        self.assertTrue(exchange("heartbeat", 40)["armed"])
        via = [[n*100, 0] for n in range(1, 7)]
        state = exchange("pose", 60, x=.8, y=0, speed=.15, via=via, heading=90, timeout_ms=600000)
        self.assertEqual(state["state"], "goto")
        self.assertEqual(self.car.target[4], via)
        self.car.uart(pose(), 220)
        self.car.tick(340)
        self.assertIsNone(self.car.owner)
        self.assertEqual(self.car.mode, "heartbeat_timeout")
        self.assertTrue(exchange("estop", 350)["estop"])
        self.assertFalse(exchange("reset", 360)["estop"])
        self.car.uart(pose(vx=0, vy=0), 370)
        self.wheels.status.return_value.update(fault="feedback:FR", recovery="roll", reset_ready=True)
        self.car.tick(380)
        self.assertTrue(exchange("hello", 390)["reset_ready"])
        self.wheels.clear_feedback.return_value = True
        self.wheels.status.return_value.update(fault="", recovery=None, reset_ready=False)
        state = exchange("clear_feedback", 400)
        self.assertFalse(state["fault"] or state["armed"] or state["estop"] or state.get("error"))

    def test_feedback_confirmation_rejects_expired_motion_and_other_faults(self):
        self.car.fault = "feedback:FR"
        self.send("estop", 1)
        request = dict(boot_id=self.car.boot_id, stamp=1)
        self.assertEqual(self.send("clear_feedback", 2, **request)["error"], "feedback_not_ready")
        self.car.uart(pose(vx=0, vy=0), 310)
        self.assertEqual(self.send("clear_feedback", 311, **request)["error"], "expired")
        request["stamp"] = 310
        self.car.fault = "reverse:FR"
        self.assertEqual(self.send("clear_feedback", 312, **request)["error"], "feedback_not_ready")
        self.wheels.clear_feedback.assert_not_called()
        self.car.fault = "feedback:FR"
        self.wheels.clear_feedback.return_value = True
        state = self.send("clear_feedback", 313, **request)
        self.assertFalse(state["fault"] or state["armed"])
        self.assertTrue(state["estop"])

    def test_default_monitor_and_subscription(self):
        self.car = Swarm(self.config, self.wheels)
        self.car.uart(pose(yaw=45), 0)
        state = self.send("hello")
        self.assertEqual((state["heading"], state["battery"], state["frame"]), (-45, 72, 1))
        self.assertAlmostEqual(state["speed"], 0.5)
        self.assertFalse(state["enabled"])
        self.assertEqual(self.send("arm")["error"], "disabled")
        self.assertEqual(list(self.car.subscribers(100)), [(PEER, SESSION)])
        self.assertFalse(self.send("hello", 250)["valid"])
        self.assertEqual(list(self.car.subscribers(2250)), [])
        self.assertEqual(self.wheels.method_calls, [])

    def test_encoder_only_telemetry_never_arms(self):
        with self.assertRaises(ValueError):
            Swarm(dict(self.config, drive=True, encoder_only=True))
        self.car = Swarm(dict(self.config, encoder_only=True))
        self.car.encoders = Mock()
        self.car.encoders.counts.return_value = [12, -24, 30, -25]
        self.car.uart(pose(), 0)
        reply = self.send("arm")
        self.assertEqual(reply["error"], "disabled")
        self.assertEqual(reply["drive_mode"], "encoder")
        self.assertEqual(reply["counts"], [12, -24, 30, -25])

    def test_turn_stall_records_wheel_motion_before_stopping(self):
        self.car = Swarm(dict(self.config, drive=True, drive_mode="pose_pi"), self.wheels)
        self.car.encoders = Mock()
        self.car.encoders.counts.return_value = [1, 2, 3, 4]
        self.car.uart(pose(), 0)
        self.send("arm")
        self.send("goto", x=0, y=1, speed=.15, keep_armed=True)
        self.car.tick(0)
        self.car.encoders.counts.return_value = [11, -8, 13, -6]
        for now in range(200, 10001, 200):
            self.alive(now)
            if now < 10000:
                self.assertEqual(self.car.mode, "goto")
        result = self.send("heartbeat", 10000)
        self.assertEqual(result["state"], "stalled")
        self.assertEqual(result["stall"]["phase"], "turn")
        self.assertEqual(result["stall"]["ms"], 10000)
        self.assertEqual(result["stall"]["counts"], [10, -10, 10, -10])
        self.assertEqual(result["stall"]["angle_gain"], 0)
        self.assertIsNone(self.car.target)
        self.wheels.stop.assert_called()

    def test_rotation_across_wrap_counts_even_when_bearing_error_grows(self):
        self.car.uart(pose(yaw=269), 0)
        self.send("arm")
        self.send("goto", x=0, y=1, speed=.15)
        self.car.tick(0)
        for now in range(200, 19001, 200):
            yaw = 269 if now < 9000 else -88
            self.car.uart(pose(yaw=yaw), now)
            self.send("heartbeat", now)
            self.car.tick(now)
            if now < 19000:
                self.assertEqual(self.car.mode, "goto")
        self.assertEqual(self.car.mode, "stalled")
        self.assertEqual(self.car.stall_info["idle_ms"], 10000)

    def test_turn_jitter_does_not_accumulate_as_progress(self):
        self.send("arm")
        self.send("goto", x=0, y=1, speed=.15)
        self.car.tick(0)
        for now in range(200, 10001, 200):
            self.car.uart(pose(yaw=91 if now % 400 else 89), now)
            self.send("heartbeat", now)
            self.car.tick(now)
        self.assertEqual(self.car.mode, "stalled")

    def test_continuous_slow_turn_still_has_total_timeout(self):
        self.send("arm")
        self.send("goto", x=0, y=1, speed=.15, timeout_ms=120000)
        self.car.tick(0)
        for now in range(200, 120001, 200):
            self.car.uart(pose(yaw=90 - now / 2000), now)
            self.send("heartbeat", now)
            self.car.tick(now)
            if now < 120000:
                self.assertEqual(self.car.mode, "goto")
        self.assertEqual(self.car.mode, "goto_timeout")
        self.assertIsNone(self.car.owner)

    def test_pose_radio_turn_wrap_and_settle(self):
        self.send("arm")
        goal = dict(x=1, y=0, speed=.15, heading=-170, via=[])
        for invalid in (True, 181, float("nan")):
            self.assertEqual(self.send("pose", **dict(goal, heading=invalid))["error"], "path")
        self.send("radio_pose", **goal)
        self.car.uart(radio(1, x=.5), 10)
        self.assertIsNone(self.car.target)
        self.car.uart(radio(2), 20)
        self.car.uart(pose(1, yaw=269), 40)
        self.car.tick(40)
        self.assertEqual(self.car.mode, "aligning")
        v, w = self.wheels.set_velocity.call_args.args
        self.assertEqual(v, 0)
        self.assertGreater(w, 0)
        for now in range(60, 361, 20):
            self.car.uart(pose(1, yaw=-80, vx=0 if now >= 160 else .1, vy=0), now)
            self.send("heartbeat", now)
            self.car.tick(now)
            self.assertEqual(self.car.mode, "settling" if now < 360 else "arrived")

    def test_pose_follows_via_and_stops_on_drift(self):
        self.send("arm")
        self.send("pose", x=1, y=0, speed=.15, heading=90, via=[[500, 0]])
        for now, x in ((20, .4), (40, .49)):
            self.car.uart(pose(x), now)
            self.car.tick(now)
            self.assertGreater(self.wheels.set_velocity.call_args.args[0], 0)
        self.car.uart(pose(.98), 60)
        self.car.tick(60)
        self.assertEqual(self.car.mode, "aligning")
        self.car.uart(pose(.94), 80)
        self.car.tick(80)
        self.assertEqual(self.car.mode, "pose_failed")
        self.assertIsNone(self.car.target)

    def test_pose_timeout_includes_radio_wait(self):
        self.send("arm")
        goal = dict(x=1, y=0, speed=.15, heading=0, via=[])
        for invalid in (0, True, 3600001, 1.5):
            self.assertEqual(self.send("pose", timeout_ms=invalid, **goal)["error"], "timeout")
        self.send("radio_pose", timeout_ms=180, **goal)
        self.car.uart(radio(1), 100)
        self.car.tick(180)
        self.assertEqual(self.car.mode, "goto_timeout")
        self.assertIsNone(self.car.owner)

    def test_steering_keeps_forward_motion_across_old_turn_thresholds(self):
        for mode in ("pose_pi", "pwm", "pi", "pid"):
            self.car = Swarm(dict(self.config, drive=True, drive_mode=mode), self.wheels)
            self.car.uart(pose(vx=0, vy=0), 0)
            self.send("arm")
            self.send("goto", x=1, y=0, speed=.15)
            for now, angle in enumerate((30, 33, 50, 75, 45, 31, 15, 10, -35, -60), 1):
                self.car.uart(pose(yaw=90-angle, vx=0, vy=0), now*20)
                self.car.tick(now*20)
                if mode in ("pi", "pid"):
                    linear, angular = self.wheels.set_velocity.call_args.args
                    self.assertGreater(linear, 0)
                    self.assertGreater(angular * angle, 0)
                else:
                    args = self.wheels.navigate_pwm.call_args.args
                    self.assertFalse(args[0])
                    if mode == "pose_pi":
                        self.assertGreater(args[-1], 0)

    def test_pid_approach_only_on_final_forward_arc(self):
        self.car = Swarm(dict(self.config, drive=True, drive_mode="pid"), self.wheels)
        self.car.uart(pose(), 0)
        self.send("arm")
        self.send("goto", x=1, y=0, speed=.15)
        for now, x, yaw, approach in ((20, .8, 140, False), (40, .94, 140, True),
                                      (60, .94, 190, False)):
            self.car.uart(pose(x, yaw), now)
            self.car.tick(now)
            self.assertEqual(self.wheels.set_velocity.call_args.kwargs.get("approach", False), approach)
        self.car.uart(pose(.96), 80)
        self.car.tick(80)
        self.assertEqual(self.car.mode, "arrived")

    def test_pose_pi_steers_continuously_and_reduces_output_at_speed(self):
        self.car = Swarm(dict(self.config, drive=True, drive_mode="pose_pi"), self.wheels)
        self.car.encoders = Mock()
        self.car.encoders.counts.return_value = [15, -16, 14, -17]
        self.car.uart(pose(vx=0, vy=0), 0)
        status = self.send("arm")
        self.assertEqual(status["drive_mode"], "pose_pi")
        self.assertEqual(status["counts"], [15, -16, 14, -17])
        self.send("goto", x=1, y=0, speed=.15)
        for now in range(20, 401, 20):
            self.car.uart(pose(yaw=77 if now % 40 else 79, vx=0, vy=0), now)
            self.send("heartbeat", now)
            self.car.tick(now)
            turn, _, _, duty = self.wheels.navigate_pwm.call_args.args
            self.assertFalse(turn)
            self.assertGreater(duty, 0)
        for now in range(420, 661, 20):
            self.car.uart(pose(vx=.35, vy=0), now)
            self.send("heartbeat", now)
            self.car.tick(now)
        self.assertLess(self.wheels.navigate_pwm.call_args.args[-1], duty)
        self.car.uart(pose(.98), 680)
        self.car.tick(680)
        self.assertEqual(self.car.mode, "arrived")
        self.assertIsNotNone(self.car.owner)

    def test_pwm_requires_arm_rejects_jog_and_stops_on_pose_loss(self):
        self.car = Swarm(dict(self.config, drive=True, drive_mode="pwm"), self.wheels)
        self.car.uart(pose(), 0)
        goal = dict(x=1, y=0, speed=.1)
        self.assertEqual(self.send("goto", **goal)["error"], "disarmed")
        self.assertEqual(self.send("arm")["drive_mode"], "pwm")
        self.assertEqual(self.send("vel", linear=.2, angular=0)["error"], "requires_pi")
        self.assertEqual(self.send("rpm", left=10, right=10)["error"], "requires_pi")
        self.send("goto", **goal)
        self.car.tick(20)
        self.wheels.navigate_pwm.assert_called_once_with(False, 0, 1)
        self.wheels.reset_mock()
        self.car.tick(250)
        self.wheels.stop.assert_called_once()
        self.assertIsNone(self.car.owner)
        self.assertIsNone(self.car.target)

    def test_nonblocking_loop_cadence_and_reply_port(self):
        self.now = 0
        sock, uart, wlan = Mock(), Mock(), Mock()
        wlan.ifconfig.return_value = ("127.0.0.1",)
        uart.read.return_value = None
        hello = dict(v=1, id=1, session=SESSION, seq=1, cmd="hello")
        sock.recvfrom.side_effect = [(json.dumps(hello).encode(), PEER)] + [OSError(errno.EAGAIN)] * 100

        def advance(ms):
            self.now += ms
            if self.now > 100:
                raise KeyboardInterrupt

        with patch("RosMo_Swarm.time", ticks_ms=lambda: self.now, sleep_ms=advance):
            with self.assertRaises(KeyboardInterrupt):
                run(self.car, sock, uart, wlan)
        self.assertEqual([call.args[0] for call in self.wheels.tick.call_args_list],
                         [20, 40, 60, 80, 100])
        self.assertEqual([json.loads(call.args[0])["ms"] for call in sock.sendto.call_args_list],
                         [0, 33, 66, 99])
        self.assertTrue(all(call.args[1] == PEER for call in sock.sendto.call_args_list))

    def test_udp_tx_exhaustion_recovers_without_stopping_control_loop(self):
        sock, uart, wlan = Mock(), Mock(), Mock()
        wlan.ifconfig.return_value = ("127.0.0.1",)
        uart.read.return_value = None
        hello = dict(v=1, id=1, session=SESSION, seq=1, cmd="hello")
        sock.recvfrom.side_effect = [(json.dumps(hello).encode(), PEER)] + [OSError(errno.EAGAIN)] * 400
        sock.sendto.side_effect = [OSError(errno.ENOMEM), OSError(errno.ENOMEM)] + [1] * 10
        self.now = 0

        def advance(ms):
            self.now += ms
            if self.now > 300:
                raise KeyboardInterrupt

        with patch("RosMo_Swarm.time", ticks_ms=lambda: self.now, sleep_ms=advance):
            with self.assertRaises(KeyboardInterrupt):
                run(self.car, sock, uart, wlan)
        self.assertEqual([json.loads(c.args[0])["ms"] for c in sock.sendto.call_args_list],
                         [0, 66, 198, 264, 297])
        self.assertEqual(self.wheels.tick.call_count, 15)

    def test_udp_tx_failure_disarms_even_with_heartbeats(self):
        self.send("arm")
        sock, uart, wlan = Mock(), Mock(), Mock()
        wlan.ifconfig.return_value = ("127.0.0.1",)
        uart.read.side_effect = lambda size: pose()
        self.now = 0

        def receive(size):
            if self.now % 50:
                raise OSError(errno.EAGAIN)
            packet = dict(v=1, id=1, session=SESSION, seq=self.now + 2, cmd="heartbeat")
            return json.dumps(packet).encode(), PEER

        def advance(ms):
            self.now += ms
            if self.now > 301:
                raise KeyboardInterrupt

        sock.recvfrom.side_effect = receive
        sock.sendto.side_effect = OSError(errno.ENOMEM)
        with patch("RosMo_Swarm.time", ticks_ms=lambda: self.now, sleep_ms=advance):
            with self.assertRaises(KeyboardInterrupt):
                run(self.car, sock, uart, wlan)
        self.assertIsNone(self.car.owner)
        self.assertEqual(self.car.mode, "offline")
        self.wheels.stop.assert_called_once()

    def test_packet_rejection_and_reordered_commands(self):
        for raw in (b"\xff", b"[1]", b"{", b"x" * 513):
            self.assertIn("error", self.car.receive(raw, PEER, 0))
        for bad in (dict(seq=True), dict(id=True), dict(v=1.0), dict(session="abc")):
            self.assertIn("error", self.send("arm", **bad))
        self.assertIn("error", self.send("vel", linear=0.2, angular=0))
        previous = self.seq
        self.assertTrue(self.send("arm")["armed"])
        self.assertEqual(self.send("vel", seq=previous, linear=0.2, angular=0)["error"], "stale")
        for bad in (True, None, "1", 0.51, float("nan"), float("inf")):
            self.assertIn("error", self.send("vel", linear=bad, angular=0))
        self.assertIn("error", self.send("rpm", left=201, right=0))
        self.assertIn("error", self.send("goto", x=11, y=0, speed=0.1))
        self.assertIn("error", self.send("radio", x=1, y=0, speed=0))
        self.wheels.set_velocity.assert_not_called()
        self.wheels.set_rpm.assert_not_called()

    def test_group_controller_cannot_block_external_estop(self):
        self.car.controller_ip = PEER[0]
        stranger = ("other", 4001)
        self.assertEqual(self.send("arm", peer=stranger)["error"], "controller_ip")
        self.assertTrue(self.send("arm")["armed"])
        self.assertTrue(self.send("estop", peer=stranger)["estop"])
        self.assertEqual(self.send("reset", peer=stranger)["error"], "controller_ip")
        self.assertFalse(self.send("reset")["estop"])

    def test_five_stations_subscribe_without_eviction(self):
        for i in range(5):
            state = self.send("hello", peer=("pc", 5000+i), now=20)
            self.assertEqual(state["pose_age_ms"], 20)
        self.assertEqual(len(list(self.car.subscribers(21))), 5)

    def test_owner_and_global_stops(self):
        self.send("arm")
        self.send("rpm", left=10, right=-10)
        self.wheels.set_rpm.assert_called_once_with(10, -10)
        stranger = ("controller", 5001)
        self.assertEqual(self.send("arm", peer=stranger)["error"], "busy")
        self.assertFalse(self.send("heartbeat", session="b" * 32)["armed"])
        self.send("stop", peer=stranger)
        self.wheels.stop.assert_called_once()
        self.assertIsNone(self.car.owner)
        self.assertTrue(self.send("estop", peer=stranger)["estop"])
        self.assertIn("error", self.send("arm"))
        self.assertFalse(self.send("reset")["armed"])
        self.assertIn("error", self.send("heartbeat"))
        self.assertTrue(self.send("arm")["armed"])
        self.send("disarm", peer=stranger)
        self.assertIsNone(self.car.owner)

    def test_owner_stop_keeps_only_a_live_session(self):
        self.send("arm")
        self.send("goto", x=1, y=0, speed=.1)
        self.assertTrue(self.send("stop", keep_armed=True)["armed"])
        self.assertIsNone(self.car.target)
        self.wheels.stop.assert_called()
        self.car.uart(pose(), 200)
        self.car.tick(301)
        self.assertIsNone(self.car.owner)
        self.send("arm", 302)
        self.send("stop", 303, peer=("other", 5001), keep_armed=True)
        self.assertIsNone(self.car.owner)

    def test_replayed_heartbeat_and_loop_stall(self):
        self.send("arm")
        self.send("heartbeat", 10)
        self.car.uart(pose(), 200)
        stale = self.send("heartbeat", 250, seq=2)
        self.assertEqual((stale["seq"], stale["error"]), (2, "stale"))
        self.send("rpm", 290, left=120, right=120)
        late = self.send("heartbeat", 310)
        self.assertFalse(late["armed"])
        self.assertEqual(late["state"], "heartbeat_timeout")
        self.wheels.stop.assert_called_once()
        self.send("arm", 320)
        self.car.uart(pose(), 700)
        self.assertFalse(self.send("heartbeat", 700)["armed"])

    def test_manual_expiry_independent_of_heartbeat(self):
        self.send("arm")
        self.send("vel", linear=0.2, angular=0)
        self.alive(200)
        self.alive(300)
        self.wheels.stop.assert_called_once()
        self.send("rpm", 300, left=100, right=100)
        self.alive(500)
        self.alive(600)
        self.assertEqual(self.wheels.stop.call_count, 2)

    def test_passive_recovery_never_rearms_or_clears_manual_stop(self):
        for manual in (False, True):
            self.assertTrue(self.send("arm", 0)["armed"])
            self.wheels.status.return_value["fault"] = "feedback:FR"
            self.car.tick(20)
            if manual:
                self.send("estop", 30)
            self.wheels.recover_feedback.return_value = True
            self.wheels.status.return_value["fault"] = ""
            self.car.tick(40)
            state = self.send("hello", 41)
            self.assertFalse(state["armed"])
            self.assertFalse(state["fault"])
            self.assertEqual(state["estop"], manual)
            self.assertIsNone(self.car.target)
            self.assertIsNone(self.car.owner)

    def test_uart_timeout_diagnostics_and_fresh_frame_recovery(self):
        data = pose()
        self.car.uart(data, 20)
        self.send("arm", 20)
        state = self.send("hello", 270)
        self.assertEqual(state["pose_issue"], "uart_silent")
        self.assertEqual(state["uart_rx_age_ms"], 250)
        self.assertFalse(state["armed"])
        self.car.uart(frame(3, bytes.fromhex("e7e7e7e7015002")), 280)
        self.assertEqual(self.send("hello", 280)["pose_issue"], "uart_no_pose")
        self.car.uart(data[:-1] + bytes([data[-1] ^ 1]), 290)
        self.assertEqual(self.send("hello", 290)["pose_issue"], "uart_decode")
        self.car.uart(data, 300)
        self.assertEqual(self.send("hello", 300)["pose_issue"], "uart_repeat")
        self.car.uart(pose(), 320)
        state = self.send("hello", 320)
        self.assertTrue(state["valid"])
        self.assertFalse(state["armed"])
        self.assertNotIn("pose_issue", state)

    def test_telemetry_and_feedback_interlocks(self):
        self.send("arm")
        self.car.uart(pose(flags=0x20), 10)
        self.assertEqual(self.send("hello", 10)["pose_issue"], "supervisor:0020")
        self.assertFalse(self.send("hello", 10)["valid"])
        self.assertIsNone(self.car.owner)
        data = pose()
        self.car.uart(data, 20)
        self.send("arm", 20)
        self.car.uart(data, 220)
        self.car.uart(pose(), 270)
        self.assertIsNone(self.car.owner)
        self.send("arm", 270)
        self.wheels.status.return_value["fault"] = "feedback:RL"
        self.car.tick(290)
        state = self.send("hello", 290)
        self.assertEqual(state["fault"], "feedback:RL")
        self.assertTrue(state["estop"])
        self.assertEqual(state["counts"], [1, 2, 3, 4])
        self.assertEqual(self.send("reset", 300)["error"], "fault")

    def test_radio_window_one_shot_dedup_and_steering(self):
        self.car.uart(radio(1), 0)
        self.send("arm")
        self.car.uart(radio(2), 0)
        self.assertIsNone(self.car.target)
        self.send("radio", speed=0.2, x=1, y=0)
        self.car.uart(radio(1) + radio(2) + radio(3, 2) + radio(4, relative=1), 0)
        self.assertIsNone(self.car.target)
        self.car.uart(pose(yaw=0) + radio(5), 20)
        self.assertIsNone(self.car.window)
        self.car.tick(20)
        self.wheels.set_velocity.assert_called_with(0, 1.5)
        self.alive(40)
        self.wheels.set_velocity.assert_called_with(0.2, 0)
        self.car.uart(pose(0.97), 60)
        self.car.tick(60)
        self.assertEqual(self.car.mode, "arrived")
        self.send("radio", 60, speed=0.2, x=1, y=0)
        self.car.uart(radio(5), 80)
        self.assertIsNone(self.car.target)
        for now in range(200, 3100, 200):
            self.alive(now)
        self.car.uart(radio(6), 3060)
        self.assertIsNone(self.car.target)
        self.assertEqual(self.car.mode, "radio_timeout")
        self.send("radio", 3060, speed=0.2, x=1, y=0)
        self.car.uart(radio(7), 3360)
        self.assertIsNone(self.car.owner)
        self.assertIsNone(self.car.target)

    def test_navigation_stall_and_deadline(self):
        self.send("arm")
        self.send("goto", x=1, y=0, speed=0.15)
        self.car.tick(0)
        for now in range(200, 10001, 200):
            self.send("goto", now, x=1, y=0, speed=0.15)
            self.alive(now)
        self.assertEqual(self.car.mode, "stalled")
        self.send("arm", 10000)
        self.send("goto", 10000, x=9, y=0, speed=0.2)
        for now in range(10200, 610001, 200):
            self.car.uart(pose((now - 10000) * 0.00001), now)
            self.send("heartbeat", now)
            self.car.tick(now)
            if now < 610000:
                self.assertEqual(self.car.mode, "goto")
        self.assertEqual(self.car.mode, "goto_timeout")
        self.assertIsNone(self.car.owner)
