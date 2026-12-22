"""Run from micropython: python -B -m unittest discover -s tests"""
import binascii
import struct
import unittest
from unittest.mock import Mock, patch

import RosMo_Navigation as nav
from uart2_protocol import GOTO_FORMAT


def frame(kind, body):
    packet = struct.pack("<2sBBHHI", b"\xaa\x55", 2, kind, len(body), 1, 100) + body
    return packet + struct.pack("<I", binascii.crc32(packet))


def pose(x, y, yaw, flags=513):
    fields = [x, y, 0.044, 0, 0, yaw] + [0] * 14
    return frame(1, struct.pack("<20fHBBbB", *fields, flags, 90, 0, 0, 0))


class NavigationTest(unittest.TestCase):
    def setUp(self):
        self.now = 0
        clock = patch.object(nav, "time", ticks_ms=lambda: self.now, ticks_diff=lambda a, b: a-b)
        clock.start()
        self.addCleanup(clock.stop)
        self.car = Mock()
        self.nav = nav.Navigation(self.car)

    def feed(self, data):
        self.nav.tick(Mock(read=Mock(return_value=data)))

    @patch.object(nav, "DRIVE_ENABLED", False)
    def test_radio_preview_and_duplicate(self):
        target = frame(2, struct.pack(GOTO_FORMAT, 42, 2, 1, 0, 0, 2, 0))
        self.feed(pose(0.024, 0.041, 167.32) + target[:8])
        self.feed(target[8:])
        self.assertIn("Radio -> (2.000, 1.000)", self.nav.status())
        self.assertIn("Right", self.nav.status())
        self.assertEqual([c[0] for c in self.car.method_calls], ["stop"])
        self.nav.stop("Stopped")
        self.feed(target)
        self.assertIsNone(self.nav.target)

    @patch.object(nav, "DRIVE_ENABLED", True)
    def test_drive_and_arrive(self):
        self.feed(pose(0, 0, 167))
        self.assertTrue(self.nav.goto("Wi-Fi", 2, 1))
        self.feed(pose(0, 0, 167))
        self.car.turn_right.assert_called_once()
        self.feed(pose(0, 0, 116.56))
        self.car.forward.assert_called_once()
        self.feed(pose(1.96, 1, -170))
        self.assertEqual(self.nav.state, "Arrived")
        self.assertEqual(self.car.method_calls[-1][0], "stop")

    @patch.object(nav, "DRIVE_ENABLED", True)
    def test_turn_progress_then_stalled_forward(self):
        self.feed(pose(0, 0, 160))
        self.nav.goto("Radio", 1, 0)
        for self.now in range(0, 6001, 200):
            self.feed(pose(0, 0, 160 - self.now / 100))
        self.assertIn("Forward", self.nav.state)
        for self.now in range(6200, 11001, 200):
            self.feed(pose(0, 0, 100))
        self.assertIn("no progress (forward)", self.nav.state)
        self.assertEqual(self.car.method_calls[-1][0], "stop")

    @patch.object(nav, "DRIVE_ENABLED", True)
    def test_turn_oscillation_does_not_reset_timeout(self):
        self.feed(pose(0, 0, 135))
        self.nav.goto("Radio", 1, 0)
        for self.now in range(0, 5001, 200):
            self.feed(pose(0, 0, 135 if self.now % 400 else 45))
        self.assertIn("no progress (turning)", self.nav.state)
        self.assertEqual(self.car.method_calls[-1][0], "stop")

    def test_timeout_and_fault_cancel(self):
        self.assertFalse(self.nav.goto("Wi-Fi", 2, 1))
        self.feed(pose(0, 0, 90))
        self.nav.goto("Wi-Fi", 2, 1)
        self.now = 251
        self.feed(None)
        self.assertIsNone(self.nav.target)
        self.feed(pose(0, 0, 90))
        self.nav.goto("Wi-Fi", 2, 1)
        self.feed(pose(0, 0, 90, 2560))
        self.assertIsNone(self.nav.target)
        self.assertFalse(self.nav.ready(self.now))
