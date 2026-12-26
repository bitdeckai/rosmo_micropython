import json
import os
import tempfile
import unittest
from unittest.mock import Mock, patch

import rosmo_wifi as wifi


class WifiTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(folder.name)

    def test_web_fragmented_body_and_failed_replacement(self):
        pair = ["教室 A&B", "test = +% &"]
        body = json.dumps(pair, ensure_ascii=False).encode()
        header = (b"POST /join HTTP/1.1\r\nContent-Type: application/json\r\n"
                  b"Content-Length: %d\r\n\r\n" % len(body))
        server, conn = Mock(), Mock()
        server.accept.return_value = conn, None
        conn.recv.side_effect = [header[:15], header[15:] + body[:3], body[3:]]
        with patch.object(wifi, "join", return_value="192.168.1.15"):
            self.assertEqual(wifi.web(server, None, [], "rosmo_42D8"), "192.168.1.15")
        self.assertEqual(wifi.profiles(), [pair])
        with patch.object(wifi, "join", return_value=None), self.assertRaises(ValueError):
            wifi.provision(None, [pair[0], "wrong-test"], wifi.profiles())
        self.assertEqual(wifi.profiles(), [pair])

    def test_ap_closes_before_return(self):
        net, ap, server = Mock(), Mock(), Mock()
        net.WLAN.return_value = ap
        ap.ifconfig.return_value = ("192.168.4.1",)
        with patch.dict("sys.modules", network=net), patch.object(wifi.socket, "socket", return_value=server), \
                patch.object(wifi, "select") as io, \
                patch.object(wifi, "time"), patch.object(wifi, "web", return_value="192.168.1.15"):
            io.select.return_value = ([server], [], [])
            wifi.setup(None, "rosmo_42D8", "7C:DF:A1:E0:42:D8")
        ap.active.assert_called_with(False)
        server.close.assert_called_once()

    def test_newest_five_unique_networks(self):
        with patch.object(wifi, "join", return_value="192.168.1.15"):
            for name in ("a", "b", "c", "d", "e", "f", "c"):
                wifi.provision(None, [name, ""], wifi.profiles())
        self.assertEqual([p[0] for p in wifi.profiles()], list("cfedb"))
