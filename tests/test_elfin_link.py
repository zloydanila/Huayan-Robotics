"""tune_link: короткие запросы к контроллеру без задержек ОС (TCP_NODELAY, таймер Windows 1 мс)."""
import os
import socket
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from rawshan.hw.arm.elfin_arm import tune_link


class Link(unittest.TestCase):
    def test_nodelay_on_both_sockets(self):
        a, b = socket.socket(), socket.socket()
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        cps = SimpleNamespace(g_clients=[SimpleNamespace(tcp=a, tcp_fast=b)])
        done = tune_link(cps, 0)
        self.assertIn("nodelay:tcp", done)
        self.assertIn("nodelay:tcp_fast", done)
        for s in (a, b):
            self.assertTrue(s.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY))

    def test_can_be_switched_off_and_tolerates_missing_client(self):
        with patch.dict(os.environ, {"RAWSHAN_NO_NET_TUNE": "1"}):
            self.assertEqual(tune_link(SimpleNamespace(), 0), "off")
        self.assertEqual(tune_link(SimpleNamespace(), 0), "none")
        self.assertEqual(tune_link(SimpleNamespace(g_clients=[SimpleNamespace(tcp=None)]), 0), "none")
