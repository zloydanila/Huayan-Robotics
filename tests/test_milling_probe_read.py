"""No SDK import or network access. The fake exposes only three operations."""
import io
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import Mock, call, patch

from experiments.milling import probe_read


class ProbeReadTest(unittest.TestCase):
    def setUp(self):
        self.client = Mock(spec_set=["HRIF_Connect", "HRIF_DisConnect", "HRIF_ReadForceData"])
        self.client.HRIF_Connect.return_value = self.client.HRIF_DisConnect.return_value = 0

    def test_explicit_host_only(self):
        with patch.dict("sys.modules", CPS=Mock()) as modules, redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                probe_read.main([])
            modules["CPS"].CPSClient.assert_not_called()
        for address, count in (("", 2), ("192.0.2.1", 1), ("192.0.2.1", 5001)):
            with self.assertRaises(ValueError):
                probe_read.measure(self.client, address, count)
        self.client.HRIF_Connect.assert_not_called()

    def test_read_only_and_timing(self):
        rows = iter([["1"]*6, ["3"]*6])

        def read(box, robot, result):
            result.extend(next(rows))
            return 0

        self.client.HRIF_ReadForceData.side_effect = read
        with patch.object(probe_read.time, "perf_counter", side_effect=[0, 0, .001, .001, .004]), \
                redirect_stdout(io.StringIO()) as out:
            probe_read.measure(self.client, "192.0.2.1", 2)
        self.assertEqual(self.client.method_calls, [
            call.HRIF_Connect(0, "192.0.2.1", 10003), call.HRIF_ReadForceData(0, 0, ["1"]*6),
            call.HRIF_ReadForceData(0, 0, ["3"]*6), call.HRIF_DisConnect(0)])
        report = " ".join(out.getvalue().split())
        self.assertIn("500.0 запросов/с", report)
        self.assertIn("медиана 2.000 P95 3.000", report)
        self.assertIn("Mz 2.00000 1.00000 2.00000 Н·м", report)

    def test_bad_rows_abort_and_disconnect(self):
        for row in ([], ["0"]*7, ["nan"]*6, ["inf"]*6, ["?"]*6):
            def read(box, robot, result):
                result.extend(row)
                return 0
            self.client.HRIF_ReadForceData.side_effect = read
            with self.assertRaises(ValueError):
                probe_read.measure(self.client, "192.0.2.1", 2)
            self.client.HRIF_DisConnect.assert_called_once_with(0)
            self.client.reset_mock()

    def test_abort_without_retry(self):
        self.client.HRIF_Connect.return_value = 39504
        with self.assertRaisesRegex(RuntimeError, "39504"):
            probe_read.measure(self.client, "192.0.2.1", 2)
        self.client.HRIF_ReadForceData.assert_not_called()
        self.client.HRIF_DisConnect.assert_called_once_with(0)
        self.client.HRIF_Connect.return_value = 0
        self.client.HRIF_ReadForceData.return_value = 20007
        with self.assertRaisesRegex(RuntimeError, "20007"):
            probe_read.measure(self.client, "192.0.2.1", 2)
        self.client.HRIF_ReadForceData.assert_called_once()
        self.assertEqual(self.client.HRIF_DisConnect.call_count, 2)
