"""Exercise the actual CPS.py serializer with an in-memory transport."""
import unittest
from unittest.mock import Mock

from rawshan.hw.arm.elfin_arm import CPSClient, ElfinArm, ElfinError, servo_esj_ready


class ServoProtocol(unittest.TestCase):
    def setUp(self):
        arm = self.arm = object.__new__(ElfinArm)
        arm.box_id = arm.rbt_id = 0
        arm.cps = object.__new__(CPSClient)
        self.wire = Mock()
        arm.cps.g_clients = [self.wire]
        self.wire.sendAndRecv.return_value = 0
        arm.servo_start(.01, .05)

    def test_wire_and_restart(self):
        self.arm.servo_push([[0]*6, [0]*5 + [1]])
        self.wire.sendAndRecv.assert_called_with(
            "PushServoEsJ,0,2,0,0.0,0.0,0.0,0.0,0.0,0.0,1,0.0,0.0,0.0,0.0,0.0,1.0,;", [])
        self.arm.servo_push([[-3.123456]*6])
        self.assertTrue(self.wire.sendAndRecv.call_args.args[0].startswith("PushServoEsJ,0,1,2,-3.1235,"))
        self.arm.servo_start(.01, .05)
        self.arm.servo_push([[1]*6]*500)
        fields = self.wire.sendAndRecv.call_args.args[0].split(',')
        self.assertEqual(fields[3:-1:7], list(map(str, range(500))))
        self.assertEqual(len(fields), 3504)

    def test_bad_packet_never_sent(self):
        self.wire.reset_mock()
        for bad in ([], [[0]*5], [[0]*7], [[float('nan')]*6], [[1]*6]*501):
            with self.assertRaises(ElfinError):
                self.arm.servo_push(bad)
        self.wire.sendAndRecv.assert_not_called()

    def test_rejection_does_not_advance_or_retry(self):
        self.wire.reset_mock()
        self.arm.cps.HRIF_GetErrorCodeStr = Mock()
        self.wire.sendAndRecv.return_value = 20007
        with self.assertRaisesRegex(ElfinError, '20007'):
            self.arm.servo_push([[1]*6])
        self.assertEqual(self.arm._servo_sent, 0)
        self.assertEqual(self.wire.sendAndRecv.call_count, 1)

    def test_recheck_requires_consistent_counters(self):
        def status(_box, _robot, result):
            result.extend(next(replies))
            return 0
        replies = iter([["0", "0", "0"], ["0", "0", "1"], ["0"]])
        self.arm.cps.HRIF_ReadServoEsJState = status
        self.assertTrue(self.arm.servo_can_push(25))
        self.assertTrue(self.arm.servo_count_verified)
        with self.assertRaises(ElfinError):
            self.arm.servo_can_push(12)
        with self.assertRaises(ElfinError):
            self.arm.servo_can_push(12)

    def test_buffer(self):
        self.assertTrue(servo_esj_ready(['0'], 200, 200))
        self.assertFalse(servo_esj_ready(['1'], 200, 200))
        self.assertTrue(servo_esj_ready(['0','200','5000'], 5000, 200))
        self.assertFalse(servo_esj_ready(['0','199','5000'], 5000, 200))
        with self.assertRaises(ElfinError):
            servo_esj_ready(['0','0','100'], 200, 200)
