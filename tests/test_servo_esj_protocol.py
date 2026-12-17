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

    def test_ik_channel_is_local_and_does_not_redirect_requests(self):
        self.wire.reset_mock()
        self.wire.fast_port, self.wire.clientPort = 10004, 10003
        self.wire.fast_cmd_list = ["ReadCurFSM"]
        self.assertEqual(self.arm.ik_channel(), "standard")
        self.wire.fast_cmd_list.append("PCS2ACS")
        self.assertEqual(self.arm.ik_channel(), "fast")
        self.wire.fast_cmd_list = []
        self.assertEqual(self.arm.ik_channel(), "unknown")
        self.wire.clientPort = 10004
        self.assertEqual(self.arm.ik_channel(), "fast")
        self.assertEqual(self.wire.mock_calls, [])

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
        self.assertFalse(servo_esj_ready(['0','0','100'], 200, 200))   # пачка ещё не учтена -- ждать
        with self.assertRaises(ElfinError):
            servo_esj_ready(['0','0','300'], 200, 200)                   # принято больше отправленного

    def test_lagging_count_waits_then_catches_up_or_stops(self):
        from unittest.mock import patch
        from rawshan.hw.arm import elfin_arm as E
        self.arm.servo_prepare()
        self.arm.servo_push([[0]*6]*100)
        replies = iter([["0", "0", "75"], ["0", "0", "100"], ["0", "0", "75"], ["0", "0", "75"]])

        def status(_box, _robot, result):
            result.extend(next(replies))
            return 0
        self.arm.cps.HRIF_ReadServoEsJState = status
        self.assertFalse(self.arm.servo_can_push(25))       # 75 из 100: подождать, не слать
        self.assertTrue(self.arm.servo_can_push(25))        # догнал
        clock = iter([10.0, 10.7])
        with patch.object(E.time, "monotonic", lambda: next(clock)):
            self.assertFalse(self.arm.servo_can_push(25))
            with self.assertRaisesRegex(ElfinError, "не учёл пачку"):
                self.arm.servo_can_push(25)

    def test_prefill_before_start_on_the_wire(self):
        state = ["0", "0", "0"]

        def reply(cmd, result):
            if cmd.startswith("ReadServoEsJState"):
                result.extend(state)
            return 0

        self.wire.reset_mock()
        self.wire.sendAndRecv.side_effect = reply
        self.arm.servo_prepare()
        with self.assertRaises(ElfinError):
            self.arm.servo_begin(.01, .05)
        self.assertTrue(self.arm.servo_can_push(2))
        self.arm.servo_push([[0]*6, [1]*6])
        self.arm.servo_begin(.01, .05)
        with self.assertRaises(ElfinError):
            self.arm.servo_begin(.01, .05)
        state[:] = ["0", "1", "2"]
        self.assertTrue(self.arm.servo_can_push(1))
        self.arm.servo_push([[2]*6])
        cmds = [call.args[0] for call in self.wire.sendAndRecv.call_args_list]
        self.assertEqual([cmd.split(",")[0] for cmd in cmds], [
            "InitServoEsJ", "ReadServoEsJState", "ReadServoEsJState", "PushServoEsJ",
            "StartServoEsJ", "ReadServoEsJState", "PushServoEsJ"])
        self.assertEqual(cmds[4], "StartServoEsJ,0,0.01,0.05,;")
        self.assertTrue(cmds[6].startswith("PushServoEsJ,0,1,2,"))
        self.arm.stop()
        self.wire.reset_mock()
        with self.assertRaises(ElfinError):
            self.arm.servo_push([[1]*6])
        self.wire.sendAndRecv.assert_not_called()

    def test_rejected_prefill_never_starts(self):
        self.arm.cps.HRIF_GetErrorCodeStr = Mock()
        for code in (40072, 20007):
            self.wire.sendAndRecv.return_value = 0
            self.arm.servo_prepare()
            self.wire.reset_mock()
            self.wire.sendAndRecv.return_value = code
            with self.assertRaisesRegex(ElfinError, str(code)):
                self.arm.servo_push([[1]*6])
            with self.assertRaises(ElfinError):
                self.arm.servo_begin(.01, .05)
            self.assertEqual(self.arm._servo_sent, 0)
            self.assertEqual(self.wire.sendAndRecv.call_count, 1)

    def test_invalid_start_and_faulted_start_cannot_replay(self):
        self.arm.servo_prepare()
        self.arm.servo_push([[1]*6])
        self.wire.reset_mock()
        for dt, look in [(0, .05), (.01, float("nan")), (2, .05), (.01, -1)]:
            with self.assertRaises(ElfinError):
                self.arm.servo_begin(dt, look)
        self.wire.sendAndRecv.assert_not_called()
        self.arm.cps.HRIF_GetErrorCodeStr = Mock()
        self.wire.sendAndRecv.return_value = 20018
        with self.assertRaisesRegex(ElfinError, "20018"):
            self.arm.servo_begin(.01, .05)
        with self.assertRaises(ElfinError):
            self.arm.servo_begin(.01, .05)
        self.assertEqual(self.wire.sendAndRecv.call_count, 1)

    def test_busy_replies_cannot_hide_counter_changes(self):
        self.arm.servo_push([[0]*6, [1]*6])
        replies = iter([["1", "1", "2"], ["1"], ["1", "0", "2"], ["1", "1", "3"]])

        def status(_box, _robot, result):
            result.extend(next(replies))
            return 0

        self.arm.cps.HRIF_ReadServoEsJState = status
        self.assertFalse(self.arm.servo_can_push())
        self.assertTrue(self.arm.servo_count_verified)
        for _ in range(3):
            with self.assertRaises(ElfinError):
                self.arm.servo_can_push()

    def test_bad_status_does_not_wait_forever_or_authorize_packets(self):
        for state in ([], ["0", "0"], ["1", "0"], ["2"], ["NaN"], ["0", 0.1, 0],
                      ["0", "1", "0"], ["0", "0", "0", "1"], ["-1"]):
            with self.subTest(state=state), self.assertRaises(ElfinError):
                servo_esj_ready(state, 0, 25)
        with self.assertRaises(ElfinError):
            servo_esj_ready(["1", "0", "5001"], 5001, 25)

    def test_indices_continue_after_five_thousand_points(self):
        for start in range(0, 5500, 500):
            state = ["0", str(max(0, start-4500)), str(start)]
            self.assertTrue(servo_esj_ready(state, start, 500))
            self.arm.servo_push([[0]*6]*500)
            fields = self.wire.sendAndRecv.call_args.args[0].split(',')
            self.assertEqual(fields[3:-1:7], list(map(str, range(start, start+500))))

    def test_counters_continue_after_init(self):
        """2026-12-15 on the robot: after a finished chunk, GrpStop and InitServoEsJ the controller still reported
        33/33 (then 299/299). The next chunk counts from there instead of stopping with «отправлено 0»."""
        state = ["0", "299", "299"]

        def reply(cmd, result):
            if cmd.startswith("ReadServoEsJState"):
                result.extend(state)
            return 0

        self.wire.reset_mock()
        self.wire.sendAndRecv.side_effect = reply
        self.arm.servo_prepare()
        self.assertTrue(self.arm.servo_can_push(2))
        self.assertEqual(self.arm.servo_state_before, ["0", "0", "0"])      # от начала участка
        self.arm.servo_push([[0]*6, [1]*6])
        self.assertTrue(self.wire.sendAndRecv.call_args.args[0].startswith("PushServoEsJ,0,2,299,"))
        self.arm.servo_begin(.01, .05)
        state[:] = ["0", "300", "301"]
        self.assertTrue(self.arm.servo_can_push(1))
        self.assertEqual(self.arm.servo_state_before, ["0", "1", "2"])
        self.arm.servo_push([[2]*6])
        self.assertTrue(self.wire.sendAndRecv.call_args.args[0].startswith("PushServoEsJ,0,1,301,"))
        state[:] = ["0", "300", "306"]                                         # счётчик убежал -- стоп
        with self.assertRaisesRegex(ElfinError, "отправлено 3"):
            self.arm.servo_can_push(1)

    def test_busy_buffer_after_init_is_refused(self):
        def reply(cmd, result):
            if cmd.startswith("ReadServoEsJState"):
                result.extend(["0", "30", "33"])
            return 0
        self.wire.sendAndRecv.side_effect = reply
        with self.assertRaisesRegex(ElfinError, "буфер не пуст"):
            self.arm.servo_prepare()

    def test_late_reset_after_init(self):
        """2026-12-15: right after Init 5/5, then 0/0 -- «индекс 0, принято 0, отправлено 0 (с начала сеанса 5)»."""
        replies = iter([["0", "5", "5"], ["0", "0", "0"]])
        state = ["0", "0", "0"]

        def reply(cmd, result):
            if cmd.startswith("ReadServoEsJState"):
                result.extend(next(replies, state))
            return 0
        self.wire.sendAndRecv.side_effect = reply
        self.arm.servo_prepare()
        self.assertEqual(self.arm._servo_base, 0)
        self.arm.servo_push([[0]*6])
        self.assertTrue(self.wire.sendAndRecv.call_args.args[0].startswith("PushServoEsJ,0,1,0,"))

    def test_reset_after_settle_before_first_push(self):
        replies = iter([["0", "7", "7"]] * 4 + [["0", "0", "0"]])

        def reply(cmd, result):
            if cmd.startswith("ReadServoEsJState"):
                result.extend(next(replies, ["0", "0", "0"]))
            return 0
        self.wire.sendAndRecv.side_effect = reply
        self.arm.servo_prepare()
        self.assertEqual(self.arm._servo_base, 7)
        self.assertTrue(self.arm.servo_can_push(1))          # сброс пришёл позже -- считаем от 0
        self.assertEqual(self.arm._servo_base, 0)
        self.arm.servo_push([[0]*6])
        self.assertTrue(self.wire.sendAndRecv.call_args.args[0].startswith("PushServoEsJ,0,1,0,"))
