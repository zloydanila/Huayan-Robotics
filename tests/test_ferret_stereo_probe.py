"""The isolated macOS probe must not select depth or modify the device mode."""
from contextlib import redirect_stdout
import importlib.util
import io
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location(
    "stereo_probe", Path(__file__).resolve().parents[1] / "setup/mac/ferret_stereo.py")
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


class StereoProbeTest(unittest.TestCase):
    def setUp(self):
        self.ob = Mock()
        self.pipe = self.ob.Pipeline.return_value
        devices = self.ob.Context.return_value.query_devices.return_value
        devices.get_count.return_value = 1
        self.dev = devices.get_device_by_index.return_value
        info = self.dev.get_device_info.return_value
        info.get_vid.return_value, info.get_pid.return_value = 0x2bc5, 0x069c
        self.dev.get_current_depth_mode_name.return_value = "In_scene Calibration"
        self.ob.OBSensorType.LEFT_IR_SENSOR = "left"
        self.ob.OBSensorType.RIGHT_IR_SENSOR = "right"
        self.ob.OBFormat.Y8 = "Y8"

    def test_no_switch_or_stream_in_other_mode(self):
        self.dev.get_current_depth_mode_name.return_value = "Close_range_mode Default"
        with redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, "Режим не менялся"):
            probe.capture(self.ob)
        self.dev.set_depth_work_mode.assert_not_called()
        self.pipe.start.assert_not_called()

    def test_missing_right_profile_aborts_before_start(self):
        def profiles(side):
            items = Mock()
            items.get_count.return_value = int(side == "left")
            p = items.get_stream_profile_by_index.return_value.as_video_stream_profile.return_value
            p.get_width.return_value, p.get_height.return_value = 1280, 800
            p.get_fps.return_value, p.get_format.return_value = 20, "Y8"
            return items
        self.pipe.get_stream_profile_list.side_effect = profiles
        with redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, "right"):
            probe.capture(self.ob)
        self.pipe.start.assert_not_called()

    def test_stop_on_frame_error(self):
        with patch.object(probe, "profile", return_value=Mock()), redirect_stdout(io.StringIO()):
            self.pipe.wait_for_frames.side_effect = RuntimeError("no frames")
            with self.assertRaisesRegex(RuntimeError, "no frames"):
                probe.capture(self.ob)
        self.pipe.stop.assert_called_once()

    def test_pairs_must_differ_and_be_nonempty(self):
        pair = self.pipe.wait_for_frames.return_value
        left, right = pair.get_left_ir_frame.return_value, pair.get_right_ir_frame.return_value
        for frame in (left, right):
            frame.get_data_size.return_value = 1280*800
            frame.get_timestamp_us.return_value = 100000
        left.get_data.return_value = bytes([20])*1280*800
        for val, expected in ((20, False), (0, False), (42, True)):
            right.get_data.return_value = bytes([val])*1280*800
            clock = Mock(side_effect=[0]+[0]*15+[1])
            with redirect_stdout(io.StringIO()):
                self.assertEqual(probe.measure(self.pipe, 1, clock), expected)
