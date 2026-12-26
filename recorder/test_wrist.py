"""No devices required. SDK calls in startup tests are all mocked."""
import json
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from wrist import _Clock, _Camera, open_pair


class WristTest(unittest.TestCase):
    def test_hardware_jitter_skips_duplicates_and_domain_change(self):
        clock = _Clock()
        def hw(n, ms, arrival):
            return clock.stamp(n, ms, "hardware_clock", arrival, 0)
        first = hw(10, 1000., 5_000_000_000)
        self.assertEqual(first["t_ns"], 5_000_000_000)
        later = hw(12, 1066.7, 5_078_000_000)
        self.assertEqual((later["skipped"], later["t_ns"]), (1, 5_066_700_000))
        repeat = hw(12, 1066.7, 5_090_000_000)
        self.assertEqual((repeat["duplicate"], repeat["t_ns"]), (1, later["t_ns"]))
        reset = hw(1, 0., 5_100_000_000)
        self.assertEqual((reset["skipped"], reset["t_ns"]), (0, 5_100_000_000))
        for domain in ("global_time", "system_time"):
            row = clock.stamp(2, 500_000., domain, 6_000_000_000, 500_007_000_000)
            self.assertEqual(row["t_ns"], 5_993_000_000)

    def test_temporary_timeout_then_owned_image(self):
        pipeline = Mock()
        frames = Mock()
        color = frames.get_color_frame.return_value
        color.get_frame_number.return_value = 101
        color.get_timestamp.return_value = 23.5
        color.get_frame_timestamp_domain.return_value = "timestamp_domain.hardware_clock"
        color.supports_frame_metadata.return_value = True
        color.get_frame_metadata.return_value = 23500
        image = np.ones((4, 8, 3), dtype=np.uint8)
        color.get_data.return_value = image
        pipeline.try_wait_for_frames.side_effect = [(False, None), (True, frames)]
        src = _Camera(Mock(), pipeline)
        self.assertIsNone(src.read())
        result, meta = src.read()
        pipeline.try_wait_for_frames.assert_called_with(500)
        image[:] = 0
        self.assertTrue(result.all())
        self.assertEqual(meta["domain"], "hardware_clock")
        self.assertEqual(meta["sensor_us"], 23500)
        json.dumps(meta, allow_nan=False)

    def test_simulation_needs_no_sdk(self):
        with patch.dict(sys.modules, {"pyrealsense2": None}):
            with open_pair({}, simulate=True) as (streams, meta):
                json.dumps(meta)
                self.assertEqual(set(streams), {"left", "right"})
                for src in streams.values():
                    img, row = src.read()
                    self.assertEqual(img.shape, (480, 848, 3))
                    self.assertEqual(img.dtype, np.uint8)
                    self.assertEqual(row["domain"], "simulated")
                    self.assertLessEqual(row["t_ns"], row["arrival_ns"])
                    _, second = src.read()
                    self.assertGreater(second["frame_no"], row["frame_no"])
                    self.assertAlmostEqual((second["t_ns"] - row["t_ns"]) * 30 / 1e9,
                                           second["frame_no"] - row["frame_no"])

    def test_reject_ambiguous_serials_before_import(self):
        with patch.dict(sys.modules, {"pyrealsense2": None}):
            for serials in ({"left": "1", "right": "1"}, {"left": "1"}, {}):
                with self.assertRaises(ValueError), open_pair(serials):
                    self.fail("Invalid camera pair was accepted")

    def test_fallback_closes_first_pipeline_and_preserves_30hz(self):
        rs = Mock()
        configs, pipes = [], []
        for serial, width, available in (("L", 848, True), ("R", 848, False),
                                         ("L", 640, True), ("R", 640, True)):
            cfg, pipe = Mock(), Mock()
            configs.append(cfg)
            pipes.append(pipe)
            cfg.can_resolve.return_value = available
            profile = pipe.start.return_value
            profile.get_device.return_value.get_info.return_value = serial
            video = profile.get_stream.return_value.as_video_stream_profile.return_value
            video.width.return_value, video.height.return_value = width, 480
            video.format.return_value, video.fps.return_value = rs.format.bgr8, 30
            video.get_intrinsics.return_value = SimpleNamespace(
                width=width, height=480, fx=500., fy=500., ppx=320., ppy=240.,
                model="none", coeffs=[0.] * 5)
        rs.config.side_effect, rs.pipeline.side_effect = configs, pipes
        devices = {s: {"name": "D405", "serial": s} for s in ("L", "R")}
        with patch.dict(sys.modules, {"pyrealsense2": rs}), patch("wrist._devices", return_value=devices):
            with self.assertWarnsRegex(RuntimeWarning, "640x480"):
                with open_pair({"left": "L", "right": "R"}) as (_, meta):
                    pipes[0].stop.assert_called_once()
                    pipes[1].start.assert_not_called()
                    for side in ("left", "right"):
                        self.assertEqual((meta[side]["width"], meta[side]["fps"]), (640, 30))
                    json.dumps(meta)
        for i, config in enumerate(configs):
            config.enable_device.assert_called_once_with("LR"[i % 2])
            config.enable_stream.assert_called_once_with(
                rs.stream.color, 848 if i < 2 else 640, 480, rs.format.bgr8, 30)
        for pipe in pipes[2:]:
            pipe.stop.assert_called_once()
