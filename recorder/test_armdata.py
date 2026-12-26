"""Synthetic PiPER CAN fixtures. All CSVs are in memory. Run python -B -m unittest test_armdata."""
import csv
from contextlib import nullcontext
import io
import json
import math
from pathlib import Path
import struct
import unittest
from unittest.mock import patch

import armdata


def frame(cid, payload, t=90, side="left"):
    return side, t, 1700000000000000000 + t, hex(cid), payload.hex()


def complete(side):
    frames = [frame(0x2A1, bytes.fromhex("0100010000000000"), side=side),
              frame(0x2A8, struct.pack(">ihBB", 45000, -250, 0xC0, 0), side=side)]
    for i, pair in enumerate(((100000, -200000), (350000, 0), (0, 90000),
                              (10000, 20000), (-30000, 40000), (-50000, 60000))):
        frames.append(frame(0x2A2+i, struct.pack(">ii", *pair), 90+i, side))
    for j in range(6):
        frames.append(frame(0x251+j, struct.pack(">hhi", -314, -1500, -2178), 90+j, side))
        frames.append(frame(0x261+j, struct.pack(">HhbBH", 245, 42, -4, 64, 40000), 90+j, side))
    return frames


def render(frames, ticks):
    files = {}
    src = files["raw_can.csv"] = io.StringIO()
    writer = csv.writer(src)
    writer.writerow(("side", "t_ns", "kernel_ns", "can_id", "data_hex"))
    writer.writerows(frames)
    src.seek(0)

    def opened(path, mode="r", **kwargs):
        if mode == "w":
            files[path.name] = io.StringIO()
        return nullcontext(files[path.name])

    with patch.object(Path, "open", opened):
        report = armdata.export(Path("synthetic"), ticks)
    json.dumps(report, allow_nan=False)

    def read(name):
        data = files[name]
        data.seek(0)
        rows = csv.DictReader(data)
        assert len(rows.fieldnames) == len(set(rows.fieldnames))
        return list(rows)

    return read("arms_30hz.csv"), read("commands.csv"), report


class TestArmdata(unittest.TestCase):
    def test_two_arms_si_and_layout(self):
        frames = complete("left") + complete("right")
        frames.append(frame(0x2A5, struct.pack(">ii", -90000, 0), 100, "right"))
        rows, commands, report = render(frames[::-1], [89, 100])
        self.assertEqual(commands, [])
        self.assertEqual(report["complete_feedback_rows"], 1)
        self.assertEqual(rows[0]["left_q1_rad"], "")
        r = rows[1]
        for name, value in {
            "q1_rad": math.radians(10), "q5_rad": math.radians(-50),
            "ee_x_m": .1, "ee_y_m": -.2, "ee_z_m": .35,
            "ee_qx": 0, "ee_qy": 0, "ee_qz": math.sqrt(.5), "ee_qw": math.sqrt(.5),
            "gripper_width_m": .045, "gripper_effort_sdk_Nm": -.25,
            "velocity3_rad_s": -.314, "motor_current4_A": -1.5, "motor_position6_rad": -2.178,
            "torque_est1_Nm": -1.5 * 4.725, "torque_est4_Nm": -1.5 * .7787701152,
            "voltage6_V": 24.5, "motor_temp2_C": -4, "driver_temp3_C": 42,
            "bus_current1_A": 40, "enabled2": 1, "gripper_enabled": 1,
        }.items():
            self.assertAlmostEqual(float(r["left_"+name]), value, msg=name)
        self.assertAlmostEqual(float(r["right_q1_rad"]), -math.pi/2)
        self.assertEqual(r["right_q_t_ns"], "100")
        self.assertEqual(r["right_q_oldest_ns"], "94")
        self.assertEqual(r["left_cmd_q_missing"], "1")
        self.assertEqual(r["left_cmd_q1_rad"], "")

    def test_oldest_part_controls_expiry_and_no_future_samples(self):
        frames = complete("left") + [frame(0x2A5, bytes(8), 100_000_095)]
        rows, _, report = render(frames, [94, 95, 100_000_095, 500_000_091])
        self.assertEqual(rows[0]["left_q_missing"], "1")
        self.assertEqual(rows[0]["left_q1_rad"], "")
        self.assertEqual(rows[1]["left_q_stale"], "0")
        self.assertEqual(rows[2]["left_q_stale"], "1")
        self.assertEqual(rows[2]["left_q1_rad"], "")
        self.assertEqual(rows[2]["left_driver_stale"], "0")
        self.assertEqual(rows[3]["left_driver_stale"], "1")
        self.assertEqual(report["sides"]["left"]["groups"]["q"]["stale"], 2)
        self.assertEqual(report["sides"]["right"]["groups"]["motor"]["missing"], 4)

    def test_commands_are_observed_events_not_feedback(self):
        frames = [frame(0x150, bytes.fromhex("0100000000000000")),
                  frame(0x151, bytes.fromhex("01010A0000000000")),
                  frame(0x159, struct.pack(">ihBB", 90000, 500, 5, 0))]
        frames.extend(frame(0x152+i, struct.pack(">ii", 1000, -1000), 90+i) for i in range(6))
        rows, commands, report = render(frames, [94, 95])
        self.assertEqual(len(commands), 9)
        self.assertEqual(report["command_frames"], 9)
        self.assertEqual(commands[0]["cmd_emergency_stop"], "1")
        self.assertEqual(commands[-1]["cmd_q1_rad"], "")
        self.assertEqual(rows[0]["left_cmd_q1_rad"], "")
        r = rows[-1]
        self.assertEqual(r["left_q1_rad"], "")
        self.assertEqual(r["left_cmd_speed_percent"], "10")
        self.assertAlmostEqual(float(r["left_cmd_q6_rad"]), math.radians(-1))
        self.assertAlmostEqual(float(r["left_cmd_ee_z_m"]), .001)
        self.assertAlmostEqual(float(r["left_cmd_gripper_angle_rad"]), math.pi / 2)
        self.assertEqual(r["left_cmd_gripper_width_m"], "")

    def test_fault_angle_mode_bad_input_and_quaternion_continuity(self):
        frames = complete("left") + [
            frame(0x2A1, bytes.fromhex("0207010201000102"), 101),
            frame(0x2A8, struct.pack(">ihBB", -45000, 33, 64, 1), 101),
            frame(0x2A4, struct.pack(">ii", 0, 179000), 101),
            frame(0x2A4, struct.pack(">ii", 0, -179000), 102),
            frame(0x100, b"other"), frame(0x251, b"bad"), ("bad",),
        ]
        rows, _, report = render(frames, [101, 102])
        self.assertEqual(report["invalid_frames"], 2)
        self.assertEqual(report["other_frames"], 1)
        self.assertEqual(report["sides"]["left"]["arm_error_rows"], 2)
        self.assertEqual(rows[0]["left_err_code"], "258")
        self.assertEqual(rows[0]["left_gripper_width_m"], "")
        self.assertAlmostEqual(float(rows[0]["left_gripper_angle_rad"]), -math.pi / 4)
        self.assertGreater(float(rows[0]["left_ee_qz"]) * float(rows[1]["left_ee_qz"]), 0)

    def test_zero_ticks_and_invalid_clock(self):
        self.assertEqual(render([], [])[0], [])
        with self.assertRaises(ValueError):
            render([], [100, 99])


if __name__ == "__main__":
    unittest.main()
