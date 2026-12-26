import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from alignment import export


class AlignmentTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def write(self, side, frames):
        with (self.root / f"{side}_frames.csv").open("w", newline="") as dst:
            w = csv.writer(dst)
            w.writerow("index,t_ns,arrival_ns,device_ms,domain,frame_no,skipped,duplicate".split(","))
            for i, (t, number, skip, dup) in enumerate(frames):
                w.writerow([i, t, t + 50_000_000, 123., "device", number, skip, dup])

    def rows(self):
        with (self.root / "alignment_30hz.csv").open(newline="") as src:
            return list(csv.DictReader(src))

    def test_drift_drop_duplicate_and_signed_skew(self):
        t = 11_111_111_111_111_111
        ticks = [t + i * 1_000_000_000 // 30 for i in range(4)]
        self.write("left", [(t, 80, 0, 0), (ticks[1], 81, 0, 0),
                            (ticks[1], 81, 0, 1), (ticks[3], 83, 1, 0)])
        self.write("right", [(v + d, 51 + i, 0, 0) for i, (v, d) in
                             enumerate(zip(ticks, (1_000_000, -2_000_000, 0, 4_000_000)))])
        report = export(self.root, ticks)
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["paired_ticks"], 3)
        self.assertEqual(report["pair_abs_ms"], {"p50": 2., "p95": 3.8, "max": 4.})
        left = report["left"]
        self.assertEqual((left["skipped"], left["duplicates"], left["missing_ticks"]), (1, 1, 1))
        self.assertAlmostEqual(left["fps"], 20.)
        self.assertAlmostEqual(left["max_gap_ms"], 66.666667)
        rows = self.rows()
        self.assertEqual(rows[1]["left_index"], "1")
        self.assertEqual(rows[1]["right_minus_left_ms"], "-2.0")
        self.assertEqual(rows[2]["left_missing"], "1")
        self.assertEqual(rows[2]["left_index"], "")
        self.assertEqual(rows[2]["right_minus_left_ms"], "")
        self.assertEqual(rows[3]["left_frame_no"], "83")

    def test_half_period_cutoff_and_empty_camera(self):
        self.write("left", [(50_000_000, 77, 0, 0)])
        self.write("right", [])
        report = export(self.root, [33_333_333, 66_666_666])
        rows = self.rows()
        self.assertEqual([r["left_index"] for r in rows], ["", "0"])
        self.assertEqual(rows[1]["left_dt_ms"], "-16.666666")
        self.assertEqual(report["right"]["missing_ticks"], 2)
        self.assertIsNone(report["left"]["fps"])
        self.assertIsNone(report["pair_abs_ms"]["max"])

    def test_out_of_order_repeated_tick_and_duplicate_quality(self):
        self.write("left", [(40_000_000, 3, 0, 1), (7_000_000, 2, 0, 0)])
        self.write("right", [(8_000_000, 9, 0, 0), (41_000_000, 10, 0, 0)])
        report = export(self.root, [7_000_000, 7_000_000, 40_000_000])
        rows = self.rows()
        self.assertEqual([r["left_index"] for r in rows], ["1", "1", "0"])
        self.assertEqual(rows[1]["left_reused"], "1")
        self.assertEqual(rows[2]["left_duplicate"], "1")
        self.assertEqual(report["fresh_paired_ticks"], 1)
        self.assertEqual(report["paired_ticks"], 3)
        self.assertEqual(export(self.root, [])["ticks"], 0)
        self.assertEqual(self.rows(), [])
