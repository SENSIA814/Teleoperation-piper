"""No devices. Front-end safety and failure handling."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from queue import Queue
from unittest.mock import Mock

import armdata
import native
from record import Episode, SIDES, health, parse
from episode_output import recording_directory, snapshot


class EpisodeTest(unittest.TestCase):
    def test_explicit_path_no_reuse(self):
        for args in ([],["--output","."],["--output",""]):
            with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                parse(args)

    def test_retry_publishes_only_on_success(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as d:
            target = Path(d)/"insert_001"
            target.mkdir()
            labels = target/"labels.json"
            labels.write_text(json.dumps(dict(episode=target.name)))
            (target/"warnings.jsonl").touch()
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(["--output", str(target)])
            a = parse(["--output", str(target), "--overwrite"])
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError, "failed"):
                    with recording_directory(target, a.previous, False) as tmp:
                        (tmp/"left.avi").touch()
                        raise RuntimeError("failed")
                self.assertEqual(snapshot(target, False), a.previous)
                with recording_directory(target, a.previous, False) as tmp:
                    (tmp/"labels.json").write_text(labels.read_text())
                    (tmp/"left.avi").touch()
                    self.assertFalse((target/"left.avi").exists())
                    with self.assertRaises(RuntimeError):
                        with recording_directory(target, a.previous, False):
                            self.fail("second writer")
            self.assertTrue((target/"left.avi").is_file())
            self.assertFalse((target/"warnings.jsonl").exists())

    def test_retry_rejects_unrelated_files_and_real_data_in_simulation(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as d:
            target = Path(d)/"insert_001"
            target.mkdir()
            (target/"labels.json").write_text(json.dumps(dict(episode=target.name)))
            (target/"metadata.json").write_text(json.dumps(dict(simulation=False)))
            with self.assertRaises(ValueError):
                snapshot(target, True)
            link = Path(d)/"link"
            link.symlink_to(target)
            with self.assertRaises(ValueError):
                snapshot(link, False)
            (target/"external.avi").touch()
            with self.assertRaises(ValueError):
                snapshot(target, False)

    def test_retry_does_not_erase_concurrent_edit(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as d:
            target = Path(d)/"insert_001"
            target.mkdir()
            labels = target/"labels.json"
            labels.write_text(json.dumps(dict(episode=target.name)))
            old = snapshot(target, False)
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(RuntimeError):
                    with recording_directory(target, old, False):
                        labels.write_text(json.dumps(dict(episode=target.name, notes="keep")))
            self.assertEqual(json.loads(labels.read_text())["notes"], "keep")

    def test_each_arm_and_camera_has_its_own_timeout(self):
        now=5_000_000_000
        seen={(s,i):now for s in SIDES for i in (*armdata.REQUIRED_IDS,"rgb")}
        self.assertEqual(health(seen,now),{})
        seen["left","rgb"]-=200_000_000
        seen["right",0x2a7]-=150_000_000
        self.assertEqual(set(health(seen,now)),{"left-rgb","right-can"})
        self.assertIn("0x2a7",health(seen,now)["right-can"])

    def test_usb_binding_rejects_wrong_serial_at_same_port(self):
        devices=[dict(path="p",serial="A",node="n1",widths=[640,848]),
                 dict(path="q",serial="C",node="n2",widths=[640])]
        cfg={"left":{"serial":"A"},"right":{"serial":"B","path":"q"}}
        with self.assertRaises(ValueError):
            native.select(devices,cfg)
        devices[1]["serial"]=None
        with self.assertWarns(UserWarning):
            result,w=native.select(devices,cfg)
        self.assertEqual(w,640)
        self.assertEqual(result["right"]["node"],"n2")

    def test_one_missing_frame_warns_continues_and_respects_stop_time(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as d:
            run=Episode(Path(d))
            run.start_ns=100
            source=Mock()
            def read():
                for n in (100,102,103,104):
                    if n==104:
                        run.end_ns=104
                        run.stop.set()
                    yield n, dict(t_ns=n,frame_no=n,skipped=int(n==102),duplicate=0,
                                  arrival_ns=n,domain="simulated")
            source.read.side_effect=read()
            q=Queue()
            with contextlib.redirect_stderr(io.StringIO()):
                run.capture("right",source,q)
            self.assertEqual(run.counts["right-skip"],1)
            self.assertEqual([q.get_nowait()[0] for _ in range(q.qsize())],[100,102,103])
