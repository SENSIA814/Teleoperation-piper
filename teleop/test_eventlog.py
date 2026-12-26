from datetime import datetime
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from eventlog import EventLog


class EventLogTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_exit_flushes_and_appends(self):
        for i in (1, 2):
            with EventLog(self.root) as log:
                log.emit({"event": "暂停", "i": i})
            self.assertEqual(log.error, "")
        path = self.root / "logs" / "real.jsonl"
        rows = [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines()]
        self.assertEqual([r["i"] for r in rows], [1, 2])
        self.assertEqual(rows[0]["event"], "暂停")
        self.assertIsNotNone(datetime.fromisoformat(rows[0]["time"]).utcoffset())
        if os.name == "posix":
            self.assertEqual(path.stat().st_mode & 0o777, 0o600)
            self.assertEqual(path.parent.stat().st_mode & 0o777, 0o700)

    def test_limited_backups(self):
        with EventLog(self.root) as log:
            log.MAX_BYTES = 64
            for i in range(8):
                log.emit({"event": "x" * 16, "i": i})
        paths = sorted(log.path.parent.iterdir())
        self.assertEqual([json.loads(p.read_text())["i"] for p in paths], [7, 6, 5])

    def test_io_error_does_not_escape(self):
        (self.root / "logs").touch()
        with EventLog(self.root) as log:
            log.emit({"event": "begin"})
        self.assertTrue(log.error)

    def test_bad_record_does_not_stop_writer(self):
        with EventLog(self.root) as log:
            log.emit({"invalid": float("nan")})
            log.emit({"event": "end"})
        self.assertTrue(log.error)
        self.assertEqual(json.loads(log.path.read_text())["event"], "end")
