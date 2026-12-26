"""Bounded diagnostic queue for the real controller. Only the writer touches disk."""
from datetime import datetime
import json
import os
from pathlib import Path
from queue import Full, Queue
from threading import Thread


class EventLog:
    MAX_BYTES = 2 * 1024 * 1024
    BACKUPS = 2

    def __init__(self, root):
        self.path = Path(root) / "logs" / "real.jsonl"
        self.error = ""
        self._queue = Queue(maxsize=512)
        self._thread = Thread(target=self._run, name="piper-events", daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def emit(self, record):
        try:
            self._queue.put_nowait(dict(record, time=datetime.now().astimezone().isoformat(timespec="milliseconds")))
        except Full:
            self.error = "事件日志队列已满，已丢弃记录"
        except Exception as exc:
            self.error = str(exc)

    def __exit__(self, *args):
        self._queue.put(None)
        self._thread.join()

    def _open(self):
        folder = self.path.parent
        folder.mkdir(mode=0o700, exist_ok=True)
        if folder.is_symlink():
            raise OSError("日志目录不能是符号链接")
        folder.chmod(0o700)
        flags = os.O_WRONLY | os.O_APPEND | os.O_CREAT | getattr(os, "O_NOFOLLOW", 0)
        stream = os.fdopen(os.open(self.path, flags, 0o600), "ab")
        try:
            if hasattr(os, "fchmod"):
                os.fchmod(stream.fileno(), 0o600)
            return stream
        except Exception:
            stream.close()
            raise

    def _rotate(self):
        for i in range(self.BACKUPS, 0, -1):
            source = self.path if i == 1 else Path(f"{self.path}.{i-1}")
            if source.exists():
                source.replace(f"{self.path}.{i}")

    def _run(self):
        stream = None
        while True:
            record = self._queue.get()
            try:
                if record is None:
                    if stream:
                        stream.close()
                    return
                line = (json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n").encode()
                if stream is None:
                    stream = self._open()
                if stream.tell() and stream.tell() + len(line) > self.MAX_BYTES:
                    stream.close()
                    stream = None
                    self._rotate()
                    stream = self._open()
                stream.write(line)
                stream.flush()
            except Exception as exc:
                self.error = f"事件日志写入失败 {exc}"
                if record is None:
                    return
