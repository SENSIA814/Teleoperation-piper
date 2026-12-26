"""Keep the original episode visible until the new one has passed validation."""
from contextlib import contextmanager
import ctypes
import fcntl
import json
import os
from pathlib import Path
import stat
import sys
import tempfile


FILES = {
    "labels.json", "metadata.json", "report.json", "warnings.jsonl",
    "left.avi", "right.avi", "left_frames.csv", "right_frames.csv",
    "arms_30hz.csv", "alignment_30hz.csv", "raw_can.csv", "commands.csv",
    "labels.tmp", "metadata.tmp", "report.tmp",
}


def snapshot(path, simulate):
    """Identify one flat recording and detect edits while recording a retry."""
    folder = path.lstat()
    if not stat.S_ISDIR(folder.st_mode) or not path.name or path.name in (".", ".."):
        raise ValueError(f"只允许覆盖普通轨迹目录，拒绝文件或符号链接 {path}")
    files = {}
    for child in path.iterdir():
        st = child.lstat()
        if child.name not in FILES or not stat.S_ISREG(st.st_mode):
            raise ValueError(f"目录含其他文件或链接，拒绝覆盖 {child}")
        files[child.name] = (st.st_dev, st.st_ino, st.st_size, st.st_ctime_ns)
    if files:
        if "labels.json" not in files:
            raise ValueError(f"无法识别为本程序的轨迹，拒绝覆盖 {path}")
        labels = json.loads((path / "labels.json").read_text(encoding="utf-8"))
        if not isinstance(labels, dict) or labels.get("episode") != path.name:
            raise ValueError(f"轨迹名称与目录不符，拒绝覆盖 {path}")
        if simulate:
            meta = (json.loads((path / "metadata.json").read_text(encoding="utf-8"))
                    if "metadata.json" in files else {})
            if not isinstance(meta, dict) or meta.get("simulation") is not True:
                raise ValueError("模拟录制不能覆盖真实轨迹或来源不明的轨迹")
    return (folder.st_dev, folder.st_ino), files


def exchange(left, right):
    # Both directories are siblings on the same Ubuntu filesystem. Never
    # delete the current episode first or fall back to a two-rename gap.
    libc = ctypes.CDLL(None, use_errno=True)
    if not hasattr(libc, "renameat2"):
        raise RuntimeError("系统不支持原子交换，原轨迹未替换")
    rename = libc.renameat2
    rename.argtypes = (ctypes.c_int, ctypes.c_char_p, ctypes.c_int,
                       ctypes.c_char_p, ctypes.c_uint)
    rename.restype = ctypes.c_int
    at_fdcwd, rename_exchange = -100, 2
    if rename(at_fdcwd, os.fsencode(left), at_fdcwd, os.fsencode(right), rename_exchange):
        err = ctypes.get_errno()
        raise OSError(err, os.strerror(err))


@contextmanager
def recording_directory(path, previous, simulate):
    """Publish only on normal exit. Keep failed retries separate for diagnosis."""
    if previous is None:
        path.mkdir(parents=True, exist_ok=False)
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError(f"该轨迹正在录制，无法重复启动 {path}") from None
        if previous is None:
            yield path
            return
        if snapshot(path, simulate) != previous:
            raise RuntimeError("原轨迹已变化，取消重录")
        stage = Path(tempfile.mkdtemp(prefix=f".{path.name}.retry-", dir=path.parent))
        print(f"正在重录 {path}，校验成功后才替换原轨迹。", flush=True)
        try:
            yield stage
            if snapshot(path, simulate) != previous:
                raise RuntimeError("录制期间原轨迹被修改，取消替换")
            exchange(stage, path)
        except BaseException:
            print(f"[警告] 未替换原轨迹 {path}，本次重录目录 {stage}", file=sys.stderr)
            raise
        # Remove only the verified old files via the locked directory handle.
        try:
            if not os.path.samestat(os.fstat(fd), stage.lstat()):
                raise RuntimeError("旧目录已变化")
            for name in previous[1]:
                os.unlink(name, dir_fd=fd)
            stage.rmdir()
        except (OSError, RuntimeError) as exc:
            print(f"[警告] 新轨迹已保存，旧目录未完全清理 {stage}   {exc}", file=sys.stderr)
    finally:
        os.close(fd)
