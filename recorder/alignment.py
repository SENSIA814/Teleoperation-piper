"""Match wrist videos to common 30 Hz ticks using calibrated monotonic nanoseconds.

Offsets are source minus tick. Pair skew is right minus left. No interpolation,
forward filling, extrapolation beyond half a period, or video rewriting.
"""
from bisect import bisect_left
import csv
from pathlib import Path
from typing import NamedTuple


_NS = 1_000_000_000
_SIDES = ("left", "right")
_FIELDS = ("index", "frame_no", "dt_ms", "skipped", "duplicate", "missing", "reused")


class _Frame(NamedTuple):
    t_ns: int
    index: int
    frame_no: int
    skipped: int
    duplicate: int


def _abs_ms(deltas):
    """Linearly interpolate percentiles at ranks p * (n - 1)."""
    values = sorted(abs(d) for d in deltas)
    if not values:
        return {"p50": None, "p95": None, "max": None}

    def quantile(p):
        i, remainder = divmod((len(values) - 1) * p, 100)
        result = values[i]
        if remainder:
            result += (values[i + 1] - result) * remainder / 100
        return round(result / 1e6, 6)

    return {"p50": quantile(50), "p95": quantile(95), "max": quantile(100)}


def _read(path):
    # Keep the actual encoded video index even for out-of-order arrivals.
    frames = {}
    written = skipped = duplicates = 0
    if path.is_file():
        with path.open(newline="", encoding="utf-8-sig") as src:
            for row in csv.DictReader(src):
                frame = _Frame(*(int(row[key]) for key in _Frame._fields))
                written += 1
                skipped += frame.skipped
                duplicates += frame.duplicate
                # Prefer the original at identical timestamps, then the lower index.
                old = frames.get(frame.t_ns)
                if old is None or (frame.duplicate, frame.index) < (old.duplicate, old.index):
                    frames[frame.t_ns] = frame
    times = sorted(frames)
    # Repeated images cannot improve the effective capture rate or hide a gap.
    fresh = [t for t in times if not frames[t].duplicate]
    fps = gap = None
    if len(fresh) >= 2:
        fps = round((len(fresh) - 1) * _NS / (fresh[-1] - fresh[0]), 6)
        gap = max(b - a for a, b in zip(fresh, fresh[1:])) / 1e6
    stats = dict(frames=written, fps=fps, skipped=skipped, duplicates=duplicates,
                 fresh_frames=len(fresh), max_gap_ms=gap, missing_ticks=0,
                 reused_ticks=0, duplicate_ticks=0)
    return times, frames, stats


def _nearest(tick, times, frames):
    i = bisect_left(times, tick)
    candidates = times[max(0, i - 1):i + 1]
    if candidates:
        t = min(candidates, key=lambda v: (abs(v - tick), frames[v].duplicate, v))
        if 60 * abs(t - tick) <= _NS:  # Exact half-period cutoff, no float clocks.
            return frames[t]
    return None


def export(root: Path, ticks: list[int]) -> dict:
    """Write alignment_30hz.csv and return a JSON-safe timing and coverage report.

    fps and max_gap_ms use distinct, nonduplicate acquisitions. pair_abs_ms
    includes all matched pairs. fresh_pair_abs_ms excludes duplicates and reuse.
    Null statistics mean there weren't enough observations.
    """
    streams = {s: _read(root / f"{s}_frames.csv") for s in _SIDES}
    seen = {s: set() for s in _SIDES}
    errors = {s: [] for s in _SIDES}
    pairs, fresh_pairs = [], []
    header = ["t_ns"] + [f"{s}_{k}" for s in _SIDES for k in _FIELDS] + ["right_minus_left_ms"]
    with (root / "alignment_30hz.csv").open("w", newline="", encoding="utf-8") as dst:
        writer = csv.writer(dst)
        writer.writerow(header)
        for tick in ticks:
            row, matched, fresh = [tick], [], True
            for side in _SIDES:
                times, frames, stats = streams[side]
                f = _nearest(tick, times, frames)
                if f is None:
                    stats["missing_ticks"] += 1
                    row.extend([None, None, None, None, None, 1, None])
                    continue
                reused = int(f.index in seen[side])
                seen[side].add(f.index)
                stats["reused_ticks"] += reused
                stats["duplicate_ticks"] += f.duplicate
                if reused or f.duplicate:
                    fresh = False
                dt = f.t_ns - tick
                errors[side].append(dt)
                matched.append(f.t_ns)
                row.extend([f.index, f.frame_no, dt / 1e6, f.skipped, f.duplicate, 0, reused])
            delta = None
            if len(matched) == 2:
                delta = matched[1] - matched[0]
                pairs.append(delta)
                if fresh:
                    fresh_pairs.append(delta)
            writer.writerow(row + [None if delta is None else delta / 1e6])
    report = dict(ticks=len(ticks), paired_ticks=len(pairs), pair_abs_ms=_abs_ms(pairs),
                  fresh_paired_ticks=len(fresh_pairs), fresh_pair_abs_ms=_abs_ms(fresh_pairs))
    for s in _SIDES:
        report[s] = dict(streams[s][2], tick_abs_ms=_abs_ms(errors[s]))
    return report
