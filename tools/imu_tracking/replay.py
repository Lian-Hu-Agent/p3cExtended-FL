"""Quality-matched metrics for deterministic Monado replay predictions."""

from __future__ import annotations

from collections import defaultdict
from pathlib import Path

import numpy as np
import pandas as pd

from .data import consensus_pairs, load_session


def _summary(frame: pd.DataFrame) -> dict:
    if not len(frame):
        return {"n": 0}
    result = {"n": int(len(frame))}
    for name, scale in (("position_error_m", 1000.0), ("rotation_error_deg", 1.0)):
        values = frame[name].to_numpy(dtype=np.float64)
        prefix = "pos_mm" if name.startswith("position") else "rot_deg"
        result[prefix] = {
            "rms": float(np.sqrt(np.mean(np.square(values))) * scale),
            "p50": float(np.percentile(values, 50) * scale),
            "p95": float(np.percentile(values, 95) * scale),
        }
    result["tracked_pct"] = float(100.0 * frame["tracked"].mean())
    return result


def clean_reference_mask(session_path: Path, predictions: pd.DataFrame, session=None) -> np.ndarray:
    session = session if session is not None else load_session(session_path)
    pose = pd.read_csv(session_path / "pose.csv")
    pose = pose[["ts_ns", "camera", "device", "used_blobs"]]
    merged = predictions.merge(pose, on=["ts_ns", "camera", "device"], how="left", validate="many_to_one")
    clean = np.zeros(len(merged), dtype=bool)
    for device, data in session.devices.items():
        rows = np.flatnonzero(merged["device"].to_numpy() == device)
        if not len(rows):
            continue
        timestamps = merged["ts_ns"].to_numpy()[rows]
        indices = pd.Index(data.opt_t).get_indexer(timestamps)
        good = np.zeros(len(data.opt_t) - 1, dtype=bool)
        good[consensus_pairs(data)] = True
        prefix = np.concatenate(([0], np.cumsum(good)))
        for row, ts, index in zip(rows, timestamps, indices):
            if index < 2 or index + 1 >= len(data.opt_t):
                continue
            lo = int(np.searchsorted(data.opt_t, ts - 600_000_000, side="left"))
            if lo >= index or data.opt_t[lo] < ts - 680_000_000:
                continue
            # All reference pairs in the preceding 0.6 s and the next pair are
            # multi-camera, mutually consistent, and no more than 80 ms apart.
            if prefix[index + 1] - prefix[lo] != index + 1 - lo:
                continue
            if data.opt_views[index] < 2 or data.opt_spread_q[index] > 1.5 or data.opt_spread_p[index] > 0.010:
                continue
            if merged.at[row, "used_blobs"] < 4:
                continue
            clean[row] = True
    return clean


def compare_replays(session_path: Path, predictions: dict[str, Path]) -> dict:
    loaded = {name: pd.read_csv(path) for name, path in predictions.items()}
    session = load_session(session_path)
    output = {}
    for name, frame in loaded.items():
        clean = clean_reference_mask(session_path, frame, session)
        rows = {}
        for masked in (0, 1):
            for device in (-1, 0, 1):
                selected = frame[(frame["masked"] == masked) & clean]
                if device >= 0:
                    selected = selected[selected["device"] == device]
                label = f"{'masked' if masked else 'normal'}/{'all' if device < 0 else 'device' + str(device)}"
                rows[label] = _summary(selected)
        output[name] = rows
    return output


def targeted_mask_windows(
    session_path: Path,
    duration_s: float = 0.32,
    spacing_s: float = 4.0,
) -> list[tuple[int, int]]:
    """Find dropouts with reliable recorded references before, during and after."""
    if not np.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError("duration_s must be a positive finite number")
    if not np.isfinite(spacing_s) or spacing_s <= 0.0:
        raise ValueError("spacing_s must be a positive finite number")
    session = load_session(session_path)
    first = min(data.opt_t[0] for data in session.devices.values() if len(data.opt_t))
    last = max(data.opt_t[-1] for data in session.devices.values() if len(data.opt_t))
    good = {}
    for device, data in session.devices.items():
        mask = np.zeros(len(data.opt_t) - 1, dtype=bool)
        mask[consensus_pairs(data)] = True
        good[device] = mask
    selected = []
    start = first + 5_000_000_000
    while start + int(duration_s * 1e9) < last:
        end = start + int(duration_s * 1e9)
        valid = True
        for device, data in session.devices.items():
            lo = int(np.searchsorted(data.opt_t, start - 600_000_000, side="left"))
            hi = int(np.searchsorted(data.opt_t, end + 80_000_000, side="left"))
            if lo >= hi or hi >= len(data.opt_t):
                valid = False
                break
            # Cover the preparation interval, the dropout and the next fix.
            if not good[device][lo:hi].all() or good[device][lo:hi].size < 8:
                valid = False
                break
        if valid:
            selected.append((start, end))
            start += int(spacing_s * 1e9)
        else:
            start += 500_000_000
    return selected
