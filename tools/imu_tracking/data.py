"""Loading and quality screening for Pimax controller tracking recordings."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd

from .core import quat_error_deg, quat_normalize


@dataclass
class DeviceData:
    session: str
    device: int
    imu_t: np.ndarray
    accel: np.ndarray
    gyro: np.ndarray
    opt_t: np.ndarray
    opt_p: np.ndarray
    opt_q: np.ndarray
    opt_blobs: np.ndarray
    opt_views: np.ndarray
    opt_spread_p: np.ndarray
    opt_spread_q: np.ndarray


@dataclass
class SessionData:
    name: str
    path: Path
    devices: dict[int, DeviceData]


def _best_optical_poses(session: str, path: Path) -> dict[int, DeviceData]:
    pose = pd.read_csv(path / "pose.csv")
    imu = pd.read_csv(path / "imu.csv")
    result: dict[int, DeviceData] = {}
    for device, imu_group in imu.groupby("device", sort=True):
        imu_group = imu_group.sort_values("ts_ns", kind="stable")
        optical = pose[pose["device"] == device].copy()
        optical = optical[np.isfinite(optical[["wx", "wy", "wz", "wqx", "wqy", "wqz", "wqw"]]).all(axis=1)]
        optical = optical.sort_values(["ts_ns", "used_blobs", "camera"], ascending=[True, False, True], kind="stable")
        grouped = optical.groupby("ts_ns", sort=True)
        best = grouped.head(1).set_index("ts_ns")
        timestamps = best.index.to_numpy(dtype=np.int64)
        q = quat_normalize(best[["wqx", "wqy", "wqz", "wqw"]].to_numpy(dtype=np.float64))
        p = best[["wx", "wy", "wz"]].to_numpy(dtype=np.float64)
        views = grouped.size().reindex(timestamps).to_numpy(dtype=np.int32)
        spread_p = np.zeros(len(timestamps), dtype=np.float64)
        spread_q = np.zeros(len(timestamps), dtype=np.float64)
        # Multi-camera disagreement is a useful independent quality signal.  A
        # single-camera solve gets a zero placeholder but is not called consensus.
        for ts, group in grouped:
            if len(group) < 2:
                continue
            index = int(np.searchsorted(timestamps, ts))
            group_q = quat_normalize(group[["wqx", "wqy", "wqz", "wqw"]].to_numpy(dtype=np.float64))
            group_p = group[["wx", "wy", "wz"]].to_numpy(dtype=np.float64)
            spread_p[index] = np.linalg.norm(group_p - p[index], axis=1).max()
            spread_q[index] = quat_error_deg(group_q, np.broadcast_to(q[index], group_q.shape)).max()

        result[int(device)] = DeviceData(
            session=session,
            device=int(device),
            imu_t=imu_group["ts_ns"].to_numpy(dtype=np.int64),
            accel=imu_group[["ax_m_s2", "ay_m_s2", "az_m_s2"]].to_numpy(dtype=np.float64),
            gyro=imu_group[["gx_rad_s", "gy_rad_s", "gz_rad_s"]].to_numpy(dtype=np.float64),
            opt_t=timestamps,
            opt_p=p,
            opt_q=q,
            opt_blobs=best["used_blobs"].to_numpy(dtype=np.int32),
            opt_views=views,
            opt_spread_p=spread_p,
            opt_spread_q=spread_q,
        )
    return result


def load_session(path: str | Path) -> SessionData:
    path = Path(path)
    return SessionData(path.name, path, _best_optical_poses(path.name, path))


def optical_pairs(
    data: DeviceData,
    min_dt_s: float = 0.015,
    max_dt_s: float = 0.080,
    min_blobs: int = 4,
    max_consensus_position_m: float = 0.025,
    max_consensus_rotation_deg: float = 4.0,
) -> np.ndarray:
    """Return indices of adjacent optical pairs usable as relative-pose labels."""
    if len(data.opt_t) < 2:
        return np.empty(0, dtype=np.int64)
    dt = np.diff(data.opt_t) * 1e-9
    mask = (dt >= min_dt_s) & (dt <= max_dt_s)
    mask &= data.opt_blobs[:-1] >= min_blobs
    mask &= data.opt_blobs[1:] >= min_blobs
    for offset in (0, 1):
        multi = data.opt_views[offset : len(data.opt_t) - 1 + offset] > 1
        good_p = data.opt_spread_p[offset : len(data.opt_t) - 1 + offset] <= max_consensus_position_m
        good_q = data.opt_spread_q[offset : len(data.opt_t) - 1 + offset] <= max_consensus_rotation_deg
        mask &= ~multi | (good_p & good_q)
    indices = np.flatnonzero(mask)
    if not len(indices):
        return indices
    starts = data.opt_t[indices]
    ends = data.opt_t[indices + 1]
    covered = (data.imu_t[0] <= starts) & (data.imu_t[-1] >= ends)
    return indices[covered]


def consensus_pairs(data: DeviceData, max_dt_s: float = 0.080) -> np.ndarray:
    """Higher-confidence labels supported by two independently solved cameras."""
    pairs = optical_pairs(
        data,
        max_dt_s=max_dt_s,
        max_consensus_position_m=0.010,
        max_consensus_rotation_deg=1.5,
    )
    if not len(pairs):
        return pairs
    return pairs[(data.opt_views[pairs] > 1) & (data.opt_views[pairs + 1] > 1)]


def discover_sessions(root: str | Path, names: list[str] | None = None) -> list[Path]:
    root = Path(root)
    if names:
        return [root / name if not Path(name).is_absolute() else Path(name) for name in names]
    return sorted(
        path
        for path in root.iterdir()
        if path.is_dir() and (path / "pose.csv").is_file() and (path / "imu.csv").is_file()
    )


def open_loop_windows(
    data: DeviceData,
    horizon_s: float,
    max_windows: int = 2500,
    consensus_only: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    """Select continuously observed spans that can be replayed as synthetic dropouts."""
    if len(data.opt_t) < 2:
        empty = np.empty(0, dtype=np.int64)
        return empty, empty
    good_pairs = np.zeros(len(data.opt_t) - 1, dtype=bool)
    good_pairs[consensus_pairs(data) if consensus_only else optical_pairs(data)] = True
    good_prefix = np.concatenate(([0], np.cumsum(good_pairs)))
    target_ends = data.opt_t.astype(np.float64) + horizon_s * 1e9
    after = np.searchsorted(data.opt_t, target_ends, side="left")
    before = np.maximum(after - 1, 0)
    after = np.clip(after, 0, len(data.opt_t) - 1)
    choose_after = np.abs(data.opt_t[after] - target_ends) < np.abs(data.opt_t[before] - target_ends)
    ends = np.where(choose_after, after, before)
    starts = np.arange(len(data.opt_t))
    duration_error = np.abs((data.opt_t[ends] - data.opt_t[starts]) * 1e-9 - horizon_s)
    valid = (ends > starts) & (duration_error <= min(0.020, max(0.006, horizon_s * 0.15)))
    valid &= (good_prefix[ends] - good_prefix[starts]) == (ends - starts)
    candidates = starts[valid]
    selected_ends = ends[valid]
    if len(candidates) > max_windows:
        chosen = np.linspace(0, len(candidates) - 1, max_windows).astype(np.int64)
        candidates = candidates[chosen]
        selected_ends = selected_ends[chosen]
    return candidates, selected_ends
