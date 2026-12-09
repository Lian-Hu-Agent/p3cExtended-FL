#!/usr/bin/env python3
"""Analyze controller & SLAM tracking health from CONSTELLATION_POSE_LOG CSV and/or Monado logs.

Usage:
    tools/tracking-metrics.py --csv /path/to/pose.csv [--raw-blobs /path/to/blobs.csv]
                              [--imu /path/to/imu.csv] [--log /path/to/monado.log]
                              [--drops-out /path/to/drops.csv] [--show-drops]
"""

from __future__ import annotations

import argparse
import bisect
import csv
import math
import re
import sys
from collections import defaultdict
from pathlib import Path


def quat_angle_deg(q1: tuple[float, float, float, float], q2: tuple[float, float, float, float]) -> float:
    dot = abs(q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3])
    return 2.0 * math.degrees(math.acos(min(1.0, dot)))


def percentile(values: list[float], p: float) -> float:
    if not values:
        return 0.0
    values = sorted(values)
    pos = (len(values) - 1) * p
    lo = int(pos)
    hi = min(lo + 1, len(values) - 1)
    return values[lo] + (values[hi] - values[lo]) * (pos - lo)


def raw_timestamps(path: Path) -> list[int]:
    timestamps: set[int] = set()
    with path.open("r", encoding="utf-8", errors="replace") as f:
        for row in csv.DictReader(f):
            try:
                timestamps.add(int(row.get("timestamp_ns") or row.get("ts_ns") or row.get("ts") or 0))
            except (ValueError, TypeError):
                continue
    return sorted(timestamps)


def read_imu(path: Path) -> dict[str, list[tuple[int, tuple[float, float, float]]]]:
    per_dev: dict[str, list[tuple[int, tuple[float, float, float]]]] = defaultdict(list)
    with path.open("r", encoding="utf-8", errors="replace") as f:
        for row in csv.DictReader(f):
            try:
                dev = row.get("device") or row.get("device_id") or "0"
                ts = int(row.get("ts_ns") or row.get("timestamp_ns") or 0)
                gyro = tuple(float(row[f"g{axis}_rad_s"]) for axis in "xyz")
                per_dev[dev].append((ts, gyro))
            except (KeyError, ValueError, TypeError):
                continue
    for rows in per_dev.values():
        rows.sort()
    return per_dev


def gyro_angle_deg(rows: list[tuple[int, tuple[float, float, float]]], start_ns: int, end_ns: int) -> float:
    first = max(0, bisect.bisect_left(rows, start_ns, key=lambda row: row[0]) - 1)
    last = min(len(rows), bisect.bisect_right(rows, end_ns, key=lambda row: row[0]) + 1)
    angle = 0.0
    for (ta, va), (tb, vb) in zip(rows[first:last], rows[first + 1 : last + 1]):
        dt_s = max(0, min(tb, end_ns) - max(ta, start_ns)) / 1e9
        mean_rate = math.sqrt(sum(((a + b) * 0.5) ** 2 for a, b in zip(va, vb)))
        angle += mean_rate * dt_s
    return math.degrees(angle)


def analyze_csv(path: Path, raw_blobs: Path | None = None, imu: Path | None = None) -> None:
    per_dev: dict[str, list[tuple[int, tuple[float, float, float], tuple[float, float, float, float]]]] = defaultdict(list)
    with path.open("r", encoding="utf-8", errors="replace") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                dev = row.get("device") or row.get("device_id") or row.get("dev") or "0"
                ts = int(row.get("ts_ns") or row.get("timestamp_ns") or row.get("ts") or 0)
                # Prefer world-space pose (wx,wy,wz,wqx..wqw) from CONSTELLATION_POSE_LOG over camera-space (x,y,z)
                if row.get("wx") not in (None, ""):
                    pos = (float(row["wx"]), float(row["wy"]), float(row["wz"]))
                    quat = (float(row["wqx"]), float(row["wqy"]), float(row["wqz"]), float(row["wqw"]))
                else:
                    pos = (
                        float(row.get("px") or row.get("x") or 0.0),
                        float(row.get("py") or row.get("y") or 0.0),
                        float(row.get("pz") or row.get("z") or 0.0),
                    )
                    quat = (
                        float(row.get("qx") or 0.0),
                        float(row.get("qy") or 0.0),
                        float(row.get("qz") or 0.0),
                        float(row.get("qw") or 1.0),
                    )
                per_dev[dev].append((ts, pos, quat))
            except (ValueError, TypeError):
                continue

    for dev, samples in per_dev.items():
        # Multiple cameras can accept the same exposure. They form one final accepted tick, not multiple coverage ticks.
        by_timestamp = {}
        for sample in samples:
            by_timestamp.setdefault(sample[0], sample)
        per_dev[dev] = [by_timestamp[ts] for ts in sorted(by_timestamp)]

    raw_ts = raw_timestamps(raw_blobs) if raw_blobs is not None else None
    imu_samples = read_imu(imu) if imu is not None else None
    if raw_ts is not None:
        raw_gaps = [(a, b, b - a) for a, b in zip(raw_ts, raw_ts[1:]) if b - a > 80_000_000]
        print(f"  raw timestamps={len(raw_ts)}; gaps>80ms={len(raw_gaps)} (zero detections and missing images are not separable here)")
        for a, b, dt in raw_gaps:
            print(f"    raw_gap start_ts={a} end_ts={b} duration_s={dt / 1e9:.6f}; classification=unknown")

    print(f"=== Pose CSV: {path} ===")
    for dev in sorted(per_dev):
        rows = per_dev[dev]
        if len(rows) < 2:
            print(f"  device {dev}: {len(rows)} final accepted tick(s)")
            continue
        dur_s = max(1e-6, (rows[-1][0] - rows[0][0]) / 1e9)
        dur_min = dur_s / 60.0
        gaps: list[tuple[int, int, float]] = []
        jumps_5cm = 0
        jumps_10cm = 0
        ang_jumps_20 = 0
        still_deltas_mm: list[float] = []
        imu_inconsistent: list[tuple[int, float, float, float]] = []

        if raw_ts is None:
            for (a, _, _), (b, _, _) in zip(rows, rows[1:]):
                if b - a >= 200_000_000:
                    gaps.append((a, b, (b - a) / 1e9))
        else:
            accepted = {row[0] for row in rows}
            timeline = [ts for ts in raw_ts if rows[0][0] <= ts <= rows[-1][0]]
            missing: list[int] = []
            for ts in timeline:
                if ts in accepted:
                    if missing:
                        if ts - missing[0] >= 200_000_000:
                            gaps.append((missing[0], ts, (ts - missing[0]) / 1e9))
                        missing = []
                else:
                    missing.append(ts)
            if missing:
                print(f"  device {dev}: trailing unclosed missing run starts at {missing[0]}; excluded from gap statistics")

        for (t0, p0, q0), (t1, p1, q1) in zip(rows, rows[1:]):
            dt_s = (t1 - t0) / 1e9
            if dt_s <= 0:
                continue
            dp = math.dist(p0, p1)
            da = quat_angle_deg(q0, q1)
            if dt_s < 0.2:
                if dp > 0.05:
                    jumps_5cm += 1
                if dp > 0.10:
                    jumps_10cm += 1
                if da > 20.0:
                    ang_jumps_20 += 1
                if dp / dt_s < 0.02 and da / dt_s < 5.0:
                    still_deltas_mm.append(dp * 1000.0)
                if imu_samples is not None and dev in imu_samples and da > 60.0:
                    gyro_deg = gyro_angle_deg(imu_samples[dev], t0, t1)
                    if da - gyro_deg > 60.0:
                        imu_inconsistent.append((t1, dp, da, gyro_deg))

        gap_lengths = [gap[2] for gap in gaps]
        buckets = (
            sum(0.2 <= gap < 0.5 for gap in gap_lengths),
            sum(0.5 <= gap < 1.0 for gap in gap_lengths),
            sum(gap >= 1.0 for gap in gap_lengths),
        )
        rms_still_mm = (
            math.sqrt(sum(d * d for d in still_deltas_mm) / len(still_deltas_mm))
            if still_deltas_mm
            else 0.0
        )
        print(
            f"  device {dev}: final_ticks={len(rows)} over {dur_s:.1f}s ({len(rows)/dur_s:.1f} Hz) | "
            f"gaps>=200ms={len(gaps)} total={sum(gap_lengths):.6f}s "
            f"p90={percentile(gap_lengths, 0.9):.6f}s max={max(gap_lengths, default=0.0):.6f}s "
            f"buckets(0.2-0.5/0.5-1/>=1)={buckets[0]}/{buckets[1]}/{buckets[2]}"
        )
        print(
            f"    jump candidates, not confirmed errors: >5cm={jumps_5cm} ({jumps_5cm/dur_min:.1f}/min), "
            f">10cm={jumps_10cm}, >20deg={ang_jumps_20} | still_rms={rms_still_mm:.2f}mm"
        )
        if imu_samples is not None:
            if dev not in imu_samples:
                print("    IMU consistency=unknown (no samples for this device)")
            else:
                print(f"    IMU-inconsistent rotation candidates={len(imu_inconsistent)}; screening rule: optical>60deg and optical-gyro>60deg")
                for ts, dp, optical, gyro in imu_inconsistent[:12]:
                    print(
                        f"      imu_candidate ts={ts} translation_m={dp:.6f} "
                        f"optical_deg={optical:.3f} gyro_deg={gyro:.3f}"
                    )
        for start, end, length in sorted(gaps, key=lambda gap: gap[2], reverse=True)[:12]:
            print(f"    gap start_ts={start} end_ts={end} duration_s={length:.6f}")

    if len(per_dev) >= 2:
        first, second = sorted(per_dev)[:2]
        first_poses = {row[0]: row[1] for row in per_dev[first]}
        second_poses = {row[0]: row[1] for row in per_dev[second]}
        near = []
        for ts in sorted(first_poses.keys() & second_poses.keys()):
            distance = math.dist(first_poses[ts], second_poses[ts])
            if distance < 0.06:
                near.append((ts, distance))
        episodes = 0
        previous_ts = None
        for ts, _ in near:
            if previous_ts is None or ts - previous_ts > 500_000_000:
                episodes += 1
            previous_ts = ts
        print(
            f"  same-exposure hands <6cm candidates={len(near)} episodes={episodes}; "
            "physical proximity alone is not proof of a wrong hand"
        )


def analyze_log(path: Path, drops_out: Path | None = None, show_drops: bool = False) -> None:
    text = path.read_text(encoding="utf-8", errors="replace")
    rej_re = re.compile(r"Rejected solve #(\d+) of (\d+) gated for device (\d+)")
    drop_re = re.compile(r"Dropping (slow|fast) sample (\d+) at ts (\d+)")
    raw_peak_re = re.compile(r"raw-peak fallback secondary observations on cam (\d+): threshold (\d+)")
    esc_re = re.compile(r"Prior of device (\d+) lost \(#(\d+)\)")
    ref3d_re = re.compile(r"Refused re-acquisition #(\d+) of device (\d+)")
    ref2d_re = re.compile(r"Refused 2D re-acquisition #(\d+) of device (\d+)")
    steal_re = re.compile(r"Refused in-gate steal #(\d+) of device (\d+)")
    slam_re = re.compile(r"SLAM runaway detected \(([^)]+)\)")

    rej: dict[str, tuple[int, int]] = {}
    esc: dict[str, int] = {}
    ref3d: dict[str, int] = {}
    ref2d: dict[str, int] = {}
    steal: dict[str, int] = {}
    slam_reasons: dict[str, int] = defaultdict(int)
    drops: list[dict[str, int | str]] = []
    raw_peak_thresholds: dict[int, int] = {}

    for line_no, line in enumerate(text.splitlines(), 1):
        if m := drop_re.search(line):
            drops.append(
                {"ts_ns": int(m.group(3)), "queue": m.group(1), "dropped_sample_id": int(m.group(2)), "source_log_line": line_no}
            )
        if m := raw_peak_re.search(line):
            raw_peak_thresholds[int(m.group(1))] = int(m.group(2))
        if m := rej_re.search(line):
            rej[m.group(3)] = (int(m.group(1)), int(m.group(2)))
        elif m := esc_re.search(line):
            esc[m.group(1)] = max(esc.get(m.group(1), 0), int(m.group(2)))
        elif m := ref3d_re.search(line):
            ref3d[m.group(2)] = max(ref3d.get(m.group(2), 0), int(m.group(1)))
        elif m := ref2d_re.search(line):
            ref2d[m.group(2)] = max(ref2d.get(m.group(2), 0), int(m.group(1)))
        elif m := steal_re.search(line):
            steal[m.group(2)] = max(steal.get(m.group(2), 0), int(m.group(1)))
        elif m := slam_re.search(line):
            slam_reasons[m.group(1)] += 1

    print(f"=== Monado Log: {path} ===")
    devs = sorted(set(rej) | set(esc) | set(ref3d) | set(ref2d) | set(steal))
    if not devs:
        print("  no constellation gate events found")
    for dev in devs:
        r, c = rej.get(dev, (0, 0))
        pct = (100.0 * r / c) if c else 0.0
        print(
            f"  device {dev}: prior_gate_rejected={r}/{c} ({pct:.1f}%) | "
            f"escape_log_max_index={esc.get(dev, 0)} | ref_3d_log_max_index={ref3d.get(dev, 0)} | "
            f"ref_2d_log_max_index={ref2d.get(dev, 0)} | ref_in_gate_steal_log_max_index={steal.get(dev, 0)} "
            "(rate-limited indices are lower bounds)"
        )
    if raw_peak_thresholds:
        print(f"  raw-peak startup thresholds by camera: {dict(sorted(raw_peak_thresholds.items()))}")
    for queue in ("slow", "fast"):
        selected = [drop for drop in drops if drop["queue"] == queue]
        unique_ts = {drop["ts_ns"] for drop in selected}
        print(f"  {queue}_queue_drops={len(selected)} unique_timestamps={len(unique_ts)}")
        if selected:
            print(
                f"    first_ts={selected[0]['ts_ns']} last_ts={selected[-1]['ts_ns']} "
                f"span_s={(selected[-1]['ts_ns'] - selected[0]['ts_ns']) / 1e9:.6f}"
            )
    if drops_out is not None:
        with drops_out.open("w", newline="", encoding="utf-8") as f:
            fields = ["ts_ns", "queue", "dropped_sample_id", "source_log_line"]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(drops)
        print(f"  wrote every dropped sample timestamp to {drops_out}")
    if show_drops:
        for drop in drops:
            print(
                f"    drop ts_ns={drop['ts_ns']} queue={drop['queue']} "
                f"sample_id={drop['dropped_sample_id']} source_line={drop['source_log_line']}"
            )
    if slam_reasons:
        summary = ", ".join(f"{k}: {v}" for k, v in sorted(slam_reasons.items()))
        print(f"  SLAM runaway resets: {sum(slam_reasons.values())} ({summary})")
    else:
        print("  SLAM runaway resets: 0")


def main() -> int:
    ap = argparse.ArgumentParser(description="Summarize controller & SLAM tracking metrics")
    ap.add_argument("--csv", type=Path, help="CONSTELLATION_POSE_LOG CSV file")
    ap.add_argument("--raw-blobs", type=Path, help="PIMAX_BLOB_DUMP CSV used to close gaps on raw exposure timestamps")
    ap.add_argument("--imu", type=Path, help="PIMAX_CTRL_IMU_CSV for independent gyro-consistency screening")
    ap.add_argument("--log", type=Path, help="Monado service log file")
    ap.add_argument("--drops-out", type=Path, help="write every fast/slow queue drop and its actual timestamp as CSV")
    ap.add_argument("--show-drops", action="store_true", help="print every queue drop, not only the summary")
    args = ap.parse_args()
    if not args.csv and not args.log:
        ap.error("provide at least one of --csv or --log")
    if (args.raw_blobs or args.imu) and not args.csv:
        ap.error("--raw-blobs and --imu require --csv")
    if (args.drops_out or args.show_drops) and not args.log:
        ap.error("--drops-out and --show-drops require --log")
    if args.csv:
        analyze_csv(args.csv, args.raw_blobs, args.imu)
    if args.log:
        analyze_log(args.log, args.drops_out, args.show_drops)
    return 0


if __name__ == "__main__":
    sys.exit(main())
