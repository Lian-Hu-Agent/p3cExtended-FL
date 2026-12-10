"""Position dead-reckoning and causal optical velocity estimators."""

from __future__ import annotations

import numpy as np

from .core import (
    IntegrationResult,
    _linear_many_at,
    quat_exp,
    quat_multiply,
    quat_normalize,
    quat_rotate,
)


def optical_velocities(data, method: str = "linear5") -> np.ndarray:
    """Estimate velocity at every optical tick, with no future positions."""
    result = np.zeros_like(data.opt_p)
    for index in range(len(data.opt_t)):
        if method == "oracle":
            if index == 0 or index + 1 >= len(data.opt_t):
                continue
            lo, hi = index - 1, index + 1
            result[index] = (data.opt_p[hi] - data.opt_p[lo]) / ((data.opt_t[hi] - data.opt_t[lo]) * 1e-9)
            continue
        if method == "backward2":
            if index < 2:
                continue
            lo = index - 2
            result[index] = (data.opt_p[index] - data.opt_p[lo]) / ((data.opt_t[index] - data.opt_t[lo]) * 1e-9)
            continue
        if method not in {"linear5", "quadratic5"}:
            raise ValueError(f"unknown velocity method: {method}")
        lo = max(0, index - 4)
        if index - lo + 1 < (3 if method == "linear5" else 4):
            continue
        t = (data.opt_t[lo : index + 1] - data.opt_t[index]) * 1e-9
        if np.any(np.diff(t) <= 0.0) or t[0] < -0.25:
            continue
        degree = 1 if method == "linear5" else 2
        design = np.stack([t**power for power in range(degree + 1)], axis=1)
        try:
            coefficients = np.linalg.lstsq(design, data.opt_p[lo : index + 1], rcond=None)[0]
        except np.linalg.LinAlgError:
            continue
        result[index] = coefficients[1]
    result[~np.isfinite(result)] = 0.0
    result[np.linalg.norm(result, axis=1) > 10.0] = 0.0
    return result


def optical_velocity_kalman(
    data,
    process_noise: float,
    measurement_m: float = 0.003,
    constant_acceleration: bool = False,
) -> np.ndarray:
    """Causal constant-velocity or constant-acceleration optical Kalman filter."""
    order = 3 if constant_acceleration else 2
    count = len(data.opt_t)
    output = np.zeros((count, 3), dtype=np.float64)
    if not count:
        return output
    state = np.zeros((order, 3), dtype=np.float64)
    state[0] = data.opt_p[0]
    covariance = np.diag([1e-4, 1.0] + ([100.0] if constant_acceleration else []))
    previous_t = int(data.opt_t[0])
    output[0] = 0.0
    rejected = 0
    h = np.zeros(order)
    h[0] = 1.0
    for index in range(1, count):
        dt = max(0.0, (int(data.opt_t[index]) - previous_t) * 1e-9)
        previous_t = int(data.opt_t[index])
        if dt <= 0.0:
            output[index] = state[1]
            continue
        if dt > 0.5:
            state[:] = 0.0
            state[0] = data.opt_p[index]
            covariance = np.diag([1e-4, 1.0] + ([100.0] if constant_acceleration else []))
            rejected = 0
            output[index] = 0.0
            continue
        if constant_acceleration:
            transition = np.array([
                [1.0, dt, 0.5 * dt * dt],
                [0.0, 1.0, dt],
                [0.0, 0.0, 1.0],
            ])
            process = process_noise**2 * np.array([
                [dt**5 / 20.0, dt**4 / 8.0, dt**3 / 6.0],
                [dt**4 / 8.0, dt**3 / 3.0, dt**2 / 2.0],
                [dt**3 / 6.0, dt**2 / 2.0, dt],
            ])
        else:
            transition = np.array([[1.0, dt], [0.0, 1.0]])
            process = process_noise**2 * np.array([
                [dt**3 / 3.0, dt**2 / 2.0],
                [dt**2 / 2.0, dt],
            ])
        state = transition @ state
        covariance = transition @ covariance @ transition.T + process
        innovation = data.opt_p[index] - state[0]
        consensus = data.opt_views[index] > 1 and data.opt_spread_p[index] <= 0.010
        measurement_scale = 1.0 if consensus else 2.5
        r = (measurement_m * measurement_scale) ** 2
        distance = float(np.linalg.norm(innovation))
        if distance > 0.10:
            rejected += 1
            # Do not let a stale prior permanently reject a new, agreeing track.
            covariance *= 4.0
        else:
            rejected = 0
        if distance <= 0.10 or rejected >= 3:
            # Huber-like inflation reduces the influence of plausible but noisy PnP jumps.
            if distance > 0.015:
                r *= max(1.0, (distance / 0.015) ** 2)
            innovation_variance = float(h @ covariance @ h + r)
            gain = (covariance @ h) / innovation_variance
            state += gain[:, None] * innovation[None, :]
            # Joseph form keeps the small covariance positive semidefinite.
            kh = np.outer(gain, h)
            joseph = np.eye(order) - kh
            covariance = joseph @ covariance @ joseph.T + r * np.outer(gain, gain)
        output[index] = state[1]
    output[~np.isfinite(output)] = 0.0
    output[np.linalg.norm(output, axis=1) > 10.0] = 0.0
    return output


def stationary_imu_mask(
    data,
    window_s: float = 0.16,
    gyro_std_threshold: float = 0.02,
    accel_std_threshold: float = 0.06,
) -> np.ndarray:
    """Causal trailing-variance stationary detector; no future IMU samples."""
    count = len(data.imu_t)
    if not count:
        return np.empty(0, dtype=bool)
    median_dt = np.median(np.diff(data.imu_t)) * 1e-9
    window = max(2, int(round(window_s / median_dt)))
    values = np.concatenate((data.gyro, data.accel), axis=1)
    prefix = np.concatenate((np.zeros((1, 6)), np.cumsum(values, axis=0)), axis=0)
    prefix_square = np.concatenate((np.zeros((1, 6)), np.cumsum(values * values, axis=0)), axis=0)
    indices = np.arange(count)
    lo = np.maximum(0, indices - window + 1)
    number = indices - lo + 1
    mean = (prefix[indices + 1] - prefix[lo]) / number[:, None]
    mean_square = (prefix_square[indices + 1] - prefix_square[lo]) / number[:, None]
    variance = np.maximum(0.0, mean_square - mean * mean)
    gyro_std = np.sqrt(variance[:, :3].mean(axis=1))
    accel_std = np.sqrt(variance[:, 3:].mean(axis=1))
    gravity_ok = np.abs(np.linalg.norm(mean[:, 3:], axis=1) - 9.80665) < 0.35
    return (
        (number >= window) & (gyro_std <= gyro_std_threshold) &
        (accel_std <= accel_std_threshold) & gravity_ok
    )


def integrate_motion_many(
    times_ns: np.ndarray,
    accel: np.ndarray,
    gyro: np.ndarray,
    starts_ns: np.ndarray,
    ends_ns: np.ndarray,
    initial_position: np.ndarray,
    initial_velocity: np.ndarray,
    initial_orientation: np.ndarray,
    gravity: np.ndarray,
    scheme: str = "midpoint",
    interval_gyro_offset: np.ndarray | None = None,
    damped_from_s: float | None = None,
    damping_tau_s: float = 0.35,
    exact_damping: bool = False,
    coast_limit_m: float | None = 0.15,
    stationary_mask: np.ndarray | None = None,
    zupt_after_s: float = 0.0,
) -> IntegrationResult:
    """Batch INS integration with optional damped post-cutoff coasting."""
    starts_ns = np.asarray(starts_ns, dtype=np.int64)
    ends_ns = np.asarray(ends_ns, dtype=np.int64)
    count = len(starts_ns)
    if not count:
        empty3 = np.empty((0, 3))
        return IntegrationResult(empty3, empty3.copy(), np.empty((0, 4)))
    if scheme not in {"right", "left", "average", "midpoint", "coning", "rk4"}:
        raise ValueError(f"unknown integration scheme: {scheme}")
    if len(times_ns) < 2 or times_ns[0] > starts_ns.min() or times_ns[-1] < ends_ns.max():
        raise ValueError("IMU samples do not cover every requested interval")
    if interval_gyro_offset is None:
        interval_gyro_offset = np.zeros((count, 3))
    interval_gyro_offset = np.broadcast_to(interval_gyro_offset, (count, 3))

    p = np.broadcast_to(initial_position, (count, 3)).astype(np.float64).copy()
    v = np.broadcast_to(initial_velocity, (count, 3)).astype(np.float64).copy()
    q = quat_normalize(np.broadcast_to(initial_orientation, (count, 4)).copy())
    gravity = np.asarray(gravity, dtype=np.float64)
    first_internal = np.searchsorted(times_ns, starts_ns, side="right")
    first_after_or_at_end = np.searchsorted(times_ns, ends_ns, side="left")
    num_internal = np.maximum(0, first_after_or_at_end - first_internal)
    max_steps = int(num_internal.max()) + 1
    a_ns = starts_ns.astype(np.float64)
    ends_float = ends_ns.astype(np.float64)
    anchor = np.full((count, 3), np.nan)
    coast_limit = np.full(count, np.nan)
    bounded = np.zeros(count, dtype=bool)

    for step in range(max_steps):
        sample_indices = np.clip(first_internal + step, 0, len(times_ns) - 1)
        b_ns = np.minimum(times_ns[sample_indices].astype(np.float64), ends_float)
        dt = np.maximum(0.0, b_ns - a_ns) * 1e-9
        active = dt > 0.0
        sample_start_position = p.copy()
        elapsed = np.maximum(0.0, 0.5 * (a_ns + b_ns - starts_ns) * 1e-9)
        coasting = active if damped_from_s is not None and damped_from_s <= 0.0 else (
            active & (elapsed > damped_from_s) if damped_from_s is not None else np.zeros(count, dtype=bool)
        )
        integrating = active & ~coasting

        if scheme == "right":
            right = np.searchsorted(times_ns, b_ns, side="left")
            exact_end = (b_ns == ends_float) & (right < len(times_ns)) & (
                times_ns[np.clip(right, 0, len(times_ns) - 1)] == b_ns
            )
            right[exact_end] += 1
            indices = np.clip(right, 0, len(times_ns) - 1)
            w0 = gyro[indices] - interval_gyro_offset
            a0 = accel[indices]
            q_start = q.copy()
            world_accel = quat_rotate(q_start, a0) + gravity
            p[integrating] += (v * dt[:, None] + 0.5 * world_accel * (dt * dt)[:, None])[integrating]
            v[integrating] += (world_accel * dt[:, None])[integrating]
            q[active] = quat_normalize(quat_multiply(q, quat_exp(w0 * dt[:, None])))[active]
        else:
            w0 = _linear_many_at(times_ns, gyro, a_ns) - interval_gyro_offset
            w1 = _linear_many_at(times_ns, gyro, b_ns) - interval_gyro_offset
            a0 = _linear_many_at(times_ns, accel, a_ns)
            a1 = _linear_many_at(times_ns, accel, b_ns)
            q_start = q.copy()
            average_w = 0.5 * (w0 + w1)
            if scheme == "left":
                delta = quat_exp(w0 * dt[:, None])
            elif scheme in {"average", "midpoint"}:
                delta = quat_exp(average_w * dt[:, None])
            elif scheme == "coning":
                rotation = average_w * dt[:, None] + np.cross(w0, w1) * (dt * dt / 12.0)[:, None]
                delta = quat_exp(rotation)
            else:
                wm = average_w
                zero = np.zeros((count, 1))

                def derivative(orientation, omega):
                    return 0.5 * quat_multiply(orientation, np.concatenate((omega, zero), axis=1))

                dt_column = dt[:, None]
                k1 = derivative(q, w0)
                k2 = derivative(quat_normalize(q + 0.5 * dt_column * k1), wm)
                k3 = derivative(quat_normalize(q + 0.5 * dt_column * k2), wm)
                k4 = derivative(quat_normalize(q + dt_column * k3), w1)
                delta = None
                q = quat_normalize(q + (dt_column / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))
            if delta is not None:
                q[active] = quat_normalize(quat_multiply(q, delta))[active]

            if scheme == "left":
                world_start = quat_rotate(q_start, a0) + gravity
                world_end = world_start
            elif scheme in {"midpoint", "coning"}:
                q_mid = quat_normalize(quat_multiply(q_start, quat_exp(0.5 * average_w * dt[:, None])))
                world_start = quat_rotate(q_mid, 0.5 * (a0 + a1)) + gravity
                world_end = world_start
            else:
                world_start = quat_rotate(q_start, a0) + gravity
                world_end = quat_rotate(q, a1) + gravity
            if scheme in {"midpoint", "coning"}:
                p[integrating] += (v * dt[:, None] + 0.5 * world_start * (dt * dt)[:, None])[integrating]
                v[integrating] += (world_start * dt[:, None])[integrating]
            else:
                p[integrating] += (
                    v * dt[:, None] + (world_start / 3.0 + world_end / 6.0) * (dt * dt)[:, None]
                )[integrating]
                v[integrating] += (0.5 * (world_start + world_end) * dt[:, None])[integrating]

        if np.any(coasting):
            first_coast = coasting & ~np.isfinite(anchor[:, 0])
            anchor[first_coast] = p[first_coast]
            if coast_limit_m is not None:
                speed = np.linalg.norm(v, axis=1)
                adaptive = np.clip(speed * damping_tau_s * 0.5, 0.05, coast_limit_m)
                coast_limit[first_coast] = adaptive[first_coast]
            old_v = v.copy()
            if damping_tau_s <= 0.0:
                v[coasting] = 0.0
            else:
                decay = np.exp(-dt / damping_tau_s)
                v[coasting] *= decay[coasting, None]
                if exact_damping:
                    p[coasting] += (
                        old_v * (damping_tau_s * (1.0 - decay))[:, None]
                    )[coasting]
                else:
                    p[coasting] += (v * dt[:, None])[coasting]
            if coast_limit_m is not None:
                offset = p - anchor
                distance = np.linalg.norm(offset, axis=1)
                limit = np.where(np.isfinite(coast_limit), coast_limit, coast_limit_m)
                clipped = coasting & (distance > limit)
                if np.any(clipped):
                    p[clipped] = anchor[clipped] + offset[clipped] * (limit[clipped] / distance[clipped])[:, None]
                    v[clipped] = 0.0
                    bounded[clipped] = True
            v[bounded & coasting] = 0.0
        if stationary_mask is not None:
            latest = np.clip(np.searchsorted(times_ns, b_ns, side="right") - 1, 0, len(times_ns) - 1)
            zupt = active & stationary_mask[latest] & (elapsed >= zupt_after_s)
            p[zupt] = sample_start_position[zupt]
            v[zupt] = 0.0
        a_ns = b_ns

    return IntegrationResult(p, v, q)
