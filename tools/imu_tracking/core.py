"""Quaternion math and causal IMU integrators used by the offline benchmark."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def quat_normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    return q / np.maximum(np.linalg.norm(q, axis=-1, keepdims=True), 1e-300)


def quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product for xyzw quaternions; broadcasting is supported."""
    ax, ay, az, aw = np.moveaxis(np.asarray(a, dtype=np.float64), -1, 0)
    bx, by, bz, bw = np.moveaxis(np.asarray(b, dtype=np.float64), -1, 0)
    return np.stack(
        (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ),
        axis=-1,
    )


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    result = np.array(q, dtype=np.float64, copy=True)
    result[..., :3] *= -1.0
    return result


def quat_exp(rotation_vector: np.ndarray) -> np.ndarray:
    """Exponential map from an IMU-frame rotation vector to an xyzw quaternion."""
    vector = np.asarray(rotation_vector, dtype=np.float64)
    angle = np.linalg.norm(vector, axis=-1)
    # 0.5*sinc(angle/(2*pi)) == sin(angle/2)/angle, including at zero.
    scale = 0.5 * np.sinc(angle / (2.0 * np.pi))
    result = np.empty(vector.shape[:-1] + (4,), dtype=np.float64)
    result[..., :3] = vector * scale[..., None]
    result[..., 3] = np.cos(angle * 0.5)
    return result


def quat_log(q: np.ndarray) -> np.ndarray:
    """Shortest logarithm of unit xyzw quaternions, returning rotation vectors."""
    q = quat_normalize(q)
    q = np.where((q[..., 3] < 0.0)[..., None], -q, q)
    vector = q[..., :3]
    norm = np.linalg.norm(vector, axis=-1)
    angle = 2.0 * np.arctan2(norm, np.clip(q[..., 3], 0.0, 1.0))
    scale = np.divide(angle, norm, out=np.full_like(angle, 2.0), where=norm > 1e-12)
    return vector * scale[..., None]


def quat_rotate(q: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """Rotate vectors without constructing temporary vector quaternions."""
    q = quat_normalize(q)
    xyz = q[..., :3]
    w = q[..., 3:4]
    vector = np.asarray(vector, dtype=np.float64)
    twice_cross = 2.0 * np.cross(xyz, vector)
    return vector + w * twice_cross + np.cross(xyz, twice_cross)


def quat_error_deg(predicted: np.ndarray, reference: np.ndarray) -> np.ndarray:
    delta = quat_multiply(quat_conjugate(quat_normalize(reference)), quat_normalize(predicted))
    return np.degrees(np.linalg.norm(quat_log(delta), axis=-1))


@dataclass(frozen=True)
class IntegrationResult:
    position: np.ndarray
    velocity: np.ndarray
    orientation: np.ndarray


def _linear_at(times_ns: np.ndarray, values: np.ndarray, at_ns: float) -> np.ndarray:
    index = int(np.searchsorted(times_ns, at_ns, side="left"))
    if index <= 0:
        return values[0].astype(np.float64, copy=True)
    if index >= len(times_ns):
        return values[-1].astype(np.float64, copy=True)
    ta = float(times_ns[index - 1])
    tb = float(times_ns[index])
    if tb <= ta:
        return values[index].astype(np.float64, copy=True)
    alpha = (float(at_ns) - ta) / (tb - ta)
    return values[index - 1] * (1.0 - alpha) + values[index] * alpha


def _right_sample(times_ns: np.ndarray, values: np.ndarray, at_ns: float, strictly_after: bool = False) -> np.ndarray:
    index = int(np.searchsorted(times_ns, at_ns, side="right" if strictly_after else "left"))
    return values[min(index, len(values) - 1)].astype(np.float64, copy=True)


def _quat_derivative(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    return 0.5 * quat_multiply(q, np.array([omega[0], omega[1], omega[2], 0.0]))


def integrate_interval(
    times_ns: np.ndarray,
    accel: np.ndarray,
    gyro: np.ndarray,
    start_ns: int,
    end_ns: int,
    initial_position: np.ndarray,
    initial_velocity: np.ndarray,
    initial_orientation: np.ndarray,
    gravity: np.ndarray,
    scheme: str = "midpoint",
) -> IntegrationResult:
    """Propagate one state over an interval, interpolating only at its boundaries.

    ``right`` reproduces the current Monado sample-end Euler update.  ``left``
    and ``average`` are common low-cost alternatives. ``coning`` adds the
    second-order non-commutativity correction and midpoint acceleration.
    ``rk4`` integrates the quaternion ODE with linearly interpolated gyro.
    """
    if end_ns <= start_ns:
        return IntegrationResult(
            np.array(initial_position, dtype=np.float64),
            np.array(initial_velocity, dtype=np.float64),
            quat_normalize(initial_orientation),
        )
    if len(times_ns) < 2 or times_ns[0] > start_ns or times_ns[-1] < end_ns:
        raise ValueError("IMU samples do not cover the requested interval")
    if scheme not in {"right", "left", "average", "midpoint", "coning", "rk4"}:
        raise ValueError(f"unknown integration scheme: {scheme}")

    position = np.array(initial_position, dtype=np.float64)
    velocity = np.array(initial_velocity, dtype=np.float64)
    q = quat_normalize(initial_orientation)
    gravity = np.asarray(gravity, dtype=np.float64)
    internal = times_ns[(times_ns > start_ns) & (times_ns < end_ns)]
    boundaries = np.concatenate(([float(start_ns)], internal.astype(np.float64), [float(end_ns)]))

    for a_ns, b_ns in zip(boundaries[:-1], boundaries[1:]):
        dt = (b_ns - a_ns) * 1e-9
        if scheme == "right":
            w0 = _right_sample(times_ns, gyro, b_ns, strictly_after=b_ns == end_ns)
            a0 = _right_sample(times_ns, accel, b_ns, strictly_after=b_ns == end_ns)
            world_accel = quat_rotate(q, a0) + gravity
            position += velocity * dt + 0.5 * world_accel * dt * dt
            velocity += world_accel * dt
            q = quat_normalize(quat_multiply(q, quat_exp(w0 * dt)))
            continue

        w0 = _linear_at(times_ns, gyro, a_ns)
        w1 = _linear_at(times_ns, gyro, b_ns)
        a_start = _linear_at(times_ns, accel, a_ns)
        a_end = _linear_at(times_ns, accel, b_ns)
        q_start = q

        if scheme == "left":
            q = quat_normalize(quat_multiply(q, quat_exp(w0 * dt)))
        elif scheme in {"average", "midpoint"}:
            q = quat_normalize(quat_multiply(q, quat_exp((0.5 * (w0 + w1)) * dt)))
        elif scheme == "coning":
            average = 0.5 * (w0 + w1)
            correction = np.cross(w0, w1) * (dt * dt / 12.0)
            q = quat_normalize(quat_multiply(q, quat_exp(average * dt + correction)))
        else:  # rk4
            mid_ns = 0.5 * (a_ns + b_ns)
            wm = _linear_at(times_ns, gyro, mid_ns)
            k1 = _quat_derivative(q, w0)
            k2 = _quat_derivative(quat_normalize(q + 0.5 * dt * k1), wm)
            k3 = _quat_derivative(quat_normalize(q + 0.5 * dt * k2), wm)
            k4 = _quat_derivative(quat_normalize(q + dt * k3), w1)
            q = quat_normalize(q + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))

        if scheme == "left":
            world_start = quat_rotate(q_start, a_start) + gravity
            world_end = world_start
        elif scheme in {"midpoint", "coning"}:
            wm = 0.5 * (w0 + w1)
            q_mid = quat_multiply(q_start, quat_exp(0.5 * wm * dt))
            world_start = quat_rotate(q_mid, 0.5 * (a_start + a_end)) + gravity
            world_end = world_start
        else:
            world_start = quat_rotate(q_start, a_start) + gravity
            world_end = quat_rotate(q, a_end) + gravity

        if scheme in {"midpoint", "coning"}:
            position += velocity * dt + 0.5 * world_start * dt * dt
            velocity += world_start * dt
        else:
            # Exact coefficients for linearly varying world acceleration.
            position += velocity * dt + (world_start / 3.0 + world_end / 6.0) * dt * dt
            velocity += 0.5 * (world_start + world_end) * dt

    return IntegrationResult(position, velocity, q)


def integrate_rotation(
    times_ns: np.ndarray,
    gyro: np.ndarray,
    start_ns: int,
    end_ns: int,
    scheme: str = "average",
) -> np.ndarray:
    """Relative rotation only, avoiding unnecessary accelerometer work."""
    zero = np.zeros(3, dtype=np.float64)
    return integrate_interval(
        times_ns,
        np.zeros_like(gyro),
        gyro,
        start_ns,
        end_ns,
        zero,
        zero,
        np.array([0.0, 0.0, 0.0, 1.0]),
        zero,
        scheme,
    ).orientation


def _linear_many_at(times_ns: np.ndarray, values: np.ndarray, at_ns: np.ndarray) -> np.ndarray:
    indices = np.searchsorted(times_ns, at_ns, side="left")
    before = np.clip(indices - 1, 0, len(times_ns) - 1)
    after = np.clip(indices, 0, len(times_ns) - 1)
    ta = times_ns[before].astype(np.float64)
    tb = times_ns[after].astype(np.float64)
    denominator = np.maximum(tb - ta, 1.0)
    alpha = np.clip((at_ns - ta) / denominator, 0.0, 1.0)
    return values[before] * (1.0 - alpha[:, None]) + values[after] * alpha[:, None]


def integrate_rotation_many(
    times_ns: np.ndarray,
    gyro: np.ndarray,
    starts_ns: np.ndarray,
    ends_ns: np.ndarray,
    scheme: str = "average",
    interval_gyro_offset: np.ndarray | None = None,
) -> np.ndarray:
    """Vectorized relative rotations for many independent optical intervals.

    Every row remains causal: no sample later than that row's end contributes
    to its left/average/coning/RK4 estimate. As in the live implementation,
    the sample-end Euler baseline uses the first sample after a non-coincident
    interval end to close its final partial sample period.
    """
    starts_ns = np.asarray(starts_ns, dtype=np.int64)
    ends_ns = np.asarray(ends_ns, dtype=np.int64)
    if starts_ns.shape != ends_ns.shape or starts_ns.ndim != 1:
        raise ValueError("starts_ns and ends_ns must be one-dimensional and equally sized")
    if not len(starts_ns):
        return np.empty((0, 4), dtype=np.float64)
    if np.any(ends_ns <= starts_ns):
        raise ValueError("every interval must have positive duration")
    if len(times_ns) < 2 or times_ns[0] > starts_ns.min() or times_ns[-1] < ends_ns.max():
        raise ValueError("IMU samples do not cover every requested interval")
    if scheme not in {"right", "left", "average", "midpoint", "coning", "rk4"}:
        raise ValueError(f"unknown integration scheme: {scheme}")
    if interval_gyro_offset is not None:
        interval_gyro_offset = np.broadcast_to(interval_gyro_offset, (len(starts_ns), 3))

    count = len(starts_ns)
    q = np.broadcast_to(np.array([0.0, 0.0, 0.0, 1.0]), (count, 4)).copy()
    first_internal = np.searchsorted(times_ns, starts_ns, side="right")
    first_after_or_at_end = np.searchsorted(times_ns, ends_ns, side="left")
    num_internal = np.maximum(0, first_after_or_at_end - first_internal)
    max_steps = int(num_internal.max()) + 1
    a_ns = starts_ns.astype(np.float64)
    ends_float = ends_ns.astype(np.float64)
    for step in range(max_steps):
        sample_indices = np.clip(first_internal + step, 0, len(times_ns) - 1)
        b_ns = np.minimum(times_ns[sample_indices].astype(np.float64), ends_float)
        dt = np.maximum(0.0, b_ns - a_ns) * 1e-9
        active = dt > 0.0

        if scheme == "right":
            right = np.searchsorted(times_ns, b_ns, side="left")
            exact_end = (b_ns == ends_float) & (right < len(times_ns)) & (times_ns[np.clip(right, 0, len(times_ns) - 1)] == b_ns)
            right[exact_end] += 1
            w0 = gyro[np.clip(right, 0, len(times_ns) - 1)]
            if interval_gyro_offset is not None:
                w0 = w0 - interval_gyro_offset
            delta = quat_exp(w0 * dt[:, None])
            q[active] = quat_normalize(quat_multiply(q[active], delta[active]))
            a_ns = b_ns
            continue

        w0 = _linear_many_at(times_ns, gyro, a_ns)
        w1 = _linear_many_at(times_ns, gyro, b_ns)
        if interval_gyro_offset is not None:
            w0 = w0 - interval_gyro_offset
            w1 = w1 - interval_gyro_offset
        if scheme == "left":
            rotation_vector = w0 * dt[:, None]
        elif scheme in {"average", "midpoint"}:
            rotation_vector = 0.5 * (w0 + w1) * dt[:, None]
        elif scheme == "coning":
            rotation_vector = 0.5 * (w0 + w1) * dt[:, None]
            rotation_vector += np.cross(w0, w1) * (dt * dt / 12.0)[:, None]
        else:
            wm = 0.5 * (w0 + w1)
            zero = np.zeros((count, 1), dtype=np.float64)

            def derivative(orientation: np.ndarray, omega: np.ndarray) -> np.ndarray:
                vector_quat = np.concatenate((omega, zero), axis=1)
                return 0.5 * quat_multiply(orientation, vector_quat)

            dt_column = dt[:, None]
            k1 = derivative(q, w0)
            k2 = derivative(quat_normalize(q + 0.5 * dt_column * k1), wm)
            k3 = derivative(quat_normalize(q + 0.5 * dt_column * k2), wm)
            k4 = derivative(quat_normalize(q + dt_column * k3), w1)
            updated = quat_normalize(q + (dt_column / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))
            q[active] = updated[active]
            a_ns = b_ns
            continue

        delta = quat_exp(rotation_vector)
        q[active] = quat_normalize(quat_multiply(q[active], delta[active]))
        a_ns = b_ns

    return q
