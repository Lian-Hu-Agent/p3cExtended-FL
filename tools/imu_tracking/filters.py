"""Mainstream accelerometer-assisted orientation filters for dropout replay."""

from __future__ import annotations

import numpy as np

from .core import (
    _linear_many_at,
    quat_conjugate,
    quat_exp,
    quat_multiply,
    quat_normalize,
    quat_rotate,
)


def integrate_ahrs_many(
    times_ns: np.ndarray,
    accel: np.ndarray,
    gyro: np.ndarray,
    starts_ns: np.ndarray,
    ends_ns: np.ndarray,
    initial_orientation: np.ndarray,
    gravity: np.ndarray,
    method: str,
    gain: float,
    accel_gate_m_s2: float = 1.0,
    interval_gyro_offset: np.ndarray | None = None,
) -> np.ndarray:
    """Run complementary, Mahony, or Madgwick filters on independent windows.

    All methods use the same average-gyro midpoint prediction. The only
    difference is how a trustworthy accelerometer gravity observation corrects
    it. The correction is disabled while specific force differs too much from
    gravity, which is essential for a moving hand controller.
    """
    starts_ns = np.asarray(starts_ns, dtype=np.int64)
    ends_ns = np.asarray(ends_ns, dtype=np.int64)
    count = len(starts_ns)
    if not count:
        return np.empty((0, 4), dtype=np.float64)
    if method not in {"complementary", "mahony", "madgwick"}:
        raise ValueError(f"unknown AHRS method: {method}")
    if len(times_ns) < 2 or times_ns[0] > starts_ns.min() or times_ns[-1] < ends_ns.max():
        raise ValueError("IMU samples do not cover every requested interval")
    if interval_gyro_offset is None:
        interval_gyro_offset = np.zeros((count, 3))
    interval_gyro_offset = np.broadcast_to(interval_gyro_offset, (count, 3))

    q = quat_normalize(np.broadcast_to(initial_orientation, (count, 4)).copy())
    gravity = np.asarray(gravity, dtype=np.float64)
    gravity_magnitude = float(np.linalg.norm(gravity))
    world_up = -gravity / gravity_magnitude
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
        w0 = _linear_many_at(times_ns, gyro, a_ns) - interval_gyro_offset
        w1 = _linear_many_at(times_ns, gyro, b_ns) - interval_gyro_offset
        average_w = 0.5 * (w0 + w1)
        a0 = _linear_many_at(times_ns, accel, a_ns)
        a1 = _linear_many_at(times_ns, accel, b_ns)
        a_mid = 0.5 * (a0 + a1)
        magnitude = np.linalg.norm(a_mid, axis=1)
        trustworthy = active & (np.abs(magnitude - gravity_magnitude) <= accel_gate_m_s2)
        trustworthy &= magnitude > 1e-6

        q_mid = quat_normalize(quat_multiply(q, quat_exp(0.5 * average_w * dt[:, None])))
        predicted_body_up = quat_rotate(quat_conjugate(q_mid), np.broadcast_to(world_up, (count, 3)))
        measured_body_up = a_mid / np.maximum(magnitude[:, None], 1e-12)
        correction = np.cross(measured_body_up, predicted_body_up)
        correction[~trustworthy] = 0.0

        if method == "complementary":
            q = quat_normalize(quat_multiply(q, quat_exp(average_w * dt[:, None])))
            alpha = 1.0 - np.exp(-gain * dt)
            q = quat_normalize(quat_multiply(q, quat_exp(correction * alpha[:, None])))
        else:
            if method == "madgwick":
                norm = np.linalg.norm(correction, axis=1)
                correction = np.divide(
                    correction,
                    np.maximum(norm[:, None], 1e-12),
                    out=np.zeros_like(correction),
                    where=norm[:, None] > 1e-8,
                )
            corrected_w = average_w + gain * correction
            q = quat_normalize(quat_multiply(q, quat_exp(corrected_w * dt[:, None])))
        a_ns = b_ns

    return q


def orientation_error_components(
    predicted: np.ndarray, reference: np.ndarray, world_up: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return total, gravity-tilt, and yaw errors in degrees."""
    from .core import quat_log

    error_world = quat_multiply(predicted, quat_conjugate(reference))
    vector = quat_log(error_world)
    up = np.asarray(world_up, dtype=np.float64)
    yaw_signed = vector @ up
    yaw = np.abs(yaw_signed)
    tilt = np.linalg.norm(vector - yaw_signed[:, None] * up, axis=1)
    return (
        np.degrees(np.linalg.norm(vector, axis=1)),
        np.degrees(tilt),
        np.degrees(yaw),
    )


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def _quat_matrix(q: np.ndarray) -> np.ndarray:
    q = quat_normalize(q)
    skew = _skew(q[:3])
    return np.eye(3) + 2.0 * (q[3] * skew + skew @ skew)


def _eskf_transition(omega: np.ndarray, matrix: np.ndarray, dt: float) -> np.ndarray:
    transition = np.eye(6)
    transition[:3, :3] = _quat_matrix(quat_exp(-omega * dt))
    transition[:3, 3:] = -matrix * dt
    return transition


def eskf_bias_estimates(
    data,
    calibration,
    use_accelerometer: bool = False,
    gyro_noise: float = 0.002,
) -> np.ndarray:
    """Causal six-state (body attitude error, gyro bias) ESKF.

    Affine scale and time offset remain fixed calibration parameters. Optical
    quaternions update attitude and bias while visible; callers can freeze the
    returned bias at a synthetic dropout boundary.
    """
    count = len(data.opt_t)
    output = np.broadcast_to(calibration.bias, (count, 3)).copy()
    if not count or not len(data.imu_t):
        return output
    times = calibration.shifted_times(data.imu_t)
    raw_gyro = data.gyro @ calibration.matrix.T
    q = quat_normalize(data.opt_q[0])
    bias = calibration.bias.copy()
    covariance = np.diag([1e-4, 1e-4, 1e-4, 0.0025, 0.0025, 0.0025])
    gravity = np.array([0.0, -9.80665, 0.0])
    world_up = -gravity / np.linalg.norm(gravity)
    previous_gyro = raw_gyro[0]
    previous_accel = data.accel[0]
    imu_index = 0

    def update(h: np.ndarray, residual: np.ndarray, measurement_covariance: np.ndarray) -> None:
        nonlocal q, bias, covariance
        covariance_innovation = h @ covariance @ h.T + measurement_covariance
        try:
            gain = np.linalg.solve(covariance_innovation, h @ covariance).T
        except np.linalg.LinAlgError:
            return
        delta = gain @ residual
        q = quat_normalize(quat_multiply(q, quat_exp(delta[:3])))
        bias = np.clip(bias + delta[3:], -0.05, 0.05)
        kh = gain @ h
        joseph = np.eye(6) - kh
        covariance = joseph @ covariance @ joseph.T + gain @ measurement_covariance @ gain.T

    for optical_index in range(count):
        timestamp = int(data.opt_t[optical_index])
        while imu_index < len(times) and times[imu_index] <= timestamp:
            if imu_index > 0:
                dt = max(0.0, (times[imu_index] - times[imu_index - 1]) * 1e-9)
                if 0.0 < dt < 0.05:
                    average_gyro = 0.5 * (previous_gyro + raw_gyro[imu_index])
                    omega = average_gyro - bias @ calibration.matrix.T
                    transition = _eskf_transition(omega, calibration.matrix, dt)
                    process = np.zeros((6, 6))
                    process[:3, :3] = np.eye(3) * (gyro_noise**2 * dt)
                    process[3:, 3:] = np.eye(3) * (1e-4**2 * dt)
                    covariance = transition @ covariance @ transition.T + process
                    q = quat_normalize(quat_multiply(q, quat_exp(omega * dt)))
            previous_gyro = raw_gyro[imu_index]
            previous_accel = data.accel[imu_index]
            imu_index += 1

        residual = quat_log_local(q, data.opt_q[optical_index])
        if np.linalg.norm(residual) < 0.30:
            h = np.zeros((3, 6))
            h[:, :3] = np.eye(3)
            consensus = data.opt_views[optical_index] > 1 and data.opt_spread_q[optical_index] <= 1.5
            sigma = 0.005 if consensus else 0.020
            update(h, residual, np.eye(3) * sigma * sigma)
        if use_accelerometer:
            magnitude = float(np.linalg.norm(previous_accel))
            if abs(magnitude - 9.80665) <= 0.5 and magnitude > 1e-6:
                measured = previous_accel / magnitude
                predicted = quat_rotate(quat_conjugate(q), world_up)
                h = np.zeros((3, 6))
                h[:, :3] = _skew(predicted)
                update(h, measured - predicted, np.eye(3) * 0.02**2)
        output[optical_index] = bias
    return output


def quat_log_local(nominal: np.ndarray, measured: np.ndarray) -> np.ndarray:
    from .core import quat_log

    return quat_log(quat_multiply(quat_conjugate(nominal), measured))


def ukf_bias_estimates(data, calibration, gyro_noise: float = 0.002) -> np.ndarray:
    """Six-state quaternion-error UKF with a linear optical attitude update."""
    count = len(data.opt_t)
    output = np.broadcast_to(calibration.bias, (count, 3)).copy()
    if not count or not len(data.imu_t):
        return output
    times = calibration.shifted_times(data.imu_t)
    raw_gyro = data.gyro @ calibration.matrix.T
    q = quat_normalize(data.opt_q[0])
    bias = calibration.bias.copy()
    covariance = np.diag([1e-4, 1e-4, 1e-4, 0.0025, 0.0025, 0.0025])
    previous_gyro = raw_gyro[0]
    imu_index = 0
    dimension = 6
    spread = 7.0  # alpha=1, kappa=1
    weights_mean = np.full(13, 1.0 / (2.0 * spread))
    weights_covariance = weights_mean.copy()
    weights_mean[0] = 1.0 / spread
    weights_covariance[0] = weights_mean[0] + 2.0  # beta=2

    for optical_index in range(count):
        timestamp = int(data.opt_t[optical_index])
        while imu_index < len(times) and times[imu_index] <= timestamp:
            if imu_index > 0:
                dt = max(0.0, (times[imu_index] - times[imu_index - 1]) * 1e-9)
                if 0.0 < dt < 0.05:
                    average_gyro = 0.5 * (previous_gyro + raw_gyro[imu_index])
                    symmetric = 0.5 * (covariance + covariance.T)
                    try:
                        root = np.linalg.cholesky(symmetric + np.eye(dimension) * 1e-12)
                    except np.linalg.LinAlgError:
                        root = np.linalg.cholesky(symmetric + np.eye(dimension) * 1e-8)
                    sigma = np.concatenate((
                        np.zeros((1, dimension)),
                        np.sqrt(spread) * root.T,
                        -np.sqrt(spread) * root.T,
                    ), axis=0)
                    orientations = quat_normalize(quat_multiply(q, quat_exp(sigma[:, :3])))
                    biases = bias + sigma[:, 3:]
                    omega = average_gyro[None, :] - biases @ calibration.matrix.T
                    orientations = quat_normalize(quat_multiply(orientations, quat_exp(omega * dt)))
                    mean_q = quat_normalize(quat_multiply(q, quat_exp((average_gyro - bias @ calibration.matrix.T) * dt)))
                    for _ in range(3):
                        rotation_errors = quat_log_local(mean_q, orientations)
                        mean_q = quat_normalize(quat_multiply(
                            mean_q, quat_exp(np.tensordot(weights_mean, rotation_errors, axes=1))
                        ))
                    bias = np.tensordot(weights_mean, biases, axes=1)
                    rotation_errors = quat_log_local(mean_q, orientations)
                    errors = np.concatenate((rotation_errors, biases - bias), axis=1)
                    covariance = np.einsum("n,ni,nj->ij", weights_covariance, errors, errors)
                    covariance[:3, :3] += np.eye(3) * (gyro_noise**2 * dt)
                    covariance[3:, 3:] += np.eye(3) * (1e-4**2 * dt)
                    q = mean_q
            previous_gyro = raw_gyro[imu_index]
            imu_index += 1

        residual = quat_log_local(q, data.opt_q[optical_index])
        if np.linalg.norm(residual) < 0.30:
            h = np.zeros((3, 6))
            h[:, :3] = np.eye(3)
            consensus = data.opt_views[optical_index] > 1 and data.opt_spread_q[optical_index] <= 1.5
            sigma_optical = 0.005 if consensus else 0.020
            measurement_covariance = np.eye(3) * sigma_optical**2
            innovation = h @ covariance @ h.T + measurement_covariance
            try:
                gain = np.linalg.solve(innovation, h @ covariance).T
            except np.linalg.LinAlgError:
                output[optical_index] = bias
                continue
            delta = gain @ residual
            q = quat_normalize(quat_multiply(q, quat_exp(delta[:3])))
            bias = np.clip(bias + delta[3:], -0.05, 0.05)
            kh = gain @ h
            joseph = np.eye(6) - kh
            covariance = joseph @ covariance @ joseph.T + gain @ measurement_covariance @ gain.T
        output[optical_index] = bias
    return output
