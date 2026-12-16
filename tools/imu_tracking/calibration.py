"""Classical gyro calibration, with strict train/validation separation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np
from scipy.optimize import least_squares

from .core import integrate_rotation_many, quat_conjugate, quat_log, quat_multiply
from .data import DeviceData, consensus_pairs, optical_pairs, open_loop_windows
from .motion import integrate_motion_many, optical_velocities


@dataclass
class GyroCalibration:
    bias: np.ndarray
    matrix: np.ndarray
    offset_ns: float = 0.0

    def apply(self, gyro: np.ndarray) -> np.ndarray:
        return (gyro - self.bias) @ self.matrix.T

    def shifted_times(self, times_ns: np.ndarray) -> np.ndarray:
        return times_ns.astype(np.float64) + self.offset_ns

    def as_dict(self) -> dict:
        return {
            "bias_rad_s": self.bias.tolist(),
            "matrix": self.matrix.tolist(),
            "offset_ms": self.offset_ns * 1e-6,
        }


@dataclass
class AccelCalibration:
    bias: np.ndarray
    matrix: np.ndarray

    def apply(self, accel: np.ndarray) -> np.ndarray:
        return (accel - self.bias) @ self.matrix.T

    def as_dict(self) -> dict:
        return {"bias_m_s2": self.bias.tolist(), "matrix": self.matrix.tolist()}


@dataclass
class FitGroup:
    data: DeviceData
    starts: np.ndarray
    ends: np.ndarray
    target: np.ndarray


def _fit_groups(datasets: Iterable[DeviceData], max_pairs_per_session: int) -> list[FitGroup]:
    groups = []
    rng = np.random.default_rng(20261210)
    for data in datasets:
        pairs = consensus_pairs(data)
        if len(pairs) > max_pairs_per_session:
            # Retain half low/medium-motion and half fast-motion labels. Bias is
            # observable in the former; scale and delay in the latter.
            target = quat_multiply(
                quat_conjugate(data.opt_q[pairs]), data.opt_q[pairs + 1]
            )
            speed = np.linalg.norm(quat_log(target), axis=1) / (np.diff(data.opt_t)[pairs] * 1e-9)
            fast = np.flatnonzero(speed >= 2.0)
            slow = np.flatnonzero(speed < 2.0)
            allocation = min(len(fast), max_pairs_per_session // 2)
            selected_fast = rng.choice(fast, allocation, replace=False) if allocation else np.empty(0, dtype=int)
            remaining = max_pairs_per_session - len(selected_fast)
            selected_slow = rng.choice(slow, min(len(slow), remaining), replace=False)
            selected = np.concatenate((selected_fast, selected_slow))
            if len(selected) < max_pairs_per_session:
                unused = np.setdiff1d(np.arange(len(pairs)), selected, assume_unique=False)
                extra = rng.choice(unused, min(len(unused), max_pairs_per_session - len(selected)), replace=False)
                selected = np.concatenate((selected, extra))
            pairs = pairs[np.sort(selected)]
        if not len(pairs):
            continue
        target = quat_multiply(quat_conjugate(data.opt_q[pairs]), data.opt_q[pairs + 1])
        groups.append(FitGroup(data, data.opt_t[pairs], data.opt_t[pairs + 1], target))
    return groups


def _decode(parameters: np.ndarray, model: str) -> GyroCalibration:
    bias = parameters[:3]
    matrix = np.eye(3)
    offset_ns = 0.0
    if model in {"scale", "scale_time"}:
        matrix = np.diag(np.exp(parameters[3:6]))
    elif model == "affine_time":
        matrix = matrix + parameters[3:12].reshape(3, 3)
    if model in {"scale_time", "affine_time"}:
        offset_ns = parameters[-1] * 1e6
    return GyroCalibration(bias, matrix, offset_ns)


def _initial_parameters(model: str, seed: GyroCalibration | None) -> np.ndarray:
    seed = seed or GyroCalibration(np.zeros(3), np.eye(3))
    bias = seed.bias.copy()
    if model == "bias":
        return bias
    if model in {"scale", "scale_time"}:
        diagonal = np.log(np.clip(np.diag(seed.matrix), 0.8, 1.25))
        parameters = np.concatenate((bias, diagonal))
    else:
        parameters = np.concatenate((bias, (seed.matrix - np.eye(3)).reshape(-1)))
    if model in {"scale_time", "affine_time"}:
        parameters = np.concatenate((parameters, [seed.offset_ns * 1e-6]))
    return parameters


def _bounds(model: str) -> tuple[np.ndarray, np.ndarray]:
    low = [-0.05] * 3
    high = [0.05] * 3
    if model in {"scale", "scale_time"}:
        low += [np.log(0.80)] * 3
        high += [np.log(1.25)] * 3
    elif model == "affine_time":
        for row in range(3):
            for column in range(3):
                low.append(-0.20 if row == column else -0.15)
                high.append(0.25 if row == column else 0.15)
    if model in {"scale_time", "affine_time"}:
        low.append(-20.0)
        high.append(20.0)
    return np.asarray(low), np.asarray(high)


def fit_gyro_models(
    datasets: Iterable[DeviceData],
    max_pairs_per_session: int = 4000,
) -> dict[str, tuple[GyroCalibration, dict]]:
    """Fit progressively richer models for one physical controller."""
    datasets = list(datasets)
    groups = _fit_groups(datasets, max_pairs_per_session)
    if not groups:
        raise ValueError("no multi-camera gyro calibration labels")
    output = {}
    seed = None
    for model in ("bias", "scale", "scale_time", "affine_time"):
        initial = _initial_parameters(model, seed)
        lower, upper = _bounds(model)
        initial = np.clip(initial, lower + 1e-10, upper - 1e-10)
        evaluations = 0

        def residual(parameters: np.ndarray) -> np.ndarray:
            nonlocal evaluations
            evaluations += 1
            calibration = _decode(parameters, model)
            errors = []
            for group in groups:
                data = group.data
                predicted = integrate_rotation_many(
                    calibration.shifted_times(data.imu_t),
                    calibration.apply(data.gyro),
                    group.starts,
                    group.ends,
                    "average",
                )
                delta = quat_multiply(quat_conjugate(group.target), predicted)
                errors.append(quat_log(delta).reshape(-1))
            return np.concatenate(errors)

        fit = least_squares(
            residual,
            initial,
            bounds=(lower, upper),
            loss="cauchy",
            f_scale=0.01,
            x_scale="jac",
            max_nfev=90,
            ftol=2e-7,
            xtol=2e-7,
            gtol=2e-7,
        )
        calibration = _decode(fit.x, model)
        seed = calibration
        output[model] = (
            calibration,
            {
                "labels": int(sum(len(group.starts) for group in groups)),
                "cost": float(fit.cost),
                "optimality": float(fit.optimality),
                "nfev": int(fit.nfev),
                "evaluations": evaluations,
                "success": bool(fit.success),
                "message": str(fit.message),
            },
        )
    return output


def identity_calibration() -> GyroCalibration:
    return GyroCalibration(np.zeros(3), np.eye(3))


def calibration_from_dict(value: dict) -> GyroCalibration:
    return GyroCalibration(
        np.asarray(value["bias_rad_s"], dtype=np.float64),
        np.asarray(value["matrix"], dtype=np.float64),
        float(value["offset_ms"]) * 1e6,
    )


def causal_bias_estimates(
    data: DeviceData,
    calibration: GyroCalibration,
    window_s: float,
) -> np.ndarray:
    """Estimate gyro bias at each optical tick using only its recent past.

    A local linearization of relative gyro integration gives
    ``matrix @ bias * dt ~= log(target^-1 * prediction_without_bias)``.
    Robust weights are fixed before the trailing-window accumulation, making
    the calculation deterministic and inexpensive enough for interactive use.
    """
    pairs = optical_pairs(data)
    fallback = calibration.bias.copy()
    output = np.broadcast_to(fallback, (len(data.opt_t), 3)).copy()
    if not len(pairs):
        return output
    starts = data.opt_t[pairs]
    ends = data.opt_t[pairs + 1]
    target = quat_multiply(quat_conjugate(data.opt_q[pairs]), data.opt_q[pairs + 1])
    no_bias = GyroCalibration(np.zeros(3), calibration.matrix, calibration.offset_ns)
    predicted = integrate_rotation_many(
        no_bias.shifted_times(data.imu_t), no_bias.apply(data.gyro), starts, ends, "average"
    )
    residual = quat_log(quat_multiply(quat_conjugate(target), predicted))
    dt = (ends - starts) * 1e-9
    a = calibration.matrix[None, :, :] * dt[:, None, None]
    magnitude = np.linalg.norm(residual, axis=1)
    weight = 1.0 / (1.0 + np.square(magnitude / 0.02))
    ata = np.einsum("n,nij,nik->njk", weight, a, a)
    aty = np.einsum("n,nij,nj->ni", weight, a, residual)
    prefix_ata = np.concatenate((np.zeros((1, 3, 3)), np.cumsum(ata, axis=0)), axis=0)
    prefix_aty = np.concatenate((np.zeros((1, 3)), np.cumsum(aty, axis=0)), axis=0)
    for index, timestamp in enumerate(data.opt_t):
        lo = int(np.searchsorted(starts, timestamp - window_s * 1e9, side="left"))
        hi = int(np.searchsorted(ends, timestamp, side="right"))
        count = max(0, hi - lo)
        if count < 5:
            continue
        normal = prefix_ata[hi] - prefix_ata[lo]
        right = prefix_aty[hi] - prefix_aty[lo]
        # A weak prior covers windows without sufficiently diverse rotation.
        normal = normal + np.eye(3) * 1e-5
        right = right + fallback * 1e-5
        try:
            estimate = np.linalg.solve(normal, right)
        except np.linalg.LinAlgError:
            continue
        if np.all(np.isfinite(estimate)) and np.max(np.abs(estimate)) <= 0.05:
            output[index] = estimate
    return output


def fit_session_bias(
    data: DeviceData,
    calibration: GyroCalibration,
    startup_s: float | None,
) -> tuple[GyroCalibration, dict]:
    """Fit only gyro bias, optionally restricted to a causal startup interval."""
    pairs = consensus_pairs(data)
    if startup_s is not None and len(pairs):
        pairs = pairs[data.opt_t[pairs + 1] <= data.opt_t[0] + startup_s * 1e9]
    if len(pairs) < 10:
        return calibration, {"labels": int(len(pairs)), "success": False}
    starts = data.opt_t[pairs]
    ends = data.opt_t[pairs + 1]
    target = quat_multiply(quat_conjugate(data.opt_q[pairs]), data.opt_q[pairs + 1])

    def residual(bias: np.ndarray) -> np.ndarray:
        candidate = GyroCalibration(bias, calibration.matrix, calibration.offset_ns)
        predicted = integrate_rotation_many(
            candidate.shifted_times(data.imu_t), candidate.apply(data.gyro), starts, ends, "average"
        )
        return quat_log(quat_multiply(quat_conjugate(target), predicted)).reshape(-1)

    fit = least_squares(
        residual, calibration.bias, bounds=(-np.full(3, 0.05), np.full(3, 0.05)),
        loss="cauchy", f_scale=0.01, max_nfev=40, ftol=1e-8, xtol=1e-8, gtol=1e-8,
    )
    return GyroCalibration(fit.x, calibration.matrix, calibration.offset_ns), {
        "labels": int(len(pairs)), "success": bool(fit.success), "cost": float(fit.cost),
        "bias_rad_s": fit.x.tolist(), "startup_s": startup_s,
    }


@dataclass
class AccelFitGroup:
    data: DeviceData
    gyro_calibration: GyroCalibration
    starts: np.ndarray
    ends: np.ndarray
    position: np.ndarray
    velocity: np.ndarray
    orientation: np.ndarray
    reference: np.ndarray


def _accel_fit_groups(
    datasets: Iterable[DeviceData], gyro: GyroCalibration, max_windows_per_horizon: int
) -> list[AccelFitGroup]:
    groups = []
    for data in datasets:
        velocity = optical_velocities(data, "oracle")
        for horizon in (0.08, 0.16, 0.32):
            starts, ends = open_loop_windows(
                data, horizon, max_windows=max_windows_per_horizon, consensus_only=True
            )
            if len(starts):
                groups.append(AccelFitGroup(
                    data, gyro, data.opt_t[starts], data.opt_t[ends], data.opt_p[starts],
                    velocity[starts], data.opt_q[starts], data.opt_p[ends],
                ))
    return groups


def _decode_accel(parameters: np.ndarray, model: str) -> AccelCalibration:
    matrix = np.eye(3)
    if model == "scale":
        matrix = np.diag(np.exp(parameters[3:6]))
    elif model == "affine":
        matrix += parameters[3:12].reshape(3, 3)
    return AccelCalibration(parameters[:3], matrix)


def _accel_initial(model: str, seed: AccelCalibration | None) -> np.ndarray:
    seed = seed or AccelCalibration(np.zeros(3), np.eye(3))
    if model == "bias":
        return seed.bias.copy()
    if model == "scale":
        return np.concatenate((seed.bias, np.log(np.clip(np.diag(seed.matrix), 0.8, 1.25))))
    return np.concatenate((seed.bias, (seed.matrix - np.eye(3)).reshape(-1)))


def _accel_bounds(model: str) -> tuple[np.ndarray, np.ndarray]:
    low, high = [-1.0] * 3, [1.0] * 3
    if model == "scale":
        low += [np.log(0.8)] * 3
        high += [np.log(1.25)] * 3
    elif model == "affine":
        for row in range(3):
            for column in range(3):
                low.append(-0.20 if row == column else -0.15)
                high.append(0.25 if row == column else 0.15)
    return np.asarray(low), np.asarray(high)


def fit_accel_models(
    datasets: Iterable[DeviceData],
    gyro: GyroCalibration,
    max_windows_per_horizon: int = 300,
) -> dict[str, tuple[AccelCalibration, dict]]:
    groups = _accel_fit_groups(list(datasets), gyro, max_windows_per_horizon)
    if not groups:
        raise ValueError("no multi-camera accelerometer calibration windows")
    output = {}
    seed = None
    gravity = np.array([0.0, -9.80665, 0.0])
    for model in ("bias", "scale", "affine"):
        initial = _accel_initial(model, seed)
        lower, upper = _accel_bounds(model)
        initial = np.clip(initial, lower + 1e-10, upper - 1e-10)

        def residual(parameters: np.ndarray) -> np.ndarray:
            calibration = _decode_accel(parameters, model)
            result = []
            for group in groups:
                data = group.data
                prediction = integrate_motion_many(
                    gyro.shifted_times(data.imu_t), calibration.apply(data.accel), gyro.apply(data.gyro),
                    group.starts, group.ends, group.position, group.velocity, group.orientation,
                    gravity, "midpoint",
                ).position
                result.append((prediction - group.reference).reshape(-1))
            return np.concatenate(result)

        fit = least_squares(
            residual, initial, bounds=(lower, upper), loss="cauchy", f_scale=0.003,
            x_scale="jac", max_nfev=80, ftol=2e-7, xtol=2e-7, gtol=2e-7,
        )
        calibration = _decode_accel(fit.x, model)
        seed = calibration
        output[model] = (calibration, {
            "windows": int(sum(len(group.starts) for group in groups)),
            "cost": float(fit.cost), "nfev": int(fit.nfev), "success": bool(fit.success),
            "message": str(fit.message),
        })
    return output


def accel_calibration_from_dict(value: dict) -> AccelCalibration:
    return AccelCalibration(
        np.asarray(value["bias_m_s2"], dtype=np.float64),
        np.asarray(value["matrix"], dtype=np.float64),
    )
