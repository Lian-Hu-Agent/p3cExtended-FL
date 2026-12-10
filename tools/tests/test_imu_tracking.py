"""Unit tests for the offline inertial-tracking reference implementation."""

from __future__ import annotations

import argparse
import importlib.util
from importlib.machinery import SourceFileLoader
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from imu_tracking.core import (
    integrate_interval, integrate_rotation, integrate_rotation_many, quat_error_deg, quat_exp, quat_log,
)
from imu_tracking.calibration import GyroCalibration
from imu_tracking.data import DeviceData, SessionData
from imu_tracking.filters import _eskf_transition, eskf_bias_estimates, integrate_ahrs_many, ukf_bias_estimates
from imu_tracking.motion import integrate_motion_many, optical_velocity_kalman, stationary_imu_mask
from imu_tracking.replay import targeted_mask_windows

_benchmark_path = Path(__file__).resolve().parents[1] / "imu-tracking-benchmark"
_loader = SourceFileLoader("_imu_tracking_benchmark", str(_benchmark_path))
_spec = importlib.util.spec_from_loader(_loader.name, _loader)
benchmark = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = benchmark
_loader.exec_module(benchmark)


class QuaternionTests(unittest.TestCase):
    def test_log_exp_near_zero_and_double_cover(self) -> None:
        for vector in (np.zeros(3), np.array([1e-12, -2e-12, 3e-12]), np.array([0.2, -0.3, 0.4])):
            q = quat_exp(vector)
            np.testing.assert_allclose(quat_log(q), vector, atol=1e-10)
            np.testing.assert_allclose(quat_log(-q), vector, atol=1e-10)

    def test_constant_rotation_is_exact(self) -> None:
        omega = np.array([1.0, -2.0, 0.5])
        t = np.arange(0, 101_000_000, 2_000_000, dtype=np.int64)
        gyro = np.broadcast_to(omega, (len(t), 3))
        for scheme in ("right", "left", "average", "midpoint", "coning", "rk4"):
            with self.subTest(scheme=scheme):
                actual = integrate_rotation(t, gyro, 0, 100_000_000, scheme)
                self.assertLess(float(quat_error_deg(actual, quat_exp(omega * 0.1))), 1e-8)

    def test_linear_fixed_axis_rotation_uses_interval_average(self) -> None:
        t = np.arange(0, 101_000_000, 2_000_000, dtype=np.int64)
        omega = np.linspace(0.0, 4.0, len(t))
        gyro = omega[:, None] * np.array([1.0, 0.0, 0.0])
        expected = quat_exp(np.array([0.2, 0.0, 0.0]))
        for scheme in ("average", "midpoint", "coning", "rk4"):
            with self.subTest(scheme=scheme):
                actual = integrate_rotation(t, gyro, 0, 100_000_000, scheme)
                self.assertLess(float(quat_error_deg(actual, expected)), 1e-8)

    def test_zero_imu_with_gravity_holds_position(self) -> None:
        t = np.arange(0, 11_000_000, 2_000_000, dtype=np.int64)
        values = np.zeros((len(t), 3))
        result = integrate_interval(
            t, values, values, 0, 10_000_000,
            np.array([1.0, 2.0, 3.0]), np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]),
            np.zeros(3), "midpoint",
        )
        np.testing.assert_allclose(result.position, [1.0, 2.0, 3.0], atol=1e-12)

    def test_batch_matches_scalar_integration(self) -> None:
        rng = np.random.default_rng(19)
        t = np.arange(0, 201_000_000, 2_000_000, dtype=np.int64)
        gyro = rng.normal(size=(len(t), 3)) * np.array([2.0, 1.0, 3.0])
        starts = np.array([0, 1_000_000, 20_000_000, 100_000_000], dtype=np.int64)
        ends = np.array([100_000_000, 99_000_000, 81_000_000, 200_000_000], dtype=np.int64)
        for scheme in ("right", "left", "average", "midpoint", "coning", "rk4"):
            with self.subTest(scheme=scheme):
                batch = integrate_rotation_many(t, gyro, starts, ends, scheme)
                scalar = np.array([
                    integrate_rotation(t, gyro, int(start), int(end), scheme)
                    for start, end in zip(starts, ends)
                ])
                self.assertLess(float(quat_error_deg(batch, scalar).max()), 1e-8)

    def test_affine_calibration_and_clock_shift(self) -> None:
        calibration = GyroCalibration(
            np.array([0.1, -0.2, 0.3]), np.diag([1.0, 2.0, 3.0]), 2_500_000.0
        )
        raw = np.array([[1.0, 1.0, 1.0]])
        np.testing.assert_allclose(calibration.apply(raw), [[0.9, 2.4, 2.1]])
        np.testing.assert_allclose(calibration.shifted_times(np.array([10_000_000])), [12_500_000.0])

    def test_batch_per_interval_bias(self) -> None:
        t = np.arange(0, 101_000_000, 2_000_000, dtype=np.int64)
        gyro = np.broadcast_to(np.array([0.3, -0.5, 0.7]), (len(t), 3))
        starts = np.array([0, 20_000_000], dtype=np.int64)
        ends = np.array([80_000_000, 100_000_000], dtype=np.int64)
        offsets = np.array([[0.1, 0.0, -0.1], [-0.2, 0.1, 0.0]])
        actual = integrate_rotation_many(t, gyro, starts, ends, "coning", offsets)
        expected = np.array([
            integrate_rotation(t, gyro - offset, int(start), int(end), "coning")
            for start, end, offset in zip(starts, ends, offsets)
        ])
        self.assertLess(float(quat_error_deg(actual, expected).max()), 1e-8)

    def test_ahrs_corrects_tilt_without_changing_true_yaw(self) -> None:
        # Body is truly level, while the estimator begins rolled by 10 degrees.
        from imu_tracking.core import quat_multiply
        t = np.arange(0, 1_001_000_000, 2_000_000, dtype=np.int64)
        accel = np.broadcast_to(np.array([0.0, 9.80665, 0.0]), (len(t), 3))
        gyro = np.zeros((len(t), 3))
        starts = np.array([0], dtype=np.int64)
        ends = np.array([1_000_000_000], dtype=np.int64)
        initial = quat_exp(np.array([0.0, 0.0, np.deg2rad(10.0)]))
        # A proportional gain of 5/s leaves 10*exp(-5) deg after one second.
        for method, gain in (("complementary", 5.0), ("mahony", 5.0), ("madgwick", 1.0)):
            with self.subTest(method=method):
                actual = integrate_ahrs_many(
                    t, accel, gyro, starts, ends, initial, np.array([0.0, -9.80665, 0.0]),
                    method, gain, 0.5,
                )[0]
                self.assertLess(float(quat_error_deg(actual, np.array([0.0, 0.0, 0.0, 1.0]))), 0.1)

    def test_batch_motion_matches_scalar(self) -> None:
        rng = np.random.default_rng(7)
        t = np.arange(0, 101_000_000, 2_000_000, dtype=np.int64)
        gyro = rng.normal(size=(len(t), 3)) * 0.5
        accel = rng.normal(size=(len(t), 3)) * 0.1
        starts = np.array([0, 20_000_000], dtype=np.int64)
        ends = np.array([100_000_000, 99_000_000], dtype=np.int64)
        p = np.array([[1.0, 2.0, 3.0], [-1.0, 0.0, 2.0]])
        v = np.array([[0.2, -0.1, 0.3], [0.0, 0.4, -0.2]])
        q = np.array([[0.0, 0.0, 0.0, 1.0], [0.1, -0.2, 0.1, 0.9]])
        gravity = np.array([0.0, -9.80665, 0.0])
        for scheme in ("right", "left", "average", "midpoint", "coning", "rk4"):
            with self.subTest(scheme=scheme):
                actual = integrate_motion_many(t, accel, gyro, starts, ends, p, v, q, gravity, scheme)
                for row in range(len(starts)):
                    expected = integrate_interval(
                        t, accel, gyro, int(starts[row]), int(ends[row]), p[row], v[row], q[row], gravity, scheme
                    )
                    np.testing.assert_allclose(actual.position[row], expected.position, atol=1e-8)
                    np.testing.assert_allclose(actual.velocity[row], expected.velocity, atol=1e-8)
                    self.assertLess(float(quat_error_deg(actual.orientation[row], expected.orientation)), 1e-8)

    def test_exact_damping_and_distance_bound(self) -> None:
        t = np.arange(0, 1_001_000_000, 2_000_000, dtype=np.int64)
        values = np.zeros((len(t), 3))
        starts = np.array([0], dtype=np.int64)
        ends = np.array([1_000_000_000], dtype=np.int64)
        arguments = (
            t, values, values, starts, ends, np.zeros((1, 3)), np.array([[1.0, 0.0, 0.0]]),
            np.array([[0.0, 0.0, 0.0, 1.0]]), np.zeros(3),
        )
        result = integrate_motion_many(
            *arguments, "midpoint", damped_from_s=0.0, damping_tau_s=0.5,
            exact_damping=True, coast_limit_m=None,
        )
        np.testing.assert_allclose(result.position[0], [0.5 * (1.0 - np.exp(-2.0)), 0.0, 0.0], atol=1e-8)
        bounded = integrate_motion_many(
            *arguments, "midpoint", damped_from_s=0.0, damping_tau_s=0.5,
            exact_damping=True, coast_limit_m=0.05,
        )
        np.testing.assert_allclose(bounded.position[0], [0.05, 0.0, 0.0], atol=1e-8)
        np.testing.assert_allclose(bounded.velocity[0], [0.0, 0.0, 0.0], atol=1e-12)

    def test_optical_kalman_tracks_constant_acceleration(self) -> None:
        class Synthetic:
            pass
        data = Synthetic()
        data.opt_t = np.arange(0, 2_000_000_001, 40_000_000, dtype=np.int64)
        t = data.opt_t * 1e-9
        data.opt_p = np.stack((0.5 * 2.0 * t * t, np.zeros_like(t), np.zeros_like(t)), axis=1)
        data.opt_views = np.full(len(t), 2)
        data.opt_spread_p = np.zeros(len(t))
        velocity = optical_velocity_kalman(data, 2.0, 0.001, constant_acceleration=True)
        self.assertLess(abs(velocity[-1, 0] - 4.0), 0.05)

    def test_optical_kalman_resets_after_long_dropout(self) -> None:
        class Synthetic:
            pass
        data = Synthetic()
        data.opt_t = np.array([0, 40_000_000, 80_000_000, 2_000_000_000, 2_040_000_000], dtype=np.int64)
        data.opt_p = np.array([[0.0, 0.0, 0.0], [0.04, 0.0, 0.0], [0.08, 0.0, 0.0],
                               [1.0, 0.0, 0.0], [1.04, 0.0, 0.0]])
        data.opt_views = np.full(5, 2)
        data.opt_spread_p = np.zeros(5)
        velocity = optical_velocity_kalman(data, 2.0, 0.001)
        self.assertTrue(np.isfinite(velocity).all())
        self.assertLess(abs(velocity[-1, 0] - 1.0), 0.2)

    def test_eskf_transition_uses_raw_affine_bias_jacobian(self) -> None:
        matrix = np.array([[1.2, 0.2, -0.1], [-0.15, 0.8, 0.25], [0.05, -0.3, 1.1]])
        dt = 0.02
        transition = _eskf_transition(np.array([0.2, -0.1, 0.3]), matrix, dt)
        average_gyro = np.array([0.4, -0.2, 0.1])
        bias = np.array([0.01, -0.02, 0.015])
        epsilon = 1e-6
        perturbations = np.eye(3) * epsilon
        plus = (average_gyro[None, :] - (bias[None, :] + perturbations) @ matrix.T) * dt
        minus = (average_gyro[None, :] - (bias[None, :] - perturbations) @ matrix.T) * dt
        numerical = ((plus - minus) / (2.0 * epsilon)).T
        np.testing.assert_allclose(transition[:3, 3:], numerical, atol=1e-10, rtol=0)
        np.testing.assert_allclose(transition[:3, 3:], -matrix * dt, atol=1e-12, rtol=0)

    def test_eskf_learns_stationary_gyro_bias_with_affine_calibration(self) -> None:
        class Synthetic:
            pass
        data = Synthetic()
        data.imu_t = np.arange(0, 2_000_000_001, 2_000_000, dtype=np.int64)
        data.opt_t = np.arange(0, 2_000_000_001, 40_000_000, dtype=np.int64)
        true_bias = np.array([0.01, -0.02, 0.015])
        data.gyro = np.broadcast_to(true_bias, (len(data.imu_t), 3))
        data.accel = np.broadcast_to(np.array([0.0, 9.80665, 0.0]), (len(data.imu_t), 3))
        data.opt_q = np.broadcast_to(np.array([0.0, 0.0, 0.0, 1.0]), (len(data.opt_t), 4))
        data.opt_views = np.full(len(data.opt_t), 2)
        data.opt_spread_q = np.zeros(len(data.opt_t))
        calibration = GyroCalibration(np.zeros(3), np.diag([1.2, 0.8, 1.1]))
        estimated = eskf_bias_estimates(data, calibration, False)[-1]
        np.testing.assert_allclose(estimated, true_bias, atol=0.003)

    def test_ukf_learns_stationary_gyro_bias_with_affine_calibration(self) -> None:
        class Synthetic:
            pass
        data = Synthetic()
        data.imu_t = np.arange(0, 1_000_000_001, 2_000_000, dtype=np.int64)
        data.opt_t = np.arange(0, 1_000_000_001, 40_000_000, dtype=np.int64)
        true_bias = np.array([0.01, -0.02, 0.015])
        data.gyro = np.broadcast_to(true_bias, (len(data.imu_t), 3))
        data.opt_q = np.broadcast_to(np.array([0.0, 0.0, 0.0, 1.0]), (len(data.opt_t), 4))
        data.opt_views = np.full(len(data.opt_t), 2)
        data.opt_spread_q = np.zeros(len(data.opt_t))
        calibration = GyroCalibration(np.zeros(3), np.diag([1.2, 0.8, 1.1]))
        estimated = ukf_bias_estimates(data, calibration)[-1]
        np.testing.assert_allclose(estimated, true_bias, atol=0.001, rtol=0)

    def test_causal_stationary_detector_and_zupt(self) -> None:
        class Synthetic:
            pass
        data = Synthetic()
        data.imu_t = np.arange(0, 500_000_001, 2_000_000, dtype=np.int64)
        data.gyro = np.zeros((len(data.imu_t), 3))
        data.accel = np.broadcast_to(np.array([0.0, 9.80665, 0.0]), (len(data.imu_t), 3))
        stationary = stationary_imu_mask(data, window_s=0.1)
        self.assertFalse(stationary[0])
        self.assertTrue(stationary[-1])
        starts = np.array([200_000_000], dtype=np.int64)
        ends = np.array([500_000_000], dtype=np.int64)
        result = integrate_motion_many(
            data.imu_t, data.accel, data.gyro, starts, ends, np.zeros((1, 3)),
            np.array([[1.0, 0.0, 0.0]]), np.array([[0.0, 0.0, 0.0, 1.0]]),
            np.array([0.0, -9.80665, 0.0]), "midpoint", damped_from_s=None,
            stationary_mask=stationary, zupt_after_s=0.0,
        )
        np.testing.assert_allclose(result.position, np.zeros((1, 3)), atol=1e-12)


class BenchmarkTests(unittest.TestCase):
    def test_calibrated_orientation_uses_requested_schemes(self) -> None:
        imu_t = np.arange(0, 81_000_000, 2_000_000, dtype=np.int64)
        opt_t = np.array([0, 40_000_000, 80_000_000], dtype=np.int64)
        data = DeviceData(
            session="synthetic",
            device=0,
            imu_t=imu_t,
            accel=np.zeros((len(imu_t), 3)),
            gyro=np.zeros((len(imu_t), 3)),
            opt_t=opt_t,
            opt_p=np.zeros((len(opt_t), 3)),
            opt_q=np.broadcast_to(np.array([0.0, 0.0, 0.0, 1.0]), (len(opt_t), 4)),
            opt_blobs=np.full(len(opt_t), 5),
            opt_views=np.full(len(opt_t), 2),
            opt_spread_p=np.zeros(len(opt_t)),
            opt_spread_q=np.zeros(len(opt_t)),
        )
        session = SessionData("synthetic", Path("unused"), {0: data})
        fitted = {0: {"affine_time": (GyroCalibration(np.zeros(3), np.eye(3)), {})}}
        result = benchmark.evaluate_calibrations([session], fitted, ["midpoint"])
        self.assertIn("affine_time/midpoint/all", result["combined"])
        self.assertTrue(result["combined"])
        self.assertTrue(all("/midpoint/" in key for key in result["combined"]))

    def test_positive_cli_numeric_arguments(self) -> None:
        for value in ("0", "-1", "nan", "inf"):
            with self.subTest(kind="float", value=value):
                with self.assertRaises(argparse.ArgumentTypeError):
                    benchmark.positive_float(value)
        for value in ("0", "-1"):
            with self.subTest(kind="int", value=value):
                with self.assertRaises(argparse.ArgumentTypeError):
                    benchmark.positive_int(value)
        self.assertEqual(benchmark.positive_float("0.25"), 0.25)
        self.assertEqual(benchmark.positive_int("2"), 2)

    def test_mask_window_parameters_are_checked_before_loading(self) -> None:
        for kwargs in (
            {"duration_s": 0.0},
            {"duration_s": np.nan},
            {"spacing_s": 0.0},
            {"spacing_s": np.inf},
        ):
            with self.subTest(**kwargs):
                with self.assertRaises(ValueError):
                    targeted_mask_windows(Path("unused"), **kwargs)


if __name__ == "__main__":
    unittest.main()
