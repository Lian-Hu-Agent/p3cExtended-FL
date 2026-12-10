"""Learned residual corrections on top of calibrated physical gyro integration."""

from __future__ import annotations

import copy
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .core import integrate_rotation_many, quat_conjugate, quat_error_deg, quat_exp, quat_log, quat_multiply
from .data import consensus_pairs, optical_pairs


@dataclass
class Examples:
    sequence: np.ndarray
    extra: np.ndarray
    residual: np.ndarray
    baseline: np.ndarray
    target: np.ndarray
    devices: np.ndarray
    fast: np.ndarray


def build_examples(data, calibration, strict: bool = True, sequence_length: int = 32) -> Examples:
    pairs = consensus_pairs(data) if strict else optical_pairs(data)
    times = calibration.shifted_times(data.imu_t)
    gyro = calibration.apply(data.gyro)
    accel = data.accel / 9.80665
    starts = data.opt_t[pairs]
    ends = data.opt_t[pairs + 1]
    lead = np.full(len(pairs), 40_000_000, dtype=np.float64)
    fraction = np.linspace(0.0, 1.0, sequence_length)
    query = starts[:, None] - lead[:, None] + fraction[None, :] * (ends - starts + lead)[:, None]
    after = np.searchsorted(times, query, side="left")
    before = np.clip(after - 1, 0, len(times) - 1)
    after = np.clip(after, 0, len(times) - 1)
    ta = times[before]
    tb = times[after]
    alpha = np.clip((query - ta) / np.maximum(tb - ta, 1.0), 0.0, 1.0)
    features = np.concatenate((gyro, accel), axis=1)
    sequence = features[before] * (1.0 - alpha[..., None]) + features[after] * alpha[..., None]
    baseline = integrate_rotation_many(times, gyro, starts, ends, "average")
    target = quat_multiply(quat_conjugate(data.opt_q[pairs]), data.opt_q[pairs + 1])
    residual = quat_log(quat_multiply(quat_conjugate(baseline), target))
    device_one_hot = np.eye(2, dtype=np.float64)[np.full(len(pairs), data.device)]
    dt_s = (ends - starts) * 1e-9
    extra = np.concatenate((dt_s[:, None], device_one_hot), axis=1)
    speed = np.linalg.norm(quat_log(target), axis=1) / dt_s
    return Examples(sequence, extra, residual, baseline, target, np.full(len(pairs), data.device), speed >= 2.0)


def combine_examples(items: list[Examples]) -> Examples:
    return Examples(*[
        np.concatenate([getattr(item, field) for item in items], axis=0)
        for field in ("sequence", "extra", "residual", "baseline", "target", "devices", "fast")
    ])


def normalize_examples(train: Examples, *others: Examples) -> tuple[dict, list[Examples]]:
    normalization = {
        "sequence_mean": train.sequence.reshape(-1, train.sequence.shape[-1]).mean(axis=0),
        "sequence_std": train.sequence.reshape(-1, train.sequence.shape[-1]).std(axis=0) + 1e-6,
        "extra_mean": train.extra.mean(axis=0),
        "extra_std": train.extra.std(axis=0) + 1e-6,
    }
    output = []
    for item in (train, *others):
        normalized = copy.copy(item)
        normalized.sequence = (item.sequence - normalization["sequence_mean"]) / normalization["sequence_std"]
        normalized.extra = (item.extra - normalization["extra_mean"]) / normalization["extra_std"]
        output.append(normalized)
    return normalization, output


def residual_metrics(examples: Examples, correction: np.ndarray) -> dict:
    predicted = quat_multiply(examples.baseline, quat_exp(correction))
    errors = quat_error_deg(predicted, examples.target)

    def row(values):
        return {
            "n": int(len(values)),
            "rms": float(np.sqrt(np.mean(np.square(values)))) if len(values) else None,
            "p50": float(np.percentile(values, 50)) if len(values) else None,
            "p95": float(np.percentile(values, 95)) if len(values) else None,
        }

    return {
        "all": row(errors),
        "fast": row(errors[examples.fast]),
        "device0": row(errors[examples.devices == 0]),
        "device1": row(errors[examples.devices == 1]),
    }


def flatten_examples(examples: Examples) -> np.ndarray:
    return np.concatenate((examples.sequence.reshape(len(examples.sequence), -1), examples.extra), axis=1)


def fit_ridge(train: Examples, validation: Examples, regularization: float) -> tuple[np.ndarray, dict]:
    x = flatten_examples(train)
    y = train.residual / 0.01
    x = np.concatenate((x, np.ones((len(x), 1))), axis=1)
    penalty = np.eye(x.shape[1]) * regularization
    penalty[-1, -1] = 0.0
    weights = np.linalg.solve(x.T @ x + penalty, x.T @ y)
    prediction = flatten_examples(validation) @ weights[:-1] + weights[-1]
    return weights, residual_metrics(validation, prediction * 0.01)


def _torch_models():
    import torch

    class MLP(torch.nn.Module):
        def __init__(self, sequence_length=32):
            super().__init__()
            self.network = torch.nn.Sequential(
                torch.nn.Linear(sequence_length * 6 + 3, 96), torch.nn.GELU(),
                torch.nn.Linear(96, 48), torch.nn.GELU(), torch.nn.Linear(48, 3),
            )
            torch.nn.init.zeros_(self.network[-1].bias)
            torch.nn.init.zeros_(self.network[-1].weight)

        def forward(self, sequence, extra):
            return self.network(torch.cat((sequence.flatten(1), extra), dim=1))

    class TCN(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.input = torch.nn.Conv1d(6, 32, 3, padding=1)
            self.blocks = torch.nn.ModuleList([
                torch.nn.Conv1d(32, 32, 3, padding=dilation, dilation=dilation)
                for dilation in (1, 2, 4)
            ])
            self.output = torch.nn.Linear(35, 3)
            torch.nn.init.zeros_(self.output.weight)
            torch.nn.init.zeros_(self.output.bias)

        def forward(self, sequence, extra):
            value = torch.nn.functional.gelu(self.input(sequence.transpose(1, 2)))
            for block in self.blocks:
                value = torch.nn.functional.gelu(value + block(value))
            return self.output(torch.cat((value[:, :, -1], extra), dim=1))

    class GRU(torch.nn.Module):
        recurrent_type = "gru"

        def __init__(self):
            super().__init__()
            self.recurrent = torch.nn.GRU(6, 32, batch_first=True)
            self.output = torch.nn.Linear(35, 3)
            torch.nn.init.zeros_(self.output.weight)
            torch.nn.init.zeros_(self.output.bias)

        def forward(self, sequence, extra):
            value, _ = self.recurrent(sequence)
            return self.output(torch.cat((value[:, -1], extra), dim=1))

    class LSTM(GRU):
        recurrent_type = "lstm"

        def __init__(self):
            super().__init__()
            self.recurrent = torch.nn.LSTM(6, 32, batch_first=True)

    class Transformer(torch.nn.Module):
        def __init__(self, sequence_length=32):
            super().__init__()
            self.input = torch.nn.Linear(6, 32)
            self.position = torch.nn.Parameter(torch.zeros(1, sequence_length, 32))
            layer = torch.nn.TransformerEncoderLayer(
                32, 4, 64, dropout=0.0, batch_first=True, norm_first=True
            )
            self.encoder = torch.nn.TransformerEncoder(layer, 2)
            self.output = torch.nn.Linear(35, 3)
            torch.nn.init.zeros_(self.output.weight)
            torch.nn.init.zeros_(self.output.bias)

        def forward(self, sequence, extra):
            value = self.encoder(self.input(sequence) + self.position)
            return self.output(torch.cat((value[:, -1], extra), dim=1))

    return {"mlp": MLP, "tcn": TCN, "gru": GRU, "lstm": LSTM, "transformer": Transformer}


def fit_torch_model(
    name: str,
    train: Examples,
    validation: Examples,
    output_path: Path,
    normalization: dict,
    calibrations: dict,
    epochs: int,
) -> dict:
    import torch

    torch.set_num_threads(2)
    torch.manual_seed(20261210)
    np.random.seed(20261210)
    model = _torch_models()[name]()
    optimizer = torch.optim.AdamW(model.parameters(), lr=1e-3, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, epochs)
    train_x = torch.from_numpy(train.sequence.astype(np.float32))
    train_extra = torch.from_numpy(train.extra.astype(np.float32))
    train_y = torch.from_numpy((train.residual / 0.01).astype(np.float32))
    val_x = torch.from_numpy(validation.sequence.astype(np.float32))
    val_extra = torch.from_numpy(validation.extra.astype(np.float32))
    generator = torch.Generator().manual_seed(20261210)
    loader = torch.utils.data.DataLoader(
        torch.utils.data.TensorDataset(train_x, train_extra, train_y),
        batch_size=128, shuffle=True, generator=generator,
    )
    best_rms = float("inf")
    best_epoch = 0
    history = []
    for epoch in range(1, epochs + 1):
        model.train()
        for sequence, extra, target in loader:
            optimizer.zero_grad(set_to_none=True)
            prediction = model(sequence, extra)
            loss = torch.nn.functional.smooth_l1_loss(prediction, target, beta=0.2)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 5.0)
            optimizer.step()
        scheduler.step()
        if epoch == 1 or epoch % 5 == 0 or epoch == epochs:
            model.eval()
            corrections = []
            with torch.no_grad():
                for begin in range(0, len(val_x), 1024):
                    corrections.append(model(val_x[begin : begin + 1024], val_extra[begin : begin + 1024]).numpy())
            correction = np.concatenate(corrections) * 0.01
            current = residual_metrics(validation, correction)["all"]["rms"]
            history.append({"epoch": epoch, "validation_rms_deg": current})
            if current < best_rms:
                best_rms = current
                best_epoch = epoch
                torch.save({
                    "model": name, "state_dict": model.state_dict(), "normalization": normalization,
                    "calibrations": calibrations, "sequence_length": train.sequence.shape[1],
                    "epoch": epoch,
                }, output_path)
    return {"best_epoch": best_epoch, "validation_rms_deg": best_rms, "history": history}


def predict_checkpoint(path: Path, examples: Examples) -> np.ndarray:
    import torch

    checkpoint = torch.load(path, weights_only=False)
    normalization = checkpoint["normalization"]
    normalized = copy.copy(examples)
    normalized.sequence = (examples.sequence - normalization["sequence_mean"]) / normalization["sequence_std"]
    normalized.extra = (examples.extra - normalization["extra_mean"]) / normalization["extra_std"]
    if checkpoint["model"] == "ridge":
        weights = checkpoint["weights"]
        return (flatten_examples(normalized) @ weights[:-1] + weights[-1]) * 0.01
    model = _torch_models()[checkpoint["model"]]()
    model.load_state_dict(checkpoint["state_dict"])
    model.eval()
    sequence = torch.from_numpy(normalized.sequence.astype(np.float32))
    extra = torch.from_numpy(normalized.extra.astype(np.float32))
    result = []
    with torch.no_grad():
        for begin in range(0, len(sequence), 1024):
            result.append(model(sequence[begin : begin + 1024], extra[begin : begin + 1024]).numpy())
    return np.concatenate(result) * 0.01


def train_learned(training, validation, gyro, model_dir: Path, epochs: int) -> dict:
    model_dir.mkdir(parents=True, exist_ok=True)
    train_raw = combine_examples([
        build_examples(session.devices[device], gyro[device]["affine_time"][0])
        for session in training for device in sorted(session.devices) if device in gyro
    ])
    val_raw = combine_examples([
        build_examples(session.devices[device], gyro[device]["affine_time"][0])
        for session in validation for device in sorted(session.devices) if device in gyro
    ])
    normalization, (train, val) = normalize_examples(train_raw, val_raw)
    calibrations = {
        str(device): fitted["affine_time"][0].as_dict() for device, fitted in gyro.items()
    }
    result = {
        "baseline": residual_metrics(val_raw, np.zeros_like(val_raw.residual)),
        "train_examples": len(train.sequence), "validation_examples": len(val.sequence),
        "models": {},
    }
    for regularization in (0.01, 1.0, 100.0):
        name = f"ridge{regularization:g}"
        weights, metrics = fit_ridge(train, val, regularization)
        path = model_dir / f"{name}.pt"
        import torch
        torch.save({
            "model": "ridge", "weights": weights, "normalization": normalization,
            "calibrations": calibrations, "sequence_length": train.sequence.shape[1],
        }, path)
        result["models"][name] = {"validation": metrics, "path": str(path)}
    for name in ("mlp", "tcn", "gru", "lstm", "transformer"):
        path = model_dir / f"{name}.pt"
        info = fit_torch_model(name, train, val, path, normalization, calibrations, epochs)
        metrics = residual_metrics(val_raw, predict_checkpoint(path, val_raw))
        result["models"][name] = {"validation": metrics, "path": str(path), "training": info}
    result["best_model"] = min(
        result["models"], key=lambda name: result["models"][name]["validation"]["all"]["rms"]
    )
    return result


def evaluate_learned(sessions, gyro, model_path: Path) -> dict:
    raw = combine_examples([
        build_examples(session.devices[device], gyro[device]["affine_time"][0])
        for session in sessions for device in sorted(session.devices) if device in gyro
    ])
    correction = predict_checkpoint(model_path, raw)
    return {
        "model": model_path.name,
        "baseline": residual_metrics(raw, np.zeros_like(raw.residual)),
        "corrected": residual_metrics(raw, correction),
        "examples": len(raw.sequence),
    }
