#!/usr/bin/env python3
"""Standalone inference for the K=3 windowed sparse GP policy."""

from __future__ import annotations

import json
import pickle
from functools import lru_cache
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np


PACKAGE_DIR = Path(__file__).resolve().parent


def process_lidar_scan(
    ranges: Sequence[object],
    n_bins: int = 36,
    range_max: float = 5.6,
    pool: str = "mean",
) -> np.ndarray:
    """Port of dataset_builder.process_lidar_scan with its exact chunking."""
    cleaned = []
    for value in ranges:
        if value in ("__INF__", "__NEG_INF__", "__NAN__"):
            cleaned.append(range_max)
        else:
            numeric = float(value)
            cleaned.append(
                range_max
                if np.isnan(numeric) or np.isinf(numeric)
                else min(numeric, range_max)
            )
    cleaned = np.asarray(cleaned, dtype=np.float32)
    chunk_size = max(1, len(cleaned) // n_bins)

    bins = []
    for index in range(n_bins):
        chunk = cleaned[index * chunk_size:(index + 1) * chunk_size]
        if len(chunk) == 0:
            bins.append(range_max)
        elif pool == "mean":
            bins.append(chunk.mean())
        elif pool == "min":
            bins.append(chunk.min())
        elif pool == "mean+min":
            bins.extend((chunk.mean(), chunk.min()))
        else:
            raise ValueError(
                f"Unknown lidar_pool {pool!r}; use 'mean', 'min', or 'mean+min'"
            )
    return np.asarray(bins, dtype=np.float32)


def observation_features(
    observation: Mapping,
    config: Mapping,
) -> np.ndarray:
    """Build the 41 per-observation features in dataset_builder order.

    Required keys: lidar_ranges, x, y, yaw, linear_x, angular_z. The caller
    provides yaw in radians; when using a source quaternion, compute it as
    2*atan2(qz, qw), exactly as the training data builder does.
    """
    dataset_config = config["dataset"]
    lidar_vector = process_lidar_scan(
        observation["lidar_ranges"],
        n_bins=int(dataset_config["lidar_bins_per_observation"]),
        range_max=float(dataset_config["lidar_range_max"]),
        pool=str(dataset_config["lidar_pool"]),
    )
    return np.concatenate([
        lidar_vector,
        np.asarray([
            observation["x"],
            observation["y"],
            observation["yaw"],
            observation["linear_x"],
            observation["angular_z"],
        ]),
    ])


def construct_features(
    history: Sequence[Mapping],
    config: Mapping,
) -> np.ndarray:
    """Concatenate K+1 consecutive observations, oldest to current."""
    expected = int(config["dataset"]["k"]) + 1
    if len(history) != expected:
        raise ValueError(
            f"K={config['dataset']['k']} requires exactly {expected} observations "
            "(oldest to current); received {len(history)}"
        )
    return np.concatenate([
        observation_features(observation, config)
        for observation in history
    ]).astype(np.float64, copy=False)


class SparseGPPolicy:
    def __init__(
        self,
        models: Mapping,
        preprocessing: Mapping,
        config: Mapping,
    ) -> None:
        self.models = dict(models)
        self.preprocessing = dict(preprocessing)
        self.config = dict(config)

    def predict_features(
        self,
        features: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Predict from one feature row or a matrix of unnormalized rows."""
        features = np.asarray(features, dtype=np.float64)
        if features.ndim == 1:
            features = features.reshape(1, -1)
        expected_width = int(self.config["feature_dimension"])
        if features.ndim != 2 or features.shape[1] != expected_width:
            raise ValueError(
                f"Expected feature matrix with {expected_width} columns; "
                f"received shape {features.shape}"
            )
        normalized = (
            features - self.preprocessing["X_mean"]
        ) / self.preprocessing["X_std"]

        means = []
        variances = []
        for index, name in enumerate(self.config["output_names"]):
            mean_n, variance_n = self.models[name].predict(normalized)
            scale = self.preprocessing["Y_std"][index]
            means.append(
                mean_n.reshape(-1) * scale
                + self.preprocessing["Y_mean"][index]
            )
            variances.append(variance_n.reshape(-1) * scale**2)
        return np.column_stack(means), np.column_stack(variances)

    def predict(
        self,
        history: Sequence[Mapping],
    ) -> tuple[float, float, float, float]:
        """Return linear mean, angular mean, and their marginal variances."""
        features = construct_features(history, self.config)
        means, variances = self.predict_features(features)
        return (
            float(means[0, 0]),
            float(means[0, 1]),
            float(variances[0, 0]),
            float(variances[0, 1]),
        )


def load_model(model_dir: str | Path | None = None) -> SparseGPPolicy:
    """Load exported GP models, normalization data, and model configuration."""
    directory = Path(model_dir) if model_dir is not None else PACKAGE_DIR
    directory = directory.resolve()
    with (directory / "gp_model.pkl").open("rb") as handle:
        models = pickle.load(handle)
    with (directory / "preprocessing.pkl").open("rb") as handle:
        preprocessing = pickle.load(handle)
    with (directory / "model_config.json").open() as handle:
        config = json.load(handle)
    return SparseGPPolicy(models, preprocessing, config)


@lru_cache(maxsize=4)
def _cached_model(directory: str) -> SparseGPPolicy:
    return load_model(directory)


def predict(
    history: Sequence[Mapping],
) -> tuple[float, float, float, float]:
    """Convenience API that loads the package model once and reuses it."""
    return _cached_model(str(PACKAGE_DIR)).predict(history)
