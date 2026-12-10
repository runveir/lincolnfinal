#!/usr/bin/env python3
"""Inference API for the gptask3codefinal Gaussian Process package."""

from __future__ import annotations

import json
import pickle
from functools import lru_cache
from pathlib import Path
from typing import Optional, Sequence

import numpy as np


PACKAGE_DIR = Path(__file__).resolve().parent


def _process_lidar_scan(
    ranges: Sequence[object],
    range_max: float,
    n_bins: int,
) -> np.ndarray:
    """Apply the training script's invalid-value handling and bin chunking."""
    cleaned = []
    for value in ranges:
        if value in ("__INF__", "__NEG_INF__", "__NAN__"):
            cleaned.append(range_max)
        else:
            numeric = float(value)
            if np.isnan(numeric) or np.isinf(numeric):
                cleaned.append(range_max)
            else:
                cleaned.append(min(numeric, range_max))

    cleaned_array = np.asarray(cleaned, dtype=np.float32)
    chunk_size = max(1, len(cleaned_array) // n_bins)
    bins = []
    for index in range(n_bins):
        chunk = cleaned_array[index * chunk_size:(index + 1) * chunk_size]
        bins.append(chunk.mean() if len(chunk) > 0 else range_max)
    return np.asarray(bins, dtype=np.float32)


class GPPolicy:
    """Loaded two-output GP model with preprocessing statistics."""

    def __init__(
        self,
        models: dict,
        preprocessing: dict,
        config: dict,
    ) -> None:
        self.models = models
        self.preprocessing = preprocessing
        self.config = config

    def predict_features(
        self,
        features: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Predict from one or more already-built 41-feature rows.

        Returns denormalized output means and variances; variances are in the
        squared units of each output.
        """
        features = np.asarray(features, dtype=np.float64)
        if features.ndim == 1:
            features = features.reshape(1, -1)
        expected_width = int(self.config["feature_dimension"])
        if features.ndim != 2 or features.shape[1] != expected_width:
            raise ValueError(
                f"Expected feature matrix with {expected_width} columns; "
                f"received shape {features.shape}"
            )

        x_normalized = (
            features - self.preprocessing["X_mean"]
        ) / self.preprocessing["X_std"]
        means = []
        variances = []
        for output_index, output_name in enumerate(
            self.config["output_names"]
        ):
            normalized_mean, normalized_variance = self.models[
                output_name
            ].predict(x_normalized)
            y_std = self.preprocessing["Y_std"][output_index]
            y_mean = self.preprocessing["Y_mean"][output_index]
            means.append(
                normalized_mean.reshape(-1) * y_std + y_mean
            )
            variances.append(
                normalized_variance.reshape(-1) * (y_std ** 2)
            )
        return np.column_stack(means), np.column_stack(variances)

    def predict(
        self,
        lidar_ranges: Sequence[object],
        x: float,
        y: float,
        yaw: float,
        current_linear: float,
        current_angular: float,
    ) -> tuple[float, float, float, float]:
        """Predict next linear/angular joystick velocity from one observation.

        Returns ``(linear_mean, angular_mean, linear_variance,
        angular_variance)``.
        """
        lidar = _process_lidar_scan(
            lidar_ranges,
            range_max=float(self.config["lidar"]["range_max"]),
            n_bins=int(self.config["lidar"]["n_bins"]),
        )
        features = np.concatenate([
            lidar,
            np.asarray(
                [x, y, yaw, current_linear, current_angular],
                dtype=np.float64,
            ),
        ])
        means, variances = self.predict_features(features)
        return (
            float(means[0, 0]),
            float(means[0, 1]),
            float(variances[0, 0]),
            float(variances[0, 1]),
        )


def load_model(model_dir: Optional[str | Path] = None) -> GPPolicy:
    """Load both pickled GP models and their preprocessing metadata."""
    directory = Path(model_dir) if model_dir is not None else PACKAGE_DIR
    directory = directory.resolve()

    with (directory / "gp_model.pkl").open("rb") as handle:
        models = pickle.load(handle)
    with (directory / "preprocessing.pkl").open("rb") as handle:
        preprocessing = pickle.load(handle)
    with (directory / "model_config.json").open() as handle:
        config = json.load(handle)
    return GPPolicy(models, preprocessing, config)


@lru_cache(maxsize=4)
def _cached_model(directory: str) -> GPPolicy:
    return load_model(directory)


def predict(
    lidar_ranges: Sequence[object],
    x: float,
    y: float,
    yaw: float,
    current_linear: float,
    current_angular: float,
) -> tuple[float, float, float, float]:
    """Convenience prediction using the package beside this module."""
    return _cached_model(str(PACKAGE_DIR)).predict(
        lidar_ranges,
        x,
        y,
        yaw,
        current_linear,
        current_angular,
    )
