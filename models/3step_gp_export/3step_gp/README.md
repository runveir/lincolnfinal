# 3step windowed Sparse GP model

This directory is a standalone inference package for the two Sparse
Gaussian-Process regression models trained by `3step.py`. Runtime inference
loads only the exported artifacts in this directory; it does not import
`3step.py`, `dataset_builder.py`, or the original JSON datasets.

## What the model predicts

Given a short observation history, the model predicts the **next** joystick
linear velocity (m/s) and angular velocity (rad/s), plus each prediction's
marginal predictive variance.

## Exact K=3 history and feature order

In `dataset_builder.build_dataset`, `k=3` iterates the current aligned index
`t` from 3 and concatenates `feats[t-3], feats[t-2], feats[t-1], feats[t]`.
Therefore the trained input needs **four consecutive aligned observations**,
oldest to current (not three). The target is the joystick command at the
following aligned observation `t+1`.

Pass `history` as a Python sequence of exactly four mappings. Every mapping
contains:

```python
{
    "lidar_ranges": [...],  # raw ordered sensor ranges, metres
    "x": 1.0,              # pose x, metres, same frame as training
    "y": 2.0,              # pose y, metres, same frame as training
    "yaw": 0.1,            # radians
    "linear_x": 0.2,       # current linear joystick command, m/s
    "angular_z": 0.0       # current angular joystick command, rad/s
}
```

Each observation is transformed into 41 features in this exact order:

1. 36 LiDAR mean-pooling bins.
2. Pose `x`, `y`, and `yaw`.
3. Current `linear_x`, `angular_z`.

The four 41-value observations are concatenated oldest-to-current, for
**164 features**. Given a raw quaternion, calculate yaw as
`2 * atan2(qz, qw)` before passing it. Input observations should be aligned
and sampled according to the same data preparation conventions as training:
records sorted within segments; nearest pose and LiDAR within 0.1 s; no burst
filtering; next command target from the next aligned record.

## LiDAR pooling

Invalid `Infinity`, `-Infinity`, and `NaN` values map to 5.6 m; finite values
are clamped at 5.6 m. The 36 bins use the original
`chunk_size = max(1, len(ranges) // 36)` and take the **mean** of each chunk.
Remainder values beyond the first 36 chunks are ignored exactly as in the
builder. Empty bins are set to 5.6 m. Keep the sensor's range ordering and
array length consistent with training.

## Load and predict

Install the pinned dependencies with Python 3.12. These versions match the
environment recorded in the completed training checkpoints:

```bash
python -m pip install -r requirements.txt
```

Then from this directory:

```python
from inference import load_model

policy = load_model()
linear, angular, linear_var, angular_var = policy.predict(history)
```

See `example.py` for a complete executable example. `predict(history)` is
also exported at module level and loads/caches the package model.

Means are in the target velocity units (m/s and rad/s). Variances are in
squared units (m²/s² and rad²/s²); they are marginal predictive variances,
not standard deviations. Square-root them to obtain standard deviations.

## Training methodology and limitations

The saved models reproduce the source pipeline: K=3, mean LiDAR pooling,
`USE_BURSTS=False`, segment-wise 80:20 split with seed 42, train-only
normalization with 1e-8 added to standard deviations, and two independent
SparseGPRegression models. The linear model uses 100 random inducing points
from the complete normalized training rows. The angular model oversamples
active training targets (`abs(angular target) > 0.05`) by six, then chooses
inducing points separately from active and inactive training rows. It uses an
ARD RBF kernel initialized at sqrt(input dimension), falling back to a
non-ARD RBF only if the ARD objective is non-finite. See `model_config.json`
and `validation.json` for actual trained settings and metrics.

The model assumes that incoming four-observation histories have the same
coordinate frame, sensor range order/length, timing/alignment, and units as
training data. The original source has no special handling for missing
segments or out-of-distribution inputs. Predictive uncertainty is model-based
and is not a safety guarantee.

## Transfer

Copy this entire directory (or extract `3step_gp_export.zip`) on another
machine, install `requirements.txt`, and load with `inference.load_model()`.
No training script or raw dataset is needed for inference. Pickled GPy models
should be loaded with the pinned compatible versions in the requirements.

## Files

- `gp_model.pkl`: both trained SparseGPRegression models.
- `preprocessing.pkl`: X/Y means and standard deviations and preprocessing
  parameters.
- `model_config.json`: feature and model configuration, including final
  kernels and fallback status.
- `validation.json`: data statistics, counts, metrics, and parity results.
- `test_reference.npz`: real held-out inputs, targets, means, and variances.
- `inference.py`: standalone input construction and prediction implementation.
- `test_inference.py`: automated package regression tests.
- `example.py`: minimal collaborator usage example.
