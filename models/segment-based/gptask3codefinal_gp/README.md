# gptask3codefinal Gaussian Process policy

This is a portable inference package containing the two trained Gaussian
Process Regression models from `gptask3codefinal.py`, their normalization
statistics, and held-out verification data. Inference does not import or
execute the original training script and does not need the training JSON files.

## What it predicts

Given a LiDAR scan, planar pose, yaw, and the current joystick velocities, the
model predicts the **next** linear and angular joystick velocities.

The input feature vector has exactly 41 values in this order:

1. 36 LiDAR distance bins in metres.
2. Pose `x` and `y` in metres.
3. `yaw` in radians.
4. Current linear velocity in metres/second.
5. Current angular velocity in radians/second.

Outputs are next linear velocity (m/s) and next angular velocity (rad/s).
Inputs must be in the same frame and units as the source training JSON.

## Install

Use Python 3.12 and install the pinned runtime dependencies:

```bash
python -m pip install -r requirements.txt
```

The models are pickled GPy objects. The pinned compatible GPy, NumPy, SciPy,
and paramz versions should be used when loading them.

## Inference

From this directory:

```python
from inference import load_model

policy = load_model()
lidar_ranges = [2.0] * 360  # replace with one raw scan from the sensor
linear, angular, linear_variance, angular_variance = policy.predict(
    lidar_ranges=lidar_ranges,
    x=0.4,
    y=-0.2,
    yaw=0.1,
    current_linear=0.15,
    current_angular=0.02,
)
print(linear, angular, linear_variance, angular_variance)
```

`inference.predict(lidar_ranges, x, y, yaw, current_linear,
current_angular)` is also available as a convenience function that loads and
caches the model from the package directory.

The model retains the source script's scan chunking behavior. Supply a scan
with the same number and angular ordering of ranges as the training sensor;
the 360-value example only illustrates the expected raw-scan form.

The returned variances are marginal predictive variances in squared output
units (m²/s² for linear velocity and rad²/s² for angular velocity). Larger
values indicate greater model uncertainty; they are not standard deviations.
Take their square roots for standard deviations.

## LiDAR behavior and portability

Invalid `Infinity`, `-Infinity`, and `NaN` values map to 5.6 m. Values above
5.6 m are clamped. Binning intentionally preserves the original implementation:
the chunk size is `max(1, len(ranges) // 36)`, and values after the first 36
chunks are ignored when the input length is not divisible by 36. Empty bins are
filled with 5.6 m. Do not substitute a different scan resampling method.

To transfer the model, copy or extract this complete directory on the target
machine, install `requirements.txt`, and run inference from the extracted
directory. The GP pickles and `preprocessing.pkl` are included; the original
JSON files and training script are not required.

## Training and evaluation assumptions

The source pipeline uses segment-keyed pose, LiDAR, and joystick JSON; sorts
records within each segment by timestamp; associates the nearest pose and scan
to each current joystick record within 0.1 s; detects bursts using the strict
0.05 velocity threshold; drops bursts shorter than two records; samples every
third record within each burst; and pairs current input with the next sampled
joystick command within the same burst. The split is by segment using an 80:20
ratio and seed 42. Means and standard deviations are fit on training rows only.
Each normalized output is fitted by a separate RBF GPy GP initialized with
variance 3.0 and lengthscale 1.0, optimized using the original
`model.optimize(messages=True)` call.

Pose x/y are used as supplied (absolute map-frame coordinates); the original
script does not subtract a pose origin. Performance and uncertainty depend on
the original robot, coordinate frame, LiDAR scan geometry, and data
distribution. No out-of-distribution guarantees are made.

## Included files

- `gp_model.pkl`: both optimized regression models.
- `preprocessing.pkl`: input/output means, standard deviations, and inference
  parameters.
- `model_config.json`: feature, LiDAR, kernel, and training configuration.
- `validation.json`: actual train/test counts, metrics, and export parity.
- `test_reference.npz`: held-out raw inputs, targets, means, and variances.
- `inference.py`: standalone inference API.
- `tests/test_inference.py`: package and prediction regression tests.

Run the automated checks with `python -m pytest -q` after installing the
optional `pytest` test dependency.
