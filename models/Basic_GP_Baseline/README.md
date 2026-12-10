# Gaussian Process Navigation Model for TIAGo-Lite

This package contains the exported, fully trained Gaussian Process (GP) regression policy for robot social navigation. The model predicts the next linear and angular velocity commands (`cmd_vel`) from 2D LiDAR range data, robot odometry/pose (x, y, yaw), and the robot's current joystick control state.

## 1. Directory Structure

- `gp_model.pkl`: Pickle containing the trained GPy regression models:
  - `model_linear`: GP regression model predicting normalized linear velocity `linear_x`.
  - `model_angular`: GP regression model predicting normalized angular velocity `angular_z`.
- `preprocessing.pkl`: Normalization statistics (`X_mean`, `X_std`, `Y_mean`, `Y_std`) and preprocessing parameters.
- `model_config.json`: Feature ordering (41 features), LiDAR binning parameters, memory window, kernel structure, and fitted hyperparameters.
- `validation.json`: Recorded training and test metrics (R², MSE, MAE).
- `test_reference.npz`: Reference test inputs and in-memory predictions for numerical verification.
- `README.md`: This integration guide.

## 2. Model Architecture & Feature Representation

- **Framework**: GPy 1.13.2
- **Kernel**: `Matern32(input_dim=41, ARD=False) + RBF(input_dim=41)`
- **Input Dimension**: 41 features
  - Features 0–35: 36 LiDAR range bins (mean ranges across chunks, clipped to max range 5.6m, invalid/inf/nan mapped to 5.6m).
  - Feature 36: Robot position $x$ (meters, in map/odom frame).
  - Feature 37: Robot position $y$ (meters, in map/odom frame).
  - Feature 38: Robot orientation $\theta$ (yaw in radians, derived as $2 \arctan2(q_z, q_w)$).
  - Feature 39: Current linear velocity $v_x$ (m/s).
  - Feature 40: Current angular velocity $\omega_z$ (rad/s).
- **Target Dimension**: 2 outputs
  - Output 0: Next target linear velocity $v_x$ (m/s).
  - Output 1: Next target angular velocity $\omega_z$ (rad/s).
- **Memory Window**: Single-step (window size = 1). The model conditions on current velocity command $(v_t, \omega_t)$ to predict $(v_{t+1}, \omega_{t+1})$.

## 3. Preprocessing Pipeline

To prepare a runtime observation vector:
1. **LiDAR scan**:
   - Replace any `inf`, `-inf`, or `NaN` range values with `5.6`.
   - Clip ranges to `min(range, 5.6)`.
   - Subdivide into 36 equal chunks: `chunk_size = len(ranges) // 36`.
   - Take the mean of each chunk.
2. **Pose**:
   - Extract position `x` and `y`.
   - Compute yaw angle: $\text{yaw} = 2 \arctan2(q_z, q_w)$.
3. **Current Velocities**:
   - Append current `linear_x` and `angular_z`.
4. **Normalization**:
   $$X_n = \frac{X - X_{\text{mean}}}{X_{\text{std}}}$$
5. **Denormalization of Predictions**:
   $$v_{\text{pred}} = v_{n,\text{pred}} \cdot Y_{\text{std}}[0] + Y_{\text{mean}}[0]$$
   $$\omega_{\text{pred}} = \omega_{n,\text{pred}} \cdot Y_{\text{std}}[1] + Y_{\text{mean}}[1]$$

## 4. Quickstart Loading Example (Python)

```python
import pickle
import numpy as np

# 1. Load model and preprocessing
with open("JSONs/gp_model/gp_model.pkl", "rb") as f:
    models = pickle.load(f)
model_linear = models["model_linear"]
model_angular = models["model_angular"]

with open("JSONs/gp_model/preprocessing.pkl", "rb") as f:
    prep = pickle.load(f)
X_mean = prep["X_mean"]
X_std = prep["X_std"]
Y_mean = prep["Y_mean"]
Y_std = prep["Y_std"]

# 2. Construct 41-dim feature vector x_raw: shape (1, 41)
# [lidar_0 ... lidar_35, x, y, yaw, curr_lin_x, curr_ang_z]
x_norm = (x_raw - X_mean) / X_std

# 3. Predict mean and variance
pred_lin_n, var_lin_n = model_linear.predict(x_norm)
pred_ang_n, var_ang_n = model_angular.predict(x_norm)

# 4. Denormalize
pred_lin = pred_lin_n[0, 0] * Y_std[0] + Y_mean[0]
pred_ang = pred_ang_n[0, 0] * Y_std[1] + Y_mean[1]
print(f"Predicted cmd_vel: v={pred_lin:.3f} m/s, w={pred_ang:.3f} rad/s")
```

## 5. Performance Metrics

- **Test Linear Velocity**: R² = 0.9575, MSE = 0.019085, MAE = 0.0805
- **Test Angular Velocity**: R² = 0.9207, MSE = 0.015890, MAE = 0.0739
- **Training Set Size**: 808 samples
- **Test Set Size**: 134 samples

## 6. Integration Notes for ROS 2 Humble TIAGo-Lite

1. **Node Rate**: The training burst subsampling rate was 3 samples interval with 0.1s sensor timestamp tolerance. Running inference at 10 Hz aligns well with this timestep.
2. **Safety Clamping**: TIAGo-Lite max linear speed is typically 1.0 m/s (or 0.5 m/s in social indoor areas), and angular speed is bounded by 1.0 rad/s. Apply saturating limits to the denormalized outputs before publishing to `/cmd_vel` or the navigation controller.
3. **GP Variance**: `var_lin_n` and `var_ang_n` give the GP uncertainty. In high-uncertainty scenarios (e.g. unknown obstacles or out-of-distribution paths), fall back to recovery or conservative navigation behaviors.
