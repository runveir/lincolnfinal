"""Minimal usage example for the exported 3-step GP package."""

from inference import load_model


policy = load_model()
history = [
    {
        "lidar_ranges": [2.0] * 360,
        "x": 1.0,
        "y": 2.0,
        "yaw": 0.1,
        "linear_x": 0.2,
        "angular_z": 0.0,
    }
    for _ in range(4)
]

linear, angular, linear_variance, angular_variance = policy.predict(history)
print("next linear velocity:", linear)
print("next angular velocity:", angular)
print("linear predictive variance:", linear_variance)
print("angular predictive variance:", angular_variance)
