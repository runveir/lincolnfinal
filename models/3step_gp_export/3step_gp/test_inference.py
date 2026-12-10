"""Regression and portability tests for the exported model."""

import subprocess
import sys
from pathlib import Path

import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PACKAGE_DIR))

import inference


def test_reloaded_models_match_heldout_reference():
    policy = inference.load_model()
    with np.load(PACKAGE_DIR / "test_reference.npz") as reference:
        means, variances = policy.predict_features(reference["X_test"])
        np.testing.assert_allclose(
            means, reference["Y_pred"], rtol=0.0, atol=1e-12
        )
        np.testing.assert_allclose(
            variances, reference["Y_variance"], rtol=0.0, atol=1e-12
        )
        assert reference["X_test"].shape[1] == 164
        assert reference["Y_test"].shape == (len(means), 2)


def test_history_construction_is_oldest_to_current_and_exactly_four():
    policy = inference.load_model()
    history = [
        {
            "lidar_ranges": [float(step)] * 36,
            "x": float(step + 10),
            "y": float(step + 20),
            "yaw": float(step + 30),
            "linear_x": float(step + 40),
            "angular_z": float(step + 50),
        }
        for step in range(4)
    ]
    features = inference.construct_features(history, policy.config)
    assert features.shape == (164,)
    for step in range(4):
        begin = step * 41
        assert np.all(features[begin:begin + 36] == step)
        np.testing.assert_array_equal(
            features[begin + 36:begin + 41],
            [step + 10, step + 20, step + 30, step + 40, step + 50],
        )


def test_history_count_and_lidar_pooling_contract():
    policy = inference.load_model()
    observation = {
        "lidar_ranges": [1.0, 3.0, 5.0],
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
        "linear_x": 0.0,
        "angular_z": 0.0,
    }
    features = inference.observation_features(observation, policy.config)
    assert features.shape == (41,)
    np.testing.assert_allclose(features[:3], [1.0, 3.0, 5.0])
    np.testing.assert_allclose(features[3:36], 5.6, rtol=0.0, atol=1e-7)
    try:
        inference.construct_features([observation] * 3, policy.config)
    except ValueError as exc:
        assert "exactly 4 observations" in str(exc)
    else:
        raise AssertionError("three observations must be rejected for K=3")


def test_inference_does_not_import_training_files():
    snippet = (
        "import sys; "
        f"sys.path.insert(0, {str(PACKAGE_DIR)!r}); "
        "import inference; "
        "assert '3step' not in sys.modules; "
        "assert 'dataset_builder' not in sys.modules; "
        "policy=inference.load_model(); "
        "print(policy.config['feature_dimension'])"
    )
    result = subprocess.run(
        [sys.executable, "-I", "-c", snippet],
        check=True,
        capture_output=True,
        text=True,
    )
    assert result.stdout.strip() == "164"
