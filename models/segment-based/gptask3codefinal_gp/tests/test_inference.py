import sys
import subprocess
from pathlib import Path

import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR))

import inference


def test_reloaded_model_matches_heldout_reference():
    policy = inference.load_model()
    with np.load(PACKAGE_DIR / "test_reference.npz") as reference:
        means, variances = policy.predict_features(reference["X_test"])
        np.testing.assert_allclose(means, reference["Y_pred"], rtol=0, atol=1e-12)
        np.testing.assert_allclose(
            variances, reference["Y_variance"], rtol=0, atol=1e-12
        )
        np.testing.assert_allclose(reference["Y_test"].shape, (len(means), 2))


def test_public_predict_uses_training_lidar_bins_and_feature_order():
    policy = inference.load_model()
    with np.load(PACKAGE_DIR / "test_reference.npz") as reference:
        row = reference["X_test"][0]
        result = policy.predict(
            row[:36],
            row[36],
            row[37],
            row[38],
            row[39],
            row[40],
        )
        means, variances = policy.predict_features(row)

    np.testing.assert_allclose(result[:2], means[0], rtol=0, atol=1e-12)
    np.testing.assert_allclose(result[2:], variances[0], rtol=0, atol=1e-12)
    assert "gptask3codefinal" not in sys.modules


def test_module_level_predict_matches_loaded_policy():
    policy = inference.load_model()
    row = np.zeros(41, dtype=np.float64)
    row[:36] = 5.6
    expected = policy.predict(
        row[:36], row[36], row[37], row[38], row[39], row[40]
    )
    actual = inference.predict(
        row[:36], row[36], row[37], row[38], row[39], row[40]
    )
    np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-12)


def test_inference_loads_in_isolated_process_without_training_script(tmp_path):
    snippet = (
        "import sys; "
        f"sys.path.insert(0, {str(PACKAGE_DIR)!r}); "
        "import inference; "
        "policy = inference.load_model(); "
        "assert 'gptask3codefinal' not in sys.modules; "
        "print(policy.predict([5.6] * 36, 0.0, 0.0, 0.0, 0.0, 0.0))"
    )
    result = subprocess.run(
        [sys.executable, "-I", "-c", snippet],
        cwd=tmp_path,
        check=True,
        capture_output=True,
        text=True,
    )
    assert result.stdout.strip()
