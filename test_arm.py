import numpy as np
import pytest
import arm


def test_static_torque():
    # A horizontal 30 cm arm with a 600 g load.
    estimate = 0.3
    for _ in range(500):
        estimate = arm.update(estimate, 0.6 * 9.81 * 0.3, np.pi / 2, 0, 0)
    assert estimate == pytest.approx(0.6, abs=0.001)
    assert arm.update(0.3, 0, 0, 0, 0) == 0.3


@pytest.mark.parametrize("loads", [(0.4, 0.9), (0.9, 0.4), (0.6, 0.6)])
def test_tracking(loads):
    fixed = arm.run(False, loads)
    adaptive = arm.run(True, loads)
    np.testing.assert_array_equal(fixed["target"], adaptive["target"])
    assert np.ptp(fixed["estimate"]) == 0
    for trace in [fixed, adaptive]:
        assert max(abs(trace["torque"])) <= 4
    for half, mass in enumerate(loads):
        segment = slice(half * 3000 + 1000, (half + 1) * 3000)
        np.testing.assert_allclose(adaptive["estimate"][segment], mass, atol=0.01)
        assert np.linalg.norm(adaptive["error"][segment]) < np.linalg.norm(
            fixed["error"][segment]
        )


def test_invalid_mass():
    with pytest.raises(ValueError):
        arm.run(True, (0.4, -0.2))
