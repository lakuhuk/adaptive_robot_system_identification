import numpy as np
import pytest

from arm import run


def test_persistent_evidence():
    from change_detection import Detector

    for sign in (-1, 1):
        single, cumulative = Detector("threshold"), Detector("cusum")
        assert not any(single.check(sign * 2) for _ in range(8))
        assert any(cumulative.check(sign * 2) for _ in range(8))
        assert not cumulative.check(0)
        assert single.check(sign * 6)
    with pytest.raises(ValueError):
        Detector("other")


def test_alternating_noise():
    from change_detection import Detector

    d = Detector("cusum")
    assert not any(d.check(z) for z in [2, -2] * 40)


def test_schedule():
    a = run(True, schedule=[(2, 0.7), (5, 0.2)], noise_after=0.1)
    assert a["mass"][[999, 1000, 2499, 2500]].tolist() == [0.4, 0.7, 0.7, 0.2]
    with pytest.raises(ValueError):
        run(True, schedule=[(3, 0.4), (2, 0.5)])


def test_relearn_without_future_information():
    from change_detection import simulate

    a, log = simulate("cusum", 0.4, [(5.13, 0.9)], 0.025, 8)
    b, stable = simulate("cusum", 0.4, [], 0.025, 8)
    np.testing.assert_array_equal(a["estimate"][:2566], b["estimate"][:2566])
    assert not any(r.alarm for r in stable)
    first = next(r for r in log if r.alarm)
    assert 5.13 <= first.time <= 5.4
    assert first.state == "uncertain"
    assert log[-1].state == "confident"
    assert abs(a["estimate"][-1] - 0.9) < 0.03


def test_original_threshold_preserved():
    from change_detection import simulate

    a, _ = simulate("threshold", 0.4, [(6, 0.9)], 0.1, 4)
    b = run("Bayesian", noise=0.1, seed=4)
    np.testing.assert_array_equal(a["estimate"], b["estimate"])


def test_noise_shift_is_estimated_from_measurements():
    from change_detection import simulate

    _, log = simulate("robust", 0.5, [], 0.005, 42, noise_after=0.1)
    assert log[50].noise < 0.01 and log[80].noise > 0.07


def test_event_matching():
    from calibration import match

    delays, extras = match([3, 6, 9], [2.9, 3.1, 3.2, 7.2, 9.3])
    assert delays == pytest.approx([0.1, None, 0.3])
    assert extras == 3
