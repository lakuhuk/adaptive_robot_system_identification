import numpy as np
import pytest
from arm import run


@pytest.mark.parametrize("method", ["Filtered", "Bayesian"])
@pytest.mark.parametrize("loads", [(0.4, 0.9), (0.9, 0.4)])
def test_high_noise(method, loads):
    kwargs = dict(loads=loads, noise=0.1, seed=84, change=5.13)
    result = run(method, **kwargs)
    assert np.max(abs(result["torque"])) <= 4
    assert np.linalg.norm(result["error"]) < np.linalg.norm(
        run(False, **kwargs)["error"]
    )
    assert np.mean(abs(result["estimate"][-500:] - loads[1])) < 0.08


def test_prior_and_information():
    a = run("Bayesian", noise=0.025)
    assert a["sigma"][0] == 0.3
    assert np.all(a["sigma"] > 0)
    assert a["sigma"][1500] < a["sigma"][0]
    assert a["estimate"][49] == 0.3
    assert a["estimate"][50] > 0.3


def test_no_lookahead():
    a = run("Bayesian", loads=(0.4, 0.9), noise=0.005)
    b = run("Bayesian", loads=(0.4, 0.2), noise=0.005)
    np.testing.assert_array_equal(a["estimate"][:3001], b["estimate"][:3001])


def test_invalid_method():
    with pytest.raises(ValueError):
        run("unknown")


def test_bayesian_static_load_and_uninformative_window():
    from estimators import Bayesian

    estimator = Bayesian(0.025, 0.002, 0.015, 0.09, 0.08)
    mass = 0.3
    for _ in range(50):
        mass = estimator.step(mass, 0.0, 0.0, 0.0)
    assert mass == 0.3
    assert estimator.sigma == pytest.approx(0.3)
    for _ in range(50):
        mass = estimator.step(mass, 0.6 * 9.81 * 0.3, 9.81 * 0.3, 0.0)
    assert mass == pytest.approx(0.6, abs=0.005)
    assert 0 < estimator.sigma < 0.3


def test_all_controllers_share_scenario():
    from benchmark import trials
    from itertools import islice

    rows = list(islice(trials(), 4))
    assert {r["controller"] for r in rows} == {
        "Fixed",
        "Adaptive",
        "Filtered",
        "Bayesian",
    }
    for field in ("seed", "noise", "initial_kg", "final_kg", "change_s"):
        assert len({r[field] for r in rows}) == 1
    assert rows[-1]["transition_sd_kg"] > 0
