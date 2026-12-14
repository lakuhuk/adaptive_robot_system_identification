import numpy as np
import pytest

from arm import DT


def test_caution():
    from adaptive_control import limit
    from change_detection import Reading

    def rate(state="confident", z=0, alarm=False, sd=0.01):
        return limit(Reading(1, z, alarm, state, 0.01), sd)

    assert rate() == 1
    assert rate("learning") == 0.4
    assert rate("relearning") == 0.5
    assert rate(alarm=True) == 0.25
    assert rate(z=-4) < 1 and rate(sd=0.08) < 1


@pytest.mark.parametrize("controller", ["fixed", "adaptive", "aware", "oracle"])
def test_motion(controller):
    from adaptive_control import MAX_ACCEL, TARGETS, simulate

    a = simulate(controller, "repeated", 3000)
    assert np.max(abs(a["torque"])) <= 4
    assert np.max(abs(np.diff(a["ref_speed"]) / DT)) <= MAX_ACCEL + 1e-6
    assert a["progress"][-1] == 4
    for i, target in enumerate(TARGETS):
        assert a["target"][np.flatnonzero(a["progress"] == i + 1)[0]] == pytest.approx(
            target
        )
    if controller == "oracle":
        np.testing.assert_array_equal(a["estimate"], a["mass"])
    elif controller == "aware":
        assert np.min(a["rate"]) == 0.25
    else:
        assert np.min(a["rate"]) == 1


def test_paired():
    from adaptive_control import simulate

    a, b = [simulate(name, "large", 3001) for name in ("adaptive", "aware")]
    np.testing.assert_array_equal(a["mass"], b["mass"])
    assert (
        b["time"][np.argmax(b["progress"] == 4)]
        > a["time"][np.argmax(a["progress"] == 4)]
    )


def test_missed_target_and_timeout():
    from adaptive_control import metrics, simulate

    a = simulate("oracle", "unchanged", 3000)
    assert metrics(a)["hits"] == 4
    a["error"][np.flatnonzero(a["progress"] == 1)[-1]] = 0.05
    assert metrics(a)["hits"] == 3
    a["progress"][a["progress"] == 4] = 3
    result = metrics(a)
    assert result["hits"] == 2
    assert result["duration_s"] == 12
    assert result["success"] == 0


def test_reject_unknown_controller():
    from adaptive_control import simulate

    with pytest.raises(ValueError):
        simulate("other", "large", 3000)


def test_braking_after_speed_change():
    from types import SimpleNamespace

    from adaptive_control import MAX_ACCEL, MAX_SPEED, Motion
    from change_detection import Reading

    observer = SimpleNamespace(
        log=[Reading(0, 0, False, "confident", 0.01)], sigma=0.01
    )
    motion = Motion(observer)
    for _ in range(100):
        motion.step()
    assert motion.speed == pytest.approx(MAX_SPEED)
    observer.log.append(Reading(0.2, 6, True, "uncertain", 0.01))
    for _ in range(30):
        _, _, acceleration = motion.step()
        assert abs(acceleration) <= MAX_ACCEL + 1e-6
    assert motion.speed == pytest.approx(MAX_SPEED * 0.25)
