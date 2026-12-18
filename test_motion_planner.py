import numpy as np
import pytest

from adaptive_control import MAX_ACCEL, TARGETS, metrics
from arm import DT


@pytest.mark.parametrize("name", ["acceleration", "smooth"])
@pytest.mark.parametrize("case", ["repeated", "ramp", "unchanged"])
def test_motion(name, case):
    from motion_planner import transport

    a = transport(name, case, 3000)
    accel = np.diff(a["ref_speed"]) / DT
    assert max(abs(accel)) <= MAX_ACCEL + 1e-6
    assert max(abs(a["torque"])) <= 4
    assert metrics(a)["hits"] == 4
    if name == "smooth":
        assert max(abs(np.diff(accel, prepend=0) / DT)) <= 560.001
    else:
        assert accel[0] == pytest.approx(0.30 * MAX_ACCEL)
    for i, target in enumerate(TARGETS):
        leg = a["target"][a["progress"] == i]
        assert leg[-1] == pytest.approx(target)
        assert np.min(np.diff(leg) * (-1) ** i) > -1e-9


def test_phases():
    from motion_benchmark import phases

    v = np.array([0.0, 0.1, 0.1, 0.05, 0.0, 0.0])
    masks = phases(v)
    assert np.all(sum(masks.values()) == 1)
    assert [mask.sum() for mask in masks.values()] == [1, 1, 2, 1]


def test_torque_accounting():
    from motion_benchmark import measure
    from motion_planner import transport

    trace = transport("aware", "large", 3002)
    row = measure(trace)
    phases = ("accelerate", "brake", "cruise", "hold")
    assert sum(row[p + "_steps"] for p in phases) * DT == pytest.approx(
        row["duration_s"]
    )
    assert sum(row[p + "_effort"] for p in phases) == pytest.approx(row["effort"])
    assert row["rms_nm"] ** 2 * row["duration_s"] == pytest.approx(row["effort"])
    assert row["min_headroom_nm"] == pytest.approx(4 - row["peak_nm"])


def test_late_speed_drop_preserves_stop():
    from types import SimpleNamespace

    from change_detection import Reading
    from motion_planner import Scheduled

    observer = SimpleNamespace(
        log=[Reading(0, 0, False, "confident", 0.01)], sigma=0.01
    )
    motion = Scheduled(observer)
    while TARGETS[0] - motion.position > 0.03:
        motion.step()
    observer.log.append(Reading(1, 7, True, "uncertain", 0.1))
    for _ in range(250):
        angle, _, accel = motion.step()
        assert abs(accel) <= MAX_ACCEL + 1e-6
        assert angle <= TARGETS[0] + 1e-8
        if motion.index == 1:
            break
    assert motion.index == 1
