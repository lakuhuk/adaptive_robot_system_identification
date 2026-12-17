"""Rate-limited reference motion. Target checks use true angles only after a run."""

from math import ceil, copysign, sqrt

import numpy as np

from arm import DT, LIMIT, run
from calibration import scenario
from change_detection import Observer

CONTROLLERS = ("fixed", "adaptive", "aware", "oracle")
START = 0.35
TARGETS = (1.55, 0.18, 1.48, 0.10)
MAX_SPEED = 0.68
MAX_ACCEL = 14.0
HOLD = round(0.35 / DT)
DWELL = round(0.1 / DT)


def limit(reading, sd):
    if reading is None:
        return 0.4
    if reading.alarm or reading.state == "uncertain":
        return 0.25
    if reading.state == "learning":
        return 0.4
    if reading.state == "relearning" or sd >= 0.025 or abs(reading.z) >= 3:
        return 0.5
    return 1.0


class Motion:
    def __init__(self, observer):
        self.observer = observer
        self.position = START
        self.speed = 0.0
        self.hold = self.index = 0
        self.history = []

    hold_steps = HOLD

    def increment(self, rate, delta):
        return MAX_ACCEL * DT

    def step(self):
        rate = 1.0
        if self.observer is not None:
            log = self.observer.log
            rate = limit(log[-1] if log else None, self.observer.sigma)
        x, v = self.position, self.speed
        self.history.append((rate, v, self.index))
        if self.index == len(TARGETS):
            return x, 0.0, 0.0
        delta = TARGETS[self.index] - x
        dv = self.increment(rate, delta)
        if abs(delta) < 1e-10:
            self.speed = 0.0
            self.hold += 1
            if self.hold == self.hold_steps:
                self.index += 1
                self.hold = 0
        else:
            # Discrete braking distance for n steps at maximum deceleration.
            n = ceil((sqrt(1 + 8 * abs(delta) / (dv * DT)) - 1) / 2)
            braking = abs(delta) / (n * DT) + (n - 1) * dv / 2
            wanted = copysign(min(MAX_SPEED * rate, braking), delta)
            self.speed = max(v - dv, min(v + dv, wanted))
            self.position += self.speed * DT
        return x, v, (self.speed - v) / DT


def simulate(controller, case, seed, planner=Motion):
    if controller not in CONTROLLERS:
        raise ValueError(controller)
    args, _ = scenario(case, seed)
    observer = (
        Observer("cusum", args["noise"])
        if controller in ("adaptive", "aware")
        else False
    )
    motion = planner(observer if controller == "aware" else None)
    a = run(
        observer,
        (args.pop("initial"),),
        motion=motion,
        oracle=controller == "oracle",
        **args,
    )
    a["rate"], a["ref_speed"], a["progress"] = np.array(motion.history).T
    if observer:
        a["states"] = ["learning"] + [item.state for item in observer.log]
    return a


def metrics(a):
    angle = a["target"] - a["error"]
    hits = 0
    overshoot = 0.0
    previous = START
    for i, target in enumerate(TARGETS):
        leg = angle[a["progress"] == i]
        if len(leg):
            overshoot = max(
                overshoot, np.max((leg - target) * np.sign(target - previous))
            )
        previous = target
        if np.any(a["progress"] == i + 1) and np.all(
            abs(leg[-DWELL:] - target) <= np.deg2rad(2)
        ):
            hits += 1
    done = np.flatnonzero(a["progress"] == 4)
    stop = done[0] if len(done) else len(angle)
    error = np.degrees(a["error"][:stop])
    torque = abs(a["torque"][:stop])
    slow = a["rate"][:stop] < 1
    return {
        "hits": hits,
        "success": int(hits == 4),
        "duration_s": stop * DT,
        "peak_deg": max(abs(error)),
        "rmse_deg": np.sqrt(np.mean(error**2)),
        "peak_nm": max(torque),
        "saturation_pct": 100 * np.mean(torque >= LIMIT),
        "overshoot_deg": np.degrees(overshoot),
        "slow_s": DT * slow.sum(),
        "interventions": int(slow[0]) + int(np.sum(slow[1:] & ~slow[:-1])),
    }
