"""Window-level diagnostics. No payload or event time enters the observer."""

from dataclasses import dataclass
from math import sqrt

import numpy as np

from arm import DAMPING, DT, INERTIA, PER_KG, run
from estimators import WINDOW, Bayesian


class Detector:
    def __init__(self, method):
        if method not in ("threshold", "cusum"):
            raise ValueError("Unknown detector")
        self.method = method
        self.up = self.down = 0.0

    def check(self, z):
        if self.method == "threshold":
            return abs(z) > 5
        self.up = max(0.0, self.up + z - 0.75)
        self.down = max(0.0, self.down - z - 0.75)
        if max(self.up, self.down) > 6:
            self.up = self.down = 0.0
            return True
        return False


@dataclass
class Reading:
    time: float
    z: float
    alarm: bool
    state: str
    noise: float


class Observer(Bayesian):
    def __init__(self, method, noise):
        super().__init__(noise, DT, INERTIA, PER_KG, DAMPING)
        self.detector = Detector("threshold" if method == "robust" else method)
        self.enhanced = method != "threshold"
        self.log = []
        self.angles = []
        self.quiet = 0
        self.changed = False

    def step(self, mass, y, phi, slope, measured):
        if self.enhanced:
            self.angles.append(measured)
            if len(self.angles) == WINDOW:
                # A second difference of white angle noise has six times its variance.
                rough = 10 * np.sqrt(np.mean(np.diff(self.angles, n=2) ** 2) / 6)
                self.noise = max(0.001, 0.8 * self.noise + 0.2 * rough, 0.8 * rough)
                self.angles.clear()
        return super().step(mass, y, phi, slope)

    def correct(self, mass, obs, p, r):
        if self.enhanced:
            self.sigma = sqrt(self.sigma**2 + (0.025 * self.noise) ** 2)
        z = (obs - p * mass) / sqrt(p * p * self.sigma**2 + r)
        alarm = self.detector.check(z)
        if self.enhanced:
            if alarm:
                # A mixed window gives a useful direction but uncertain magnitude.
                self.sigma = 0.3
            v = self.sigma**2
            innovation = p * p * v + r
            estimate = max(0.0, mass + v * p * (obs - p * mass) / innovation)
            self.sigma = sqrt(v * r / innovation)
            if alarm:
                self.sigma = max(0.10, self.sigma)
        else:
            estimate = super().correct(mass, obs, p, r)
        self.changed |= alarm
        self.quiet = 0 if alarm else self.quiet + 1
        if alarm:
            state = "uncertain"
        elif self.quiet >= 4 and self.sigma < 0.025:
            state = "confident"
        else:
            state = "relearning" if self.changed else "learning"
        self.log.append(
            Reading((len(self.log) + 1) * WINDOW * DT, z, alarm, state, self.noise)
        )
        return estimate


def simulate(method, initial, schedule, noise, seed, change=6.0, noise_after=None):
    observer = Observer(method, noise)
    trace = run(
        observer,
        (initial,),
        schedule=schedule,
        noise=noise,
        seed=seed,
        change=change,
        noise_after=noise_after,
    )
    return trace, observer.log
