"""Acceleration scheduling and causal smoothing of a point-to-point reference."""

from collections import deque
from math import ceil

from adaptive_control import HOLD, MAX_ACCEL, START, Motion, simulate
from arm import DT

WINDOW = 25
FRACTION = {0.4: 0.30, 1.0: 1.0, 0.25: 0.20, 0.5: 0.40}


class Scheduled(Motion):
    def increment(self, rate, delta):
        dv = FRACTION[rate] * MAX_ACCEL * DT
        # A lower cap can arrive too late to stop. Preserve the hard braking limit.
        v = abs(self.speed)
        n = max(0, ceil(v / dv) - 1)
        distance = DT * (n * v - dv * n * (n + 1) / 2)
        return MAX_ACCEL * DT if distance > abs(delta) + 1e-12 else dv


class Smooth(Scheduled):
    # Keep the full stationary hold after the moving average has settled.
    hold_steps = HOLD + WINDOW - 1

    def __init__(self, observer):
        super().__init__(observer)
        self.window = deque([(START, 0.0, 0.0)] * WINDOW)
        self.total = [WINDOW * START, 0.0, 0.0]

    def step(self):
        point = super().step()
        old = self.window.popleft()
        self.window.append(point)
        for i in range(3):
            self.total[i] += point[i] - old[i]
        x, v, a = (s / WINDOW for s in self.total)
        rate, _, index = self.history[-1]
        self.history[-1] = (rate, v, index)
        return x, v, a


def transport(name, case, seed):
    planners = {"acceleration": Scheduled, "smooth": Smooth}
    if name in planners:
        return simulate("aware", case, seed, planner=planners[name])
    return simulate(name, case, seed)
