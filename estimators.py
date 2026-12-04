"""Online estimators for y = phi * mass, in SI units."""

from collections import deque
import numpy as np

WINDOW = 50


class Filtered:
    sigma = None

    def __init__(self):
        self.history = deque()
        self.y = self.phi = 0.0

    def step(self, mass, y, phi):
        self.history.append((y, phi))
        self.y += y
        self.phi += phi
        if len(self.history) < WINDOW:
            return mass
        y_bar = self.y / WINDOW
        p = self.phi / WINDOW
        old_y, old_p = self.history.popleft()
        self.y -= old_y
        self.phi -= old_p
        return max(0.0, mass + 0.02 * p * (y_bar - p * mass) / (0.25 + p * p))


class Bayesian:
    def __init__(self, noise, dt, inertia, per_kg, damping):
        self.sigma = 0.3
        self.noise = noise
        self.inertia, self.per_kg = inertia, per_kg
        w = np.hanning(WINDOW)
        self.weights = w / w.sum()
        # Combined coefficients for shared velocity readings at adjacent steps.
        self.derivative = -np.diff(np.r_[0.0, self.weights, 0.0]) / dt
        self.drag = damping * np.r_[0.0, self.weights]
        self.samples = []

    def step(self, mass, y, phi, gravity_slope, measured=None):
        self.samples.append((y, phi, gravity_slope))
        if len(self.samples) < WINDOW:
            return mass
        ys, ps, slopes = np.array(self.samples).T
        self.samples.clear()
        obs = self.weights @ ys
        p = self.weights @ ps
        velocity = (self.inertia + mass * self.per_kg) * self.derivative + self.drag
        angle = mass * slopes * self.weights
        # First-order sensor noise propagation and a small torque noise floor.
        r = self.noise**2 * (velocity @ velocity + 0.01 * (angle @ angle)) + 1e-8
        return self.correct(mass, obs, p, r)

    def correct(self, mass, obs, p, r):
        prior = self.sigma**2
        residual = obs - p * mass
        if residual**2 > 25 * (p * p * prior + r):
            prior = 0.3**2
        innovation = p * p * prior + r
        self.sigma = float(np.sqrt(prior * r / innovation))
        return max(0.0, mass + prior * p * residual / innovation)
