"""One hinge, two controllers, one unknown payload. SI units throughout."""

from math import sin, cos, pi, isfinite
from pathlib import Path

import mujoco as mj
import numpy as np

DT = 0.002
LENGTH = 0.30
RADIUS = 0.02
INERTIA = 0.015  # known rotor inertia
PER_KG = LENGTH**2 + 0.4 * RADIUS**2  # solid sphere about hinge
DAMPING = 0.08
LIMIT = 4.0
CHANGE = 6.0


def model(mass):
    if not isfinite(mass) or mass <= 0:
        raise ValueError("Payload mass must be positive and finite")
    return mj.MjModel.from_xml_string(f"""
    <mujoco>
      <option timestep="{DT}" gravity="0 0 -9.81" integrator="Euler"/>
      <worldbody>
        <body>
          <joint name="hinge" axis="0 1 0" armature="{INERTIA}" damping="{DAMPING}"/>
          <geom type="capsule" fromto="0 0 0 0 0 -{LENGTH}" size=".008" mass="0"/>
          <geom type="sphere" pos="0 0 -{LENGTH}" size="{RADIUS}" mass="{mass}"/>
        </body>
      </worldbody>
      <actuator><motor joint="hinge" ctrlrange="-{LIMIT} {LIMIT}"/></actuator>
    </mujoco>""")


def gravity(angle):
    return 9.81 * LENGTH * sin(angle)


def update(estimate, torque, angle, velocity, acceleration):
    # Normalized least-mean-squares update. Weak excitation gives a small update.
    phi = PER_KG * acceleration + gravity(angle)
    load_torque = torque - INERTIA * acceleration - DAMPING * velocity
    residual = load_torque - phi * estimate
    return max(0.0, estimate + 0.02 * phi * residual / (0.25 + phi**2))


def run(adaptive, loads=(0.4, 0.9)):
    estimate = 0.3
    angle, velocity = 0.8, 0.35 * pi
    rows = []
    for half, mass in enumerate(loads):
        # Swap only the plant. Preserve joint state and the controller's estimate.
        plant = model(mass)
        state = mj.MjData(plant)
        state.qpos[0], state.qvel[0] = angle, velocity
        for k in range(round(CHANGE / DT)):
            t = half * CHANGE + k * DT
            target = 0.8 + 0.35 * sin(pi * t)
            desired_speed = 0.35 * pi * cos(pi * t)
            desired_accel = -0.35 * pi**2 * sin(pi * t)
            error = target - angle
            feedback = 14 * error + 1.7 * (desired_speed - velocity)
            feedforward = (
                (INERTIA + estimate * PER_KG) * desired_accel
                + DAMPING * desired_speed
                + estimate * gravity(angle)
            )
            torque = min(LIMIT, max(-LIMIT, feedback + feedforward))
            rows.append((t, target, error, mass, estimate, torque))
            state.ctrl[0] = torque
            mj.mj_step(plant, state)
            next_velocity = state.qvel[0]
            if adaptive:
                # MuJoCo Euler integrates joint damping implicitly at the new velocity.
                estimate = update(
                    estimate,
                    torque,
                    angle,
                    next_velocity,
                    (next_velocity - velocity) / DT,
                )
            angle, velocity = state.qpos[0], next_velocity
    return dict(
        zip(["time", "target", "error", "mass", "estimate", "torque"], np.array(rows).T)
    )


def main():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fixed, adaptive = run(False), run(True)
    t = adaptive["time"]
    fig, (mass, error) = plt.subplots(
        2, 1, figsize=(9, 5.5), sharex=True, layout="constrained"
    )
    mass.plot(t, adaptive["mass"], "k--", label="Actual payload")
    for name, trace, color in [
        ("Fixed", fixed, "#bf502a"),
        ("Adaptive", adaptive, "#087879"),
    ]:
        mass.plot(t, trace["estimate"], color=color, label=name)
        degrees = np.degrees(trace["error"])
        error.plot(t, degrees, color=color, label=name)
        print(f"{name} tracking RMSE = {np.sqrt(np.mean(degrees**2)):.3f} degrees")
    after = t >= CHANGE
    outside = abs(adaptive["estimate"] - adaptive["mass"]) > 0.01
    last = np.flatnonzero(after & outside)
    if len(last) and last[-1] == len(t) - 1:
        print("Estimate did not settle")
    else:
        seconds = t[last[-1] + 1] - CHANGE if len(last) else 0
        print(f"Settled within 10 g after {seconds:.3f} s")
    mass.set(ylabel="Payload (kg)", title="Learning a changing payload")
    error.set(ylabel="Target minus angle (°)", xlabel="Time (s)")
    for ax in (mass, error):
        ax.axvline(CHANGE, color="0.5", ls=":")
        ax.grid(alpha=0.18)
        ax.legend(loc="center left", ncol=3)
        ax.set_xlim(0, 12)
    out = Path(__file__).with_name("results")
    out.mkdir(exist_ok=True)
    fig.savefig(out / "tracking.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
