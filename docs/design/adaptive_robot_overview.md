# Adaptive robot arm

**Can a robot estimate the weight it carries while moving, then use that estimate to follow a path more accurately?**

## First experiment

Simulate a single-joint arm in MuJoCo. Give it a payload of unknown mass and ask it to follow a smooth, repeating motion. Halfway through, change the payload.

Run the same task twice.

- **Fixed controller** — assumes the payload stays the same.
- **Adaptive controller** — uses applied torque and measured motion to update its mass estimate and adjust the torque needed to lift the arm.

Both controllers use the same torque limit. Only the simulator and the evaluation code know the true mass.

## What to measure

1. Plot estimated and actual mass over time. How quickly does the estimate recover after the change?
2. Plot tracking error for both controllers. Does learning the mass help the arm follow the path?

Start with payload mass alone. Keep friction fixed and leave uncertainty-based speed control for a later experiment.
