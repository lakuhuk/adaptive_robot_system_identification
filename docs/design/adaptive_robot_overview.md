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

## Sensor noise experiment

Run 100 seeded scenarios, 25 per noise level. Draw both masses independently from 0.2–1.0 kg and change the payload between 4 and 8 seconds. Within a pair, both controllers receive the same loads, timing and sequence of sensor errors. Different levels use different random scenarios, so compare the controllers within each level.

Add independent zero-mean Gaussian errors to angle and angular velocity at 500 Hz. The four standard deviations are 0, 0.0005, 0.0025 and 0.01 rad for angle and 0, 0.005, 0.025 and 0.1 rad/s for velocity. These are illustrative stress levels. Use the true simulated angle only for evaluation.

- **Tracking** uses full-run angular RMSE. The lower RMSE wins. The largest instantaneous errors observed were 6.41° fixed and 8.48° adaptive.
- **Mass error** is the mean absolute difference from the actual payload throughout the run.
- **Recovery** starts at the first post-change sample within 50 g that stays within tolerance for at least 0.5 seconds. A blank CSV field means no recovery. Median adaptive recovery was 0.168 s without noise and 0.182 s at low noise. This wider tolerance differs from the original demonstration's 10 g settling criterion.

[Results and interpretation](../../README.md#when-does-learning-help)

## Follow-up

[Noise-resilient estimation](estimation.md) compares sliding-window filtering and Bayesian updates on the same scenarios, including interval coverage after a payload change.

[Change detection and confidence recovery](change_detection.md) tests small, large, gradual and repeated payload changes alongside stable and changing sensor noise.

[Uncertainty-aware control](uncertainty_aware_control.md) tests whether speed changes improve accuracy and reduce actuator demand during a four-stop task.
