# Motion smoothness and torque demand

**Slice 6A** asks whether gentler changes in commanded velocity reduce actuator demand during the [four-stop task](uncertainty_aware_control.md). Payload-dependent torque budgeting remains a separate experiment.

## What changed

The four previous controllers are unchanged. Two variants use the same estimator and speed policy as the uncertainty-aware controller.

| Variant | Speed | Acceleration |
|---|---|---|
| Adaptive | Full | Up to 14 rad/s² |
| Aware | Confidence-dependent | Up to 14 rad/s² |
| Acceleration | Same as aware | Confidence-dependent |
| Smooth | Same request as acceleration | Smoothed position, velocity and acceleration |

Fixed and oracle runs provide reference points. The table below maps the requested speed cap to the acceleration schedule. The maximum reference speed is 0.68 rad/s.

| Condition | Speed cap | Acceleration cap |
|---|---:|---:|
| Learning | 40% | 4.2 rad/s² |
| Confident | 100% | 14.0 rad/s² |
| Alarm | 25% | 2.8 rad/s² |
| Relearning or elevated uncertainty | 50% | 5.6 rad/s² |

**Braking exception.** Before reducing the acceleration cap, the planner sums the distance needed to stop under that cap. If the target is already closer, it allows the original 14 rad/s² braking limit. The motor torque limit stays at ±4 N·m throughout.

**Smoothing.** At 500 Hz, a causal moving average of 25 reference samples rounds the corners of the velocity profile. It adds 24 ms of group delay. The scheduled hold is extended by 24 samples per stop so that the smoothed trajectory still spends 350 ms stationary. The change in average acceleration equals the incoming minus outgoing acceleration divided by 25. This bounds absolute reference jerk by 28 / (25 × 0.002) = 560 rad/s³. The bound applies to the command. The physical arm can respond differently under load.

## Protocol and definitions

Use the same 50 seeds (3000–3049) in each of six scenarios, for 300 trials per controller. A trial ends after the fourth hold or at 12 seconds. Commands and disturbances are matched in wall-clock time. Speed changes can shift a disturbance into a different motion phase.

- **Phase** uses the change in absolute reference speed per step. Increasing speed is acceleration, decreasing speed is braking, constant nonzero speed is cruising and zero speed is holding.
- **Transition** covers the 100 ms after a confidence-state change. It overlaps the four phases and is counted separately. This measure excludes speed changes triggered solely by a large innovation without a state change.
- **Saturation** counts 2 ms samples at the motor limit. Consecutive samples may belong to one event. Phase percentages use pooled samples. Overall percentages average each run's percentage.
- **Effort** sums squared applied torque times the timestep, in (N·m)²·s. It measures control effort, not electrical energy. RMS torque is the square root of effort divided by run duration. Minimum headroom is 4 N·m minus peak absolute torque.
- **Jerk** is the change in reference acceleration per second. Tracking error compares actual and commanded angles. The same success rule, feedback gains and torque limit apply throughout.

## Results

![Motion comparison](../../results/motion_comparison.png)

Means over 300 runs per method. The four original methods reproduced all 1,200 saved trial records exactly. Both new variants completed 300 of 300 tasks.

| Method | Duration (s) | Peak error (°) | RMS torque (N·m) | Effort (N·m)²·s | Peak jerk (rad/s³) | Saturation |
|---|---:|---:|---:|---:|---:|---:|
| Fixed | 9.310 | 5.104 | 1.314 | 17.58 | 7,000 | 0% |
| Adaptive | 9.310 | 1.769 | 1.368 | 19.20 | 7,000 | 0.01031% |
| Aware | 9.865 | 1.427 | 1.368 | 20.21 | 7,086 | 0.03010% |
| Acceleration | 9.834 | 1.440 | 1.365 | 20.07 | 7,127 | 0.00895% |
| Smooth | 10.023 | 1.391 | 1.359 | 20.28 | 307 | 0.00020% |
| Oracle | 9.310 | 0.217 | 1.369 | 19.21 | 7,000 | 0% |

### Where did saturation occur?

![Phase diagnostics](../../results/torque_breakdown.png)

The speed-only policy reached the torque limit in 460 samples. Of those, 277 occurred during braking and 183 during acceleration. Of the same 460 samples, 403 occurred within 100 ms of a confidence-state change. The constant-speed adaptive controller reached the limit in 144 samples, all during cruise.

Scheduling acceleration reduced braking saturation to two samples, but acceleration still accounted for 132 samples. Smoothing reduced total saturation to three samples, all during braking. This supports investigating transitions as a source of peaks. It does not establish a single cause because changing speed also changes where the arm is when the payload changes.

### Did the smoother planner meet the goals?

Against the constant-speed adaptive baseline, the smooth planner met five of six goals. It completed 100% of tasks, kept mean peak error below 1.5°, reduced saturation, cut mean peak reference jerk by 95.6% and added 7.7% to duration. RMS torque fell only 0.6%, short of the 10% goal. Total effort increased by about 5.6%. The arm still has to support the load while it moves more slowly. A smoother command therefore solves a peak-demand problem without demonstrating an energy saving.

## Reproduce

```sh
uv run --locked pytest -q
uv run --locked python motion_benchmark.py
```

The benchmark writes [per-trial metrics](../../results/motion_trials.csv), [means](../../results/motion_summary.csv), [phase counts](../../results/torque_breakdown.csv), both figures and a [side-by-side animation](../../results/motion_comparison.gif) for the repeated-change scenario with seed 3000.

[Planner](../../motion_planner.py) · [Benchmark and plots](../../motion_benchmark.py) · [Regression tests](../../test_motion_planner.py)
