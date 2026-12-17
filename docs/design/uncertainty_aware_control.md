# When should the arm slow down?

**Question** — Can a slower reference motion during uncertain periods reduce tracking error and torque saturation without making a four-stop task too slow?

The experiment uses the [existing change detector](change_detection.md). The new component is a speed policy that reads the detector's latest output. Both adaptive methods use the same Bayesian estimator and CUSUM detector so the comparison isolates the speed policy.

![Repeated changes, seed 3000](../../results/adaptive_control.gif)

The ring shows the current reference angle. The solid circle shows the simulated payload. Each percentage is the requested speed cap. The animation includes the final hold through 12 seconds, while scoring stops at the end of the fourth scheduled hold.

## Task and scoring

A single hinge starts at 0.35 radians at rest and visits 1.55, 0.18, 1.48 and 0.10 radians in order. The reference accelerates, cruises, brakes to a stop and holds for 350 ms at each target. All methods use 2 ms steps.

A target counts if the physical angle stays within 2° of it for the final 100 ms of the hold. The arm proceeds after a miss. Success requires all four targets by 12 seconds. This prevents the controller from waiting indefinitely to improve its score.

- **Duration** covers all four scheduled movements and holds, including misses. Timeouts count as 12 seconds. The same duration measures completion time on successful runs. Neither adaptive controller missed a target.
- **Tracking** compares the physical angle with the controller's own moving reference. Peak error is the greatest absolute difference in a run. RMSE uses every sample. Each method can therefore trade duration for accuracy.
- **Overshoot** measures the greatest distance beyond a target in the direction of travel across the four legs.
- **Saturation** is the percentage of scored samples at the 4 N·m torque limit. Peak torque uses the absolute value. Both statistics use applied torque.
- **Interventions** count entries into a reduced-cap period, including startup. Reduced-cap time includes holds, even when the reference is stationary.

## Controllers

| Method | Mass used for control | Requested speed cap |
|---|---|---|
| Fixed | 300 g throughout | 100% |
| Adaptive | Bayesian estimate | 100% |
| Aware | Same estimator | State-dependent |
| Oracle | Simulator's actual mass | 100% |

Only the oracle can read the true mass for control. The simulator and evaluator know the schedule. Sensors remain noisy even for the oracle.

The aware controller reads the most recent completed 100 ms window. The first matching rule wins.

| Evidence | Cap | rad/s |
|---|---:|---:|
| Alarm or uncertain state | 25% | 0.170 |
| Startup or learning | 40% | 0.272 |
| Relearning, mass standard deviation at least 25 g, or absolute standardized innovation at least 3 | 50% | 0.340 |
| Confident with no other trigger | 100% | 0.680 |

The reference changes velocity by at most 0.028 rad/s per step, equivalent to 14 rad/s². A lower requested cap therefore takes effect through braking. This bound applies to the commanded trajectory. Physical acceleration can differ under disturbances. Torque is independently clipped to ±4 N·m. The policy cannot respond to unobserved changes before the next estimator window.

## Protocol

Use seeds 3000–3049 with each of six scenarios from [the detection study](change_detection.md#reproduce). The four controllers in each comparison share the initial mass, change schedule and sensor-error sequence. Events occur at the same wall-clock times, so a slower controller can encounter a change at a different point in its movement. Reusing seeds across scenarios gives 300 matched comparisons and 1,200 simulations.

## Results

Each value is a mean of per-run metrics unless shown as a count.

| Method | Successful | Duration (s) | Peak error (°) | RMSE (°) | Overshoot (°) | Peak torque (N·m) | Saturation |
|---|---:|---:|---:|---:|---:|---:|---:|
| Fixed | 94/300 | 9.310 | 5.104 | 2.923 | 1.491 | 2.742 | 0% |
| Adaptive | 300/300 | 9.310 | 1.769 | 0.285 | 0.275 | 2.870 | 0.0103% |
| Aware | 300/300 | 9.865 | 1.427 | 0.248 | 0.197 | 3.125 | 0.0301% |
| Oracle | 300/300 | 9.310 | 0.217 | 0.072 | 0.147 | 2.774 | 0% |

![Comparison across 300 trials per method](../../results/control_comparison.png)

### Did caution pay off?

| Target versus constant-speed adaptive | Observed | Outcome |
|---|---|---|
| Reduce mean peak error by at least 20% | 19.4% reduction | Missed narrowly |
| Reduce saturation by at least 25% | Increase of 0.0198 percentage points | Missed |
| Add at most 20% to completion time | 6.0% increase | Met |
| Complete at least 95% of tasks | 100% | Met |

The aware controller spent an average of 1.036 seconds under a reduced cap across 2.55 interventions per run. The gradual payload change cost the most time, averaging 10.30 seconds.

The speed policy improved tracking without increasing successful task count. Saturation was rare in both adaptive methods, but slowing down did not reduce actuator demand. Braking and reacceleration are possible explanations. The experiment does not isolate them. A useful next test would compare gentler acceleration limits at the same speed settings.

## Reproduce

From the project root, run the following with uv.

```sh
uv run --locked pytest -q
uv run --locked python control_benchmark.py
```

The benchmark writes [trial records](../../results/control_trials.csv), [overall and scenario means](../../results/control_summary.csv), the comparison plot and animation. Summary success is a fraction from 0 to 1. Saturation is already a percentage.

[Motion and scoring](../../adaptive_control.py) · [Benchmark](../../control_benchmark.py) · [Visuals](../../control_visual.py) · [Tests](../../test_adaptive_control.py)

## Follow-up

[Motion smoothness and torque demand](torque_aware_motion.md) locates the torque peaks and evaluates acceleration scheduling and jerk limiting.
