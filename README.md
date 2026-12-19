# Adaptive robot system identification

Can a robot estimate its payload while moving? In this MuJoCo experiment, a 30 cm arm follows a repeating motion for 12 seconds. At 6 seconds the payload changes from 400 g to 900 g.

![Payload estimate and tracking error over time](results/tracking.png)

Both controllers start with a 300 g estimate and share the same feedback gains and 4 N·m torque limit. The fixed controller keeps that estimate. The adaptive controller estimates acceleration from successive velocity readings and uses the difference between measured and predicted torque to update the mass estimate every 2 ms.

The adaptive controller settled within 10 g of the new payload after **0.408 s**. Across the full run, root mean square tracking error was **0.225°** with adaptation and **3.330°** with the fixed controller.

## Run with uv

```sh
uv run --locked python arm.py
uv run --locked pytest -q
```

The first command prints the results and regenerates the plot. The experiment assumes noise-free measurements, known friction and an instantaneous payload change that preserves joint position and velocity. The estimator receives no notification of the change.

[Design overview](docs/design/adaptive_robot_overview.md)

## When does learning help?

The original two-controller comparison is preserved below. The [four-controller experiment](#estimating-mass-under-noise) addresses the high-noise failure.

![Fixed and adaptive arms in the noise-free run](results/comparison.gif)

The animation shows the original 400 g to 900 g change. The ring marks the target. The next experiment repeats the comparison with imperfect sensors.

| Noise | Fixed RMSE | Adaptive RMSE | Adaptive wins | Adaptive recovery failures |
|---|---:|---:|---:|---:|
| None | 3.123° | 0.203° | 25/25 | 0/25 |
| Low | 2.361° | 0.215° | 25/25 | 0/25 |
| Medium | 2.278° | 1.098° | 21/25 | 25/25 |
| High | 2.436° | 4.268° | 0/25 | 25/25 |

**At high noise, fixed control won every pair.** The estimator subtracts consecutive velocity readings just 2 ms apart to calculate acceleration. Small sensor errors can dominate that difference. At medium noise, learning usually improved tracking even though the mass estimate never met the recovery criterion.

![Tracking and mass errors across 100 pairs](results/noise.png)

[Trial data](results/trials.csv) · [Experiment design](docs/design/adaptive_robot_overview.md)

## Estimating mass under noise

![Four methods on the same 100 scenarios](results/estimator_comparison.png)

Mean tracking RMSE across 25 matched scenarios per level, in degrees.

| Noise | Fixed | Original adaptive | Filtered | Bayesian |
|---|---:|---:|---:|---:|
| None | 3.123 | 0.203 | 0.349 | 0.229 |
| Low | 2.361 | 0.215 | 0.275 | 0.186 |
| Medium | 2.278 | 1.098 | 0.291 | 0.193 |
| High | 2.436 | 4.268 | 0.355 | 0.270 |

Both new estimators beat fixed control on all 25 high-noise trials. The Bayesian estimator recovered faster, but its nominal 95% interval contained the true mass in only 14 of those trials two seconds after the change. Confidence does not control arm speed.

[How estimation and calibration work](docs/design/estimation.md) · [Results by controller](results/estimator_summary.csv) · [All 400 runs](results/estimator_trials.csv)

Run the four-controller benchmark and original animation independently.

```sh
uv run --locked python benchmark.py
uv run --locked python animate.py
```

## Detecting a change while the arm moves

The CUSUM detector accumulates repeated prediction errors. It caught **44 of 50 small payload changes** in held-out simulations, compared with 21 for the original threshold. It detected all 50 large changes with a median delay of 88 ms. When only sensor noise increased, it raised false alarms in 2 of 50 trials.

![One payload change and the estimator response](results/change_detection.png)

The 95% mass interval missed every large change at 50 ms. The confidence state is diagnostic only. Controller speed and torque limits remain unchanged.

Run `uv run --locked python calibration.py` to reproduce six scenarios and three methods. See [experiment design and limitations](docs/design/change_detection.md), [held-out results](results/detection_summary.csv) and [calibration plots](results/calibration_comparison.png).

## Does slowing down help?

The four-stop experiment uses the estimator's state, uncertainty and recent prediction error to adjust reference speed. The original detection experiment above still runs at constant speed.

![Adaptive and uncertainty-aware controllers side by side](results/adaptive_control.gif)

Both adaptive controllers completed all 300 tasks. Slowing down reduced mean peak tracking error from 1.769° to 1.427° and added 0.56 s per task. Torque saturation increased from 0.0103% to 0.0301% of the run. The policy improved tracking but missed the torque-reduction goal.

Run `uv run --locked python control_benchmark.py` to reproduce all 1,200 simulations and the visuals.

[Design, metrics and limitations](docs/design/uncertainty_aware_control.md) · [Comparison chart](results/control_comparison.png) · [Scenario results](results/control_summary.csv)

## Can smoother motion reduce torque peaks?

The speed-only policy hit the torque limit during acceleration and braking. Scheduling acceleration and smoothing the reference reduced saturation from 460 to 3 samples across 300 matched runs. Both policies completed every task. Average RMS torque changed by less than 1%, and the smooth planner took 0.16 seconds longer.

![Speed-only and jerk-limited motion](results/motion_comparison.gif)

Run `uv run --locked python motion_benchmark.py` to reproduce 1,800 simulations. See the [design and findings](docs/design/torque_aware_motion.md), [torque breakdown](results/torque_breakdown.png) and [summary table](results/motion_summary.csv).
