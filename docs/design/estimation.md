# Estimating payload mass with noisy sensors

**Question** — Can the arm retain its tracking advantage when the measured joint velocity is noisy?

At 500 Hz, subtracting consecutive velocity samples and dividing by 0.002 s amplifies measurement noise. With independent velocity errors of standard deviation 0.1 rad/s, the acceleration error has standard deviation about 71 rad/s². The commanded acceleration peaks at only 3.45 rad/s².

## What the estimators observe

The arm measures angle and velocity and knows the applied torque after limiting. Only the simulator and evaluator know the payload and its change time. The Bayesian estimator also receives the configured sensor noise standard deviation.

For the arm's massless link and solid spherical payload, collect the terms in the equation of motion as

$$
y = \tau - I_0 a - b v, \qquad
\phi = (L^2 + 0.4r^2)a + gL\sin(\theta), \qquad
y \approx \phi m.
$$

Here $I_0$ is rotor inertia, $b$ is known damping, $L$ is arm length and $r$ is sphere radius. Acceleration $a$ is the measured velocity change over one simulation step. The damping term uses the new velocity because MuJoCo integrates damping implicitly. Each update affects the next control step.

## Four controllers

All start at 300 g and use the same feedback gains, trajectory and 4 N·m torque limit.

| Method | How it uses observations |
|---|---|
| Fixed | Keep the initial mass. |
| Adaptive | Apply a normalized least-mean-squares update every 2 ms. |
| Filtered | Average the last 50 values of both $y$ and $\phi$, then use the same update every 2 ms. This smooths the dynamics terms without delaying position feedback. |
| Bayesian | Combine each non-overlapping 50-sample window with Hann weights, then update a Gaussian mass estimate every 100 ms. |

### Bayesian update

Let $Y$ and $p$ be the weighted observations. Start with mean $m=0.3$ kg and variance $P=0.3^2$ kg². Compute the residual $e=Y-pm$ and its predicted variance $S=p^2P+R$.

$$
m_{new}=\max(0,m+Ppe/S), \qquad P_{new}=PR/S.
$$

The observation variance $R$ uses first-order propagation of angle and velocity noise plus a small variance floor. Adjacent accelerations share a velocity sample, so the code combines the coefficients of each reading before squaring them. This avoids treating successive differences as independent.

If $|e|>5\sqrt{S}$, restore the initial variance and recompute $S$ before updating. This allows relearning after a surprise. The reset is heuristic. The model assumes constant mass within each window and approximates uncertainty using its current mass estimate. A change inside a window can break both assumptions.

## Reading the results

Run `uv run --locked python benchmark.py` from the repository root. The [original protocol](adaptive_robot_overview.md) defines the noise levels, scoring and recovery rule. The same seed and payload pair are replayed for all four methods. Each full run yields 400 records.

| Measurement | Original adaptive | Filtered | Bayesian |
|---|---:|---:|---:|
| High-noise tracking RMSE | 4.268° | 0.355° | 0.270° |
| High-noise mean absolute mass error | 529.7 g | 12.1 g | 13.1 g |
| High-noise recoveries | 0/25 | 25/25 | 25/25 |
| Median recovery among those trials | — | 236 ms | 106 ms |
| Noise-free tracking RMSE | 0.203° | 0.349° | 0.229° |

The Bayesian controller tracked best under high noise. The sliding average had slightly lower mass error. Both introduced a small tracking cost in the noise-free benchmark. The original estimator remains available for that case.

## Can we trust the uncertainty?

![Bayesian interval and observed coverage](../../results/uncertainty.png)

For each trial, check whether the true mass lies within the central Gaussian interval at three fixed times. Each checkpoint uses one observation per trial. The diagonal represents agreement between nominal and observed coverage.

| Checkpoint | 95% interval coverage, all trials | High noise alone |
|---|---:|---:|
| 3 seconds from start | 93/100 | 22/25 |
| 50 ms after change | 0/100 | 0/25 |
| 2 seconds after change | 85/100 | 14/25 |

At 50 ms, the estimator may still be using an old window or a mix of both masses. Even after two seconds, the intervals are too narrow under high noise. These are empirical stress tests with 25 trials per noise level. They do not establish calibrated uncertainty. Keep speed and torque limits independent of the reported confidence.

[Per-trial measurements](../../results/estimator_trials.csv) · [Summary](../../results/estimator_summary.csv) · [All five interval levels](../../results/coverage.csv)

## Follow-up

[Change detection and confidence recovery](change_detection.md) compares the original threshold with a noise-aware threshold and cumulative evidence on separate evaluation seeds.
