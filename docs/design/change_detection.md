# Detecting a payload change

**Question** — Can the arm distinguish a new payload from noisier measurements, then regain confidence without being told when the change happened?

The experiment extends the [windowed Bayesian estimator](estimation.md). The controller still follows the same trajectory with the same gains and 4 N·m limit. Confidence is a diagnostic. It never changes the commanded speed or torque limit.

![Mass, uncertainty, innovation and state for one held-out trial](../../results/change_detection.png)

## What triggers an alarm?

Every 100 ms the estimator compares the observed torque-related quantity with its prediction. It divides the difference by its predicted standard deviation to get the **standardized innovation** $z$. A large positive or negative value means the current estimate poorly explains the measurements.

| Method | Alarm rule | Uncertainty handling |
|---|---|---|
| threshold | One observation with absolute innovation above 5 | Original Bayesian variance reset |
| robust | Same threshold | Updated sensor noise, process noise and wider intervals on alarms |
| cusum | Accumulate persistent deviations | Same handling as robust |

The middle comparison separates the effect of changing the detector from the effect of estimating noise. In the table above the threshold uses the absolute value of the innovation.

CUSUM keeps separate positive and negative sums. For each new window it updates

$$
S_+ = \max(0, S_+ + z - 0.75), \qquad S_- = \max(0, S_- - z - 0.75).
$$

An alarm occurs when either sum exceeds 6. Both then reset to zero. Small deviations in one direction accumulate. Alternating deviations tend to cancel.

### Handling unreliable observations

1. Estimate noise from the second differences of measured angle in the current window. Independent white noise contributes six times its variance after second differencing. Convert to velocity noise using the simulator's assumed 10-to-1 ratio. The estimate rises quickly and decays more slowly.
2. Before each update add process variance equal to the square of 0.025 times the estimated velocity noise, using the simulation's SI units. This heuristic keeps old observations from dominating indefinitely.
3. On alarm, restore the prior mass standard deviation to 300 g. After using the current window, retain at least 100 g of uncertainty because the window may contain two different masses.
4. Begin in **learning**. An alarm marks **uncertain**. Subsequent windows are **relearning** until four consecutive alarm-free windows and a mass standard deviation below 25 g allow **confident**. This label records an internal condition, not a guarantee of accuracy.

## Reproduce

Run from the project root with uv. No additional dependencies are required.

```sh
uv run --locked pytest -q
uv run --locked python calibration.py
```

The script writes separate development and evaluation files. Seeds 1000–1004 are development cases. Seeds 2000–2049 are held out. Each seed supplies six scenarios to three methods, giving 90 development runs and 900 evaluation runs. All results below use evaluation seeds only.

The initial and replacement masses come from 250–450 g and 750–950 g, with direction randomized. Single events occur between 4.4 and 6.6 seconds. High noise is 0.1 rad/s in velocity and 0.01 rad in angle. Only the noise-jump case starts at lower noise. The observer sees the initial noise setting and sensor readings. The simulator and scoring code own the event schedule.

## Detection results

| Scenario | Original threshold | Robust threshold | CUSUM |
|---|---:|---:|---:|
| Constant mass, trials with false alarms | 0/50 | 0/50 | 1/50 |
| Noise jumps from 0.005 to 0.1 rad/s, trials with false alarms | 50/50 | 0/50 | 2/50 |
| 60 g step, detected | 21/50 | 5/50 | 44/50 |
| Large step, detected | 50/50 | 50/50 | 50/50 |
| Gradual change, onset detected | 49/50 | 47/50 | 50/50 |
| Three changes per trial, detected events | 150/150 | 150/150 | 150/150 |

The first alarm strictly after an event and within one second counts as a detection. Other alarms are counted separately. Delay statistics exclude misses. Each gradual change consists of 20 increments spaced 100 ms apart. We score the onset only. All 50 CUSUM ramp trials also raised later alarms, so this method still treats an ongoing change as repeated surprises.

**Large changes.** CUSUM took a median of 88 ms and a maximum of 146 ms to detect a change. Tracking RMSE averaged 0.294° versus 0.293° for the original threshold. All 50 estimates entered the recovery band within 300 ms of detection. Recovery means the beginning of a continuous half-second within 50 g. A recorded zero means the estimate was already in that band at the alarm and stayed there. Confidence recovery is a separate state transition.

**Small changes.** CUSUM took a median of 326 ms among its 44 detections. Six changes went undetected. The robust threshold rejected noise jumps best but missed 45 of 50 small steps. The choice depends on the cost of a false alarm versus a missed change.

## Is the uncertainty trustworthy?

![Reported versus measured interval coverage](../../results/calibration_comparison.png)

The 95% intervals below use the 50 high-noise large-step runs. Each cell reports empirical coverage and mean full interval width in grams.

| Checkpoint | Original threshold | Robust threshold | CUSUM |
|---|---:|---:|---:|
| At 3 s | 88% / 14.1 g | 98% / 25.8 g | 98% / 25.8 g |
| 50 ms after change | 0% / 19.6 g | 0% / 71.2 g | 0% / 49.3 g |
| 2 s after change | 94% / 19.7 g | 100% / 29.1 g | 100% / 29.1 g |

At 50 ms the estimator may still be waiting for a complete window or using a mixture of old and new data. Even after two seconds, CUSUM exceeded the proposed 90–98% coverage band. Wider intervals can raise coverage without improving precision. With only 50 trials, each miss changes coverage by two percentage points. These results do not establish reliable calibration during transitions.

The earlier benchmark used different payload distributions and seeds. Compare methods within this experiment. The noise estimator assumes independent errors and a known ratio between sensors. Real acceleration, vibration or correlated noise could be mistaken for sensor noise. The next useful check is how to represent an unfinished transition before using uncertainty to control speed.

## Evidence

- [Held-out summary](../../results/detection_summary.csv), [individual trials](../../results/detection_trials.csv) and [interval coverage](../../results/detection_coverage.csv)
- [Development summary](../../results/development_summary.csv), [individual trials](../../results/development_trials.csv) and [interval coverage](../../results/development_coverage.csv)
- [Detector and state logic](../../change_detection.py) and [experiment and scoring](../../calibration.py)

Trial delays and recovery times are in seconds, summary medians in milliseconds. Blank fields indicate a miss or an inapplicable metric. Ramp recovery is deliberately unscored while the mass is moving.

## Follow-up

[Uncertainty-aware control](uncertainty_aware_control.md) evaluates a separate variable-speed policy driven by these diagnostics.
